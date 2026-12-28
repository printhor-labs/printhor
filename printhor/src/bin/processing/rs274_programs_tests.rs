//! Whole programs through the parser and the interpreter of the RS274NGC dialect, over a machine that
//! goes where it is told: those of `assets/cam`, written as the posts of the CAM tools write theirs, and
//! any others given at test time, from their own checkouts (never copied here):
//!
//! ```shell
//! # Every program of a directory: what is refused, and why
//! CAM_PROGRAMS=~/src/Universal-G-Code-Sender cargo test --bin printhor programs_given -- --nocapture
//! # LinuxCNC's own tests of its interpreter: the same moves
//! LINUXCNC=~/src/linuxcnc cargo test --bin printhor as_linuxcnc -- --nocapture
//! ```
use super::*;
use crate::processing::{GCodeLineParser, GCodeLineParserError};
use alloc::string::{String, ToString};
use alloc::vec::Vec;
use hwa::CommChannel;
use std::path::{Path, PathBuf};

/// A canonical move, in millimeters
#[derive(Clone, Copy, Debug, PartialEq)]
pub enum Move {
    Rapid([f64; 3]),
    Feed([f64; 3]),
    Arc([f64; 3]),
    Dwell(f64),
}

pub struct Program {
    text: Vec<u8>,
    at: usize,
    /// The macro files: a directory, or their names and texts
    dir: Option<PathBuf>,
    pub files: Vec<(String, Vec<u8>)>,
    outer: Option<Vec<u8>>,
}

impl Program {
    pub fn new(text: &[u8]) -> Self {
        Self { text: text.to_vec(), at: 0, dir: None, files: Vec::new(), outer: None }
    }
}

#[cfg(feature = "with-gcode-params")]
impl crate::processing::flow::Rewind for Program {
    fn position(&self) -> u32 {
        self.at as u32
    }

    fn rewind(&mut self, position: u32) {
        self.at = position as usize;
    }

    async fn select(&mut self, file: Option<&str>) -> bool {
        let Some(name) = file else {
            if let Some(text) = self.outer.take() {
                self.text = text;
            }
            return true;
        };
        let there = self.files.iter().find(|(n, _)| n == name).map(|(_, text)| text.clone());
        let Some(text) = there.or_else(|| {
            let dir = self.dir.as_ref()?;
            // As its configuration files say
            std::fs::read(dir.join(name)).or_else(|_| std::fs::read(dir.join("subs").join(name))).ok()
        }) else {
            return false;
        };
        let before = core::mem::replace(&mut self.text, text);
        self.outer.get_or_insert(before);
        true
    }

    fn is_whole(&self) -> bool {
        self.at >= self.text.len()
    }
}

impl async_gcode::ByteStream for Program {
    type Item = Result<u8, async_gcode::Error>;

    async fn next(&mut self) -> Option<Self::Item> {
        let byte = self.text.get(self.at).copied();
        self.at += 1;
        byte.map(Ok)
    }

    async fn recovery_check(&mut self) {}
}

#[derive(Default)]
pub struct Outcome {
    pub said: Vec<String>,
    /// The line (from 1) and why it is refused
    pub refused: Vec<(u32, String)>,
    pub moves: Vec<Move>,
    /// The blocks that run, and whether the program ended (`M2`, `M30`)
    pub blocks: usize,
    pub ended: bool,
    pub feeds: Vec<f64>,
}

/// Runs a program as a print job does, but goes on after a line refused
pub fn run(program: &[u8], interpreter: &mut Interpreter) -> Outcome {
    // The parser reads its parameters
    let machine: &'static SharedInterpreter =
        alloc::boxed::Box::leak(alloc::boxed::Box::new(SharedInterpreter::new(interpreter.clone())));
    let out = run_in(program, machine);
    *interpreter = machine.try_lock().unwrap().clone();
    out
}

fn run_in(program: &[u8], machine: &'static SharedInterpreter) -> Outcome {
    run_from(Program::new(program), machine)
}

/// What it says to the user (`(MSG,...)`) is in `Outcome::said`
pub fn run_from(program: Program, machine: &'static SharedInterpreter) -> Outcome {
    embassy_futures::block_on(async {
        // Its own channel: the dialect is of each one
        let channel = CommChannel::Sink;
        ask(channel, Some(true));
        let parser = GCodeLineParser::new(program);
        #[cfg(not(feature = "with-gcode-params"))]
        let mut parser = parser;
        #[cfg(feature = "with-gcode-params")]
        let (mut parser, mut flow) = (parser.with_machine(machine), crate::processing::flow::Flow::new());
        #[cfg(feature = "with-gcode-params")]
        flow.begin(&mut parser).await;
        let mut out = Outcome::default();
        let mut at = TVector::new_with_coord(CoordSel::motion_relevant_axis(), Some(math::ZERO));
        // No program of these ones is so long: a loop without end
        for lines in 0.. {
            if lines > 300_000 {
                out.refused.push((parser.get_line(), "endless".to_string()));
                break;
            }
            #[cfg(feature = "with-gcode-params")]
            let next = flow.next(&mut parser, channel).await;
            #[cfg(not(feature = "with-gcode-params"))]
            let next = parser.next_gcode(channel).await;
            #[cfg(feature = "with-gcode-params")]
            if let Some(message) = parser.take_message().await {
                out.said.push(message.as_str().trim_end().to_string());
            }
            let gc = match next {
                Ok(gc) => gc,
                Err(GCodeLineParserError::EOF) => break,
                Err(GCodeLineParserError::FatalError) => {
                    out.refused.push((0, "fatal".to_string()));
                    break;
                }
                Err(e) => {
                    out.refused.push((parser.get_line(), alloc::format!("{:?}", e)));
                    continue;
                }
            };
            let line = gc.order_num + 1;
            let mut interpreter = machine.lock().await;
            let block = match gc.value {
                GCodeValue::Block(block) => block,
                GCodeValue::Nop => continue,
                other => {
                    out.refused.push((line, alloc::format!("foreign {}", other.as_ref())));
                    continue;
                }
            };
            if block.is_empty() {
                continue;
            }
            out.blocks += 1;
            if let Err(code) = interpreter.check(&block) {
                out.refused.push((line, alloc::format!("error:{}", code)));
                continue;
            }
            let mut execution = Execution::new();
            loop {
                let machine = Machine { position: Some(at), rapid: Real::from_lit(5000, 0), travel: Some((Real::from_lit(-1000, 0), Real::from_lit(1000, 0))) };
                let step = match interpreter.next(&block, &mut execution, &machine) {
                    Ok(Some(step)) => step,
                    Ok(None) => break,
                    Err(e) => {
                        out.refused.push((line, alloc::format!("{:?}", e)));
                        break;
                    }
                };
                let mut go = |t: TVector<Real>| {
                    at.assign_if_set(CoordSel::motion_relevant_axis(), &t);
                    [CoordSel::X, CoordSel::Y, CoordSel::Z].map(|a| at.get_coord(a).map_or(0.0, |v| v.to_f64()))
                };
                match step {
                    Step::Run(GCodeValue::G0(t)) => out.moves.push(Move::Rapid(go((&t).into()))),
                    Step::Run(GCodeValue::G1(t)) => {
                        out.feeds.push(t.f.map_or(0.0, |f| f.to_f64()));
                        out.moves.push(Move::Feed(go(t.as_vector())))
                    }
                    #[cfg(feature = "with-arcs")]
                    Step::Run(GCodeValue::G2(t) | GCodeValue::G3(t)) => out.moves.push(Move::Arc(go(t.coords.as_vector()))),
                    Step::Run(GCodeValue::G4(t)) => {
                        let ms = t.p.map_or(0.0, |p| p.to_f64());
                        // `G61`: a rest, not a dwell of the program
                        if ms > 0.0 {
                            out.moves.push(Move::Dwell(ms / 1000.0));
                        }
                    }
                    Step::End => out.ended = true,
                    _ => {}
                }
            }
            #[cfg(feature = "with-gcode-params")]
            {
                interpreter.position = Some(at);
            }
            if block.ends_program() {
                break;
            }
        }
        out
    })
}

fn programs(dir: &Path, found: &mut Vec<PathBuf>) {
    for entry in std::fs::read_dir(dir).into_iter().flatten().flatten() {
        let path = entry.path();
        if path.is_dir() {
            if path.file_name().is_some_and(|n| n != ".git") {
                programs(&path, found);
            }
        } else if path.extension().and_then(|e| e.to_str()).is_some_and(|e| {
            ["nc", "ngc", "tap", "cnc", "gcode"].contains(&e.to_ascii_lowercase().as_str())
        }) {
            found.push(path);
        }
    }
    found.sort();
}

/// The programs of `CAM_PROGRAMS`: a report, not a judgement (some of them are wrong on purpose)
#[test]
fn programs_given() {
    let Some(dir) = std::env::var_os("CAM_PROGRAMS") else {
        return;
    };
    let mut found = Vec::new();
    programs(Path::new(&dir), &mut found);
    let (mut clean, mut blocks) = (0, 0);
    for path in &found {
        let program = std::fs::read(path).unwrap();
        let out = run(&program, &mut Interpreter::new());
        blocks += out.blocks;
        if out.refused.is_empty() {
            clean += 1;
            continue;
        }
        let text = String::from_utf8_lossy(&program);
        let lines: Vec<&str> = text.lines().collect();
        std::println!("{}: {} of {}", path.display(), out.refused.len(), out.blocks);
        let mut said: Vec<&str> = Vec::new();
        for (line, why) in &out.refused {
            // Without the number of its line
            let kind = why.trim_start_matches(|c: char| c != ',').trim_start_matches(',');
            let kind = if kind.is_empty() { why.as_str() } else { kind };
            if !said.contains(&kind) {
                said.push(kind);
                std::println!("    {} {}: {:?}", line, why, lines.get((*line as usize).saturating_sub(1)).unwrap_or(&""));
            }
        }
    }
    std::println!("{} programs, {} without a line refused, {} blocks", found.len(), clean, blocks);
}

/// The moves of a canonical output of LinuxCNC (`rs274 -g`), in the machine frame and millimeters. It
/// writes them in the units of the program, without the offsets
fn canonical(text: &str) -> Vec<Move> {
    let mut moves = Vec::new();
    let (mut scale, mut plane) = (1.0, 0);
    let (mut g5x, mut g92, mut tool, mut turn) = ([0.0; 3], [0.0; 3], [0.0; 3], 0.0f64);
    for line in text.lines() {
        let Some((head, args)) = line.split_once('(') else { continue };
        let name = head.split_whitespace().last().unwrap_or("");
        let args = args.trim_end().trim_end_matches(')');
        let v: Vec<f64> = args.split([',', ' ']).filter_map(|a| a.trim().parse().ok()).collect();
        let first3 = |at: usize| [v[at] * scale, v[at + 1] * scale, v[at + 2] * scale];
        let place = |p: [f64; 3]| {
            let [x, y, z] = [0, 1, 2].map(|k| p[k] * scale + g92[k]);
            let (sin, cos) = turn.to_radians().sin_cos();
            let p = [x * cos - y * sin, x * sin + y * cos, z];
            [0, 1, 2].map(|k| p[k] + g5x[k] + tool[k])
        };
        match name {
            "USE_LENGTH_UNITS" => scale = if args.contains("INCH") { 25.4 } else { 1.0 },
            "SELECT_PLANE" => plane = ["XY", "XZ", "YZ"].iter().position(|p| args.contains(p)).unwrap_or(0),
            "SET_G5X_OFFSET" => g5x = first3(1),
            "SET_XY_ROTATION" => turn = v[0],
            "SET_G92_OFFSET" => g92 = first3(0),
            "USE_TOOL_LENGTH_OFFSET" => tool = first3(0),
            "STRAIGHT_TRAVERSE" => moves.push(Move::Rapid(place([v[0], v[1], v[2]]))),
            "STRAIGHT_FEED" => moves.push(Move::Feed(place([v[0], v[1], v[2]]))),
            // The end in the plane, the center, the turns, the end along the axis
            "ARC_FEED" => moves.push(Move::Arc(place(match plane {
                0 => [v[0], v[1], v[5]],
                1 => [v[1], v[5], v[0]],
                _ => [v[5], v[0], v[1]],
            }))),
            "DWELL" => moves.push(Move::Dwell(v[0])),
            _ => {}
        }
    }
    moves
}

/// The moves that go somewhere
fn going(moves: &[Move]) -> Vec<Move> {
    let mut at = [0.0; 3];
    let far = |a: [f64; 3], b: [f64; 3]| (0..3).any(|k| (a[k] - b[k]).abs() > 2e-3);
    let mut out = Vec::new();
    for m in moves {
        match *m {
            Move::Dwell(s) if s > 0.0 => out.push(*m),
            Move::Dwell(_) => {}
            Move::Arc(p) => {
                at = p;
                out.push(*m);
            }
            Move::Rapid(p) | Move::Feed(p) => {
                if far(p, at) {
                    out.push(*m);
                    at = p;
                }
            }
        }
    }
    out
}

fn same(a: &Move, b: &Move) -> bool {
    // It gives four decimals, of an inch some times, and adds up to three offsets
    let near = |a: &[f64; 3], b: &[f64; 3]| (0..3).all(|k| (a[k] - b[k]).abs() < 6e-3);
    match (a, b) {
        (Move::Rapid(a), Move::Rapid(b)) | (Move::Feed(a), Move::Feed(b)) | (Move::Arc(a), Move::Arc(b)) => near(a, b),
        (Move::Dwell(a), Move::Dwell(b)) => (a - b).abs() < 1e-3,
        _ => false,
    }
}

/// In the precision of this build
pub fn real(v: f64) -> Real {
    Real::from_lit((v * 1e6).round() as i64, 6)
}

/// The tool table of the directory of a test (`T1 P1 Z0.5 D0.0625`), in inches
fn tools(dir: &Path, interpreter: &mut Interpreter) {
    let table = std::fs::read_dir(dir).unwrap().flatten().find(|e| e.path().extension().is_some_and(|e| e == "tbl"));
    for line in table.and_then(|t| std::fs::read_to_string(t.path()).ok()).unwrap_or_default().lines() {
        let of = |letter: char| {
            line.split(';').next().unwrap().split_whitespace().find_map(|w| w.strip_prefix(letter)?.parse::<f64>().ok())
        };
        if let Some(tool) = of('T').and_then(|t| interpreter.tools.get_mut((t as usize).wrapping_sub(1))) {
            tool.length = real(of('Z').unwrap_or(0.0) * 25.4);
            tool.radius = real(of('D').unwrap_or(0.0) * 12.7);
        }
    }
}

/// The tests of LinuxCNC's interpreter (`LINUXCNC`, its source tree) with what it answers to them: those
/// that this dialect takes whole move the same
#[test]
fn as_linuxcnc() {
    let Some(root) = std::env::var_os("LINUXCNC") else {
        return;
    };
    let tests = Path::new(&root).join("tests/interp");
    let mut found = Vec::new();
    programs(&tests, &mut found);
    let (mut equal, mut different, mut beyond) = (0, 0, 0);
    for path in &found {
        let name = path.strip_prefix(&tests).unwrap().display().to_string();
        let program = std::fs::read(path).unwrap();
        let mut interpreter = Interpreter::new();
        tools(path.parent().unwrap(), &mut interpreter);
        let machine = alloc::boxed::Box::leak(alloc::boxed::Box::new(SharedInterpreter::new(interpreter)));
        let program_there = Program { dir: path.parent().map(Path::to_path_buf), ..Program::new(&program) };
        let out = run_from(program_there, machine);
        if name.starts_with("bad/") {
            if out.refused.is_empty() {
                std::println!("ACCEPTED {}: {:?}", name, String::from_utf8_lossy(&program).lines().next());
            }
            continue;
        }
        let expected = [path.with_file_name("expected"), PathBuf::from(alloc::format!("{}.expected", path.display()))];
        let Some(expected) = expected.iter().find_map(|p| std::fs::read(p).ok()) else {
            continue;
        };
        if let Some((line, why)) = out.refused.first() {
            beyond += 1;
            let text = String::from_utf8_lossy(&program).to_string();
            std::println!("beyond {} {} {}: {:?}", name, line, why, text.lines().nth((*line as usize).saturating_sub(1)));
            continue;
        }
        // What it prints: the numbers, whatever their decimals
        let numbers = |text: &str| -> Vec<f64> {
            text.split(|c: char| !(c.is_ascii_digit() || c == '.' || c == '-')).filter_map(|n| n.parse().ok()).collect()
        };
        let text = String::from_utf8_lossy(&expected).to_string();
        let printed: Vec<f64> = text.lines().filter_map(|l| l.split_once("MESSAGE(")).flat_map(|(_, m)| numbers(m)).collect();
        let said: Vec<f64> = out.said.iter().flat_map(|m| numbers(m)).collect();
        if !printed.is_empty() && printed.len() == said.len()
            && let Some(k) = (0..said.len()).find(|k| (said[*k] - printed[*k]).abs() > 2e-3)
        {
            std::println!("SAYS {} number {}: {}, LinuxCNC {}", name, k, said[k], printed[k]);
        }
        let (ours, mut theirs) = (going(&out.moves), going(&canonical(&String::from_utf8_lossy(&expected))));
        // The answer to every program of its directory: one of them is this one's
        let neighbours = found.iter().filter(|p| p.parent() == path.parent()).count();
        if neighbours > 1 && let Some(k) = theirs.windows(ours.len().max(1)).position(|w| w.iter().zip(&ours).all(|(a, b)| same(a, b))) {
            theirs = theirs[k..][..ours.len()].to_vec();
        }
        let at = (0..ours.len().max(theirs.len())).find(|k| match (ours.get(*k), theirs.get(*k)) {
            (Some(a), Some(b)) => !same(a, b),
            _ => true,
        });
        match at {
            None => {
                equal += 1;
                std::println!("same {}: {} moves", name, ours.len());
            }
            Some(k) => {
                different += 1;
                std::println!("DIFFERENT {} move {}: {:?}, LinuxCNC {:?}", name, k, ours.get(k), theirs.get(k));
            }
        }
    }
    std::println!("{} the same, {} different, {} beyond the dialect", equal, different, beyond);
}

/// The programs of `assets/cam`: nothing refused, and they go where they say. Moves, dwells, the corners
/// of the box of their ends and the last position
#[cfg(feature = "with-arcs")]
#[test]
fn programs_of_the_cam_tools() {
    type P = [f64; 3];
    let cases: &[(&str, &[u8], usize, P, P, P)] = &[
        ("fusion_grbl", include_bytes!("../../../assets/cam/fusion_grbl.nc"), 0, [-5.6, -0.6, -2.0], [22.6, 12.5, 15.0], [0.0, 0.0, 0.0]),
        ("fusion_fanuc", include_bytes!("../../../assets/cam/fusion_fanuc.nc"), 0, [0.0, 0.0, -6.0], [20.0, 20.0, 15.0], [0.0, 0.0, 0.0]),
        ("fusion_linuxcnc", include_bytes!("../../../assets/cam/fusion_linuxcnc.ngc"), 0, [-5.0, 0.0, -0.5], [45.0, 10.0, 15.0], [45.0, 10.0, 0.0]),
        ("mach3", include_bytes!("../../../assets/cam/mach3.tap"), 1, [0.0, -12.7, -1.27], [44.45, 6.35, 15.24], [44.45, -12.7, 15.24]),
        ("freecad", include_bytes!("../../../assets/cam/freecad.ngc"), 0, [-1.768, 0.0, -1.0], [52.5, 52.5, 8.0], [52.5, 0.0, 8.0]),
        ("estlcam", include_bytes!("../../../assets/cam/estlcam.nc"), 0, [0.0, 0.0, -3.0], [12.0, 14.0, 5.0], [12.0, 14.0, 5.0]),
        ("vectric", include_bytes!("../../../assets/cam/vectric.nc"), 0, [0.0, 0.0, -2.0], [40.0, 40.0, 20.32], [0.0, 0.0, 20.32]),
        ("carbide_create", include_bytes!("../../../assets/cam/carbide_create.nc"), 0, [0.0, 0.0, -5.0], [28.0, 22.0, 5.0], [12.0, 8.0, 5.0]),
        ("kirimoto", include_bytes!("../../../assets/cam/kirimoto.nc"), 0, [0.0, -1.5, -1.0], [25.0, 25.0, 10.0], [25.0, 25.0, 10.0]),
        ("lightburn", include_bytes!("../../../assets/cam/lightburn.gc"), 0, [0.0, 0.0, 0.0], [30.0, 20.0, 0.0], [0.0, 0.0, 0.0]),
        ("sheetcam", include_bytes!("../../../assets/cam/sheetcam.tap"), 0, [0.0, 0.0, -1.0], [40.0, 5.0, 10.0], [40.0, 0.0, 10.0]),
    ];
    for (name, program, dwells, low, high, last) in cases {
        let out = run(program, &mut Interpreter::new());
        assert_eq!(out.refused, [], "{}", name);
        assert!(out.ended, "{} ends", name);
        assert_eq!(out.moves.iter().filter(|m| matches!(m, Move::Dwell(_))).count(), *dwells, "{}", name);
        let ends: Vec<P> = out.moves.iter().filter_map(|m| match m {
            Move::Rapid(p) | Move::Feed(p) | Move::Arc(p) => Some(*p),
            Move::Dwell(_) => None,
        }).collect();
        let near = |a: P, b: P| (0..3).all(|k| (a[k] - b[k]).abs() < 1e-3);
        let limit = |f: fn(f64, f64) -> f64| [0, 1, 2].map(|k| ends.iter().fold(0.0, |v, p| f(v, p[k])));
        assert!(near(limit(f64::min), *low), "{}: from {:?}", name, limit(f64::min));
        assert!(near(limit(f64::max), *high), "{}: to {:?}", name, limit(f64::max));
        assert!(near(*ends.last().unwrap(), *last), "{}: ends at {:?}", name, ends.last());
        assert!(out.feeds.iter().all(|f| *f > 0.0), "{}: {:?}", name, out.feeds);
    }
}

/// The hosts count the answers: each line of the dialect has one, also those with nothing to run, and
/// only one
#[futures_test::test]
async fn every_line_has_one_answer() {
    let lines = ["%", "", "(only a comment)", "; another", "/G0 X1", "N10", "G0 X1 (", "G0 X1", "\t"];
    let channel = CommChannel::Sink;
    ask(channel, Some(true));
    let text: Vec<u8> = lines.join("\r\n").bytes().chain(*b"\r\n").collect();
    let mut parser = GCodeLineParser::new(Program::new(&text));
    let mut answers = Vec::new();
    loop {
        match parser.next_gcode(channel).await {
            Err(GCodeLineParserError::EOF) => break,
            Ok(gc) => answers.push(matches!(gc.value, GCodeValue::Block(b) if b.is_empty())),
            Err(e) => {
                answers.push(false);
                std::println!("{:?}", e);
            }
        }
    }
    assert_eq!(answers, [true, true, true, true, true, true, false, false, true]);
}
