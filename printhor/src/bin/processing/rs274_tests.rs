//! Tests of the RS274NGC interpreter: the canonical commands of each block, written as LinuxCNC's
//! `rs274` does (`STRAIGHT_FEED(x, y, z)`...), over a machine that goes where it is told
use super::*;
use alloc::string::String;
use alloc::vec::Vec;
use core::fmt::Write;

struct Bench {
    interpreter: Interpreter,
    machine: Machine,
}

fn mm(v: f32) -> Real {
    Real::from_f32(v)
}

fn xyz(x: f32, y: f32, z: f32) -> TVector<Real> {
    TVector::from_coords(
        Some(mm(x)),
        Some(mm(y)),
        Some(mm(z)),
        #[cfg(feature = "with-a-axis")]
        None,
        #[cfg(feature = "with-b-axis")]
        None,
        #[cfg(feature = "with-c-axis")]
        None,
        #[cfg(feature = "with-i-axis")]
        None,
        #[cfg(feature = "with-j-axis")]
        None,
        #[cfg(feature = "with-k-axis")]
        None,
        #[cfg(feature = "with-u-axis")]
        None,
        #[cfg(feature = "with-v-axis")]
        None,
        #[cfg(feature = "with-w-axis")]
        None,
    )
}

/// The words of a line without comments
fn block(line: &str) -> Block {
    let mut b = Block::new();
    let mut chars = line.chars().filter(|c| *c != ' ').peekable();
    while let Some(ch) = chars.next() {
        let (mut digits, mut scale, mut dot) = (String::new(), 0u8, false);
        while let Some(c) = chars.next_if(|c| c.is_ascii_digit() || matches!(c, '.' | '-')) {
            match c {
                '.' => dot = true,
                _ => {
                    digits.push(c);
                    scale += dot as u8;
                }
            }
        }
        let value = digits.parse::<i32>().ok().map(|n| (n, scale));
        assert_eq!(b.push(ch.to_ascii_lowercase(), value), Push::Taken, "{}", line);
    }
    b
}

fn number(v: Real) -> String {
    let v = (v.to_f64() * 1000.0).round() / 1000.0;
    alloc::format!("{}", if v == 0.0 { 0.0 } else { v })
}

impl Bench {
    fn new() -> Self {
        Self {
            interpreter: Interpreter::new(),
            machine: Machine { position: Some(xyz(0.0, 0.0, 0.0)), rapid: mm(5000.0), travel: Some((Real::from_lit(-1000, 0), Real::from_lit(1000, 0))) },
        }
    }

    fn go(&mut self, target: TVector<Real>) -> String {
        if let Some(position) = self.machine.position.as_mut() {
            position.assign_if_set(CoordSel::motion_relevant_axis(), &target);
        }
        let p = self.machine.position.unwrap_or(TVector::new());
        let mut out = String::new();
        for axis in [CoordSel::X, CoordSel::Y, CoordSel::Z] {
            if !out.is_empty() {
                out.push(' ');
            }
            out.push_str(&number(p.get_coord(axis).unwrap_or(math::ZERO)));
        }
        out
    }

    fn try_run(&mut self, line: &str) -> Result<Vec<String>, Refusal> {
        let b = block(line);
        self.interpreter.check(&b)?;
        self.steps(&b, Execution::new())
    }

    fn steps(&mut self, b: &Block, mut run: Execution) -> Result<Vec<String>, Refusal> {
        let mut out = Vec::new();
        while let Some(step) = self.interpreter.next(b, &mut run, &self.machine)? {
            assert!(out.len() < 200, "it never ends");
            let mut text = String::new();
            let _ = match step {
                Step::Run(GCodeValue::G0(t)) => {
                    assert_eq!(t.f, Some(self.machine.rapid));
                    write!(text, "RAPID {}", self.go((&t).into()))
                }
                Step::Run(GCodeValue::G1(t)) => {
                    write!(text, "FEED {} F{}", self.go(t.as_vector()), number(t.f.unwrap_or(math::ZERO)))
                }
                #[cfg(feature = "with-arcs")]
                Step::Run(GCodeValue::G2(t) | GCodeValue::G3(t)) => {
                    let word = |v: Option<Real>| v.map_or(String::from("-"), number);
                    write!(text, "ARC {} IJKR {} {} {} {} F{}", self.go(t.coords.as_vector()), word(t.i), word(t.j), word(t.k),
                        word(t.r), number(t.coords.f.unwrap_or(math::ZERO)))
                }
                Step::Run(GCodeValue::G4(t)) => write!(text, "DWELL {}", number(t.p.unwrap_or(math::ZERO))),
                Step::Run(other) => write!(text, "{}", other.as_ref()),
                Step::Spindle(state, power) => write!(text, "M{} {}", state, number(power)),
                other => write!(text, "{:?}", other),
            };
            out.push(text);
        }
        Ok(out)
    }

    #[track_caller]
    fn run(&mut self, line: &str, expected: &[&str]) {
        match self.try_run(line) {
            Ok(out) => assert_eq!(out, expected, "{}", line),
            Err(e) => panic!("{} refused: {:?}", line, e),
        }
    }

    #[track_caller]
    fn refused(&mut self, line: &str, code: u8) {
        assert_eq!(self.try_run(line), Err(Refusal::Error(code)), "{}", line);
    }

    fn modes(&self) -> String {
        let mut s = String::new();
        self.interpreter.write_modes(&mut s).unwrap();
        s
    }
}

/// The lines of roadmap §2.3: the CAM output that lost its moves
#[test]
fn several_codes_run_in_the_order_of_rs274() {
    let mut b = Bench::new();
    b.run("G90 G0 X10 Y10", &["RAPID 10 10 0"]);
    b.run("G91", &[]);
    b.run("G0 G90 X10", &["RAPID 10 10 0"]);
    b.run("G21 G90 G17 G94", &[]);
    // Fusion's retract: relative, not a homing
    b.run("G0 Z-5", &["RAPID 10 10 -5"]);
    b.run("G28 G91 Z0", &["RAPID 10 10 -5", "RAPID 10 10 0"]);
    b.run("G90", &[]);
    // The spindle and the coolant before the motion, whatever the order of the words
    b.run("G1 X20 F600 M8 M3 S500", &["M3 127.5", "M8", "FEED 20 10 0 F600"]);
    b.run("G1 X0 M5 M9", &["M5 0", "M9", "FEED 0 10 0 F600"]);
}

#[test]
fn the_motion_mode_is_modal() {
    let mut b = Bench::new();
    b.run("G1 X1 F100", &["FEED 1 0 0 F100"]);
    b.run("Y2", &["FEED 1 2 0 F100"]);
    b.run("X3 F200", &["FEED 3 2 0 F200"]);
    b.run("G0", &[]);
    b.run("X0 Y0", &["RAPID 0 0 0"]);
    b.run("G80", &[]);
    b.refused("X1", error::UNUSED_AXIS_WORDS);
}

/// A block with an error does nothing: neither its modes
#[test]
fn a_refused_block_changes_nothing() {
    for (line, code) in [
        ("G0 G1 X1", error::MODAL_GROUP),
        ("M3 M5", error::MODAL_GROUP),
        ("M8 M9", error::MODAL_GROUP),
        ("G91 X1 X2", error::REPEATED_WORD),
        ("G91 G1 X1", error::UNDEFINED_FEED),
        ("G91 G0 X1 P5", error::UNUSED_WORDS),
        ("G91 G0 X", error::BAD_NUMBER),
        ("G91 G28 X0 G1 F100", error::AXIS_CONFLICT),
        ("G91 G53", error::G53_MOTION),
        ("G91 G4", error::MISSING_WORD),
        ("G91 G4 P-1", error::NEGATIVE),
        ("G91 G10 L2 P199 X0", error::INVALID_WCS),
        ("G91 G10 L2 P1", error::NO_AXIS_WORDS),
        ("G91 G10 L2 P1.5 X0", error::NOT_INTEGER),
        ("G91 G92", error::NO_AXIS_WORDS),
        ("G91 G43 H99", error::INVALID_TOOL),
        ("G91 G81 X1 Z-1 F100", error::MISSING_WORD),
    ] {
        let mut b = Bench::new();
        let before = b.modes();
        b.refused(line, code);
        assert_eq!(b.modes(), before, "{}", line);
    }
}

#[test]
fn inches_scale_lengths_and_feeds() {
    let mut b = Bench::new();
    b.run("G20 G1 X1 F10", &["FEED 25.4 0 0 F254"]);
    b.run("G21 X1", &["FEED 1 0 0 F254"]);
    b.run("G20 G91 Y-0.5", &["FEED 1 -12.7 0 F254"]);
}

#[test]
fn work_offsets_move_the_program_not_the_machine() {
    let mut b = Bench::new();
    b.run("G0 X10 Y20 Z30", &["RAPID 10 20 30"]);
    // Zero here (UGS, CNCjs): L20 from the position, P0 the active one
    b.run("G10 L20 P0 X0 Y0 Z0", &[]);
    b.run("G0 X1 Y1 Z1", &["RAPID 11 21 31"]);
    b.run("G53 G0 X0 Z0", &["RAPID 0 21 0"]);
    b.run("G10 L2 P2 X100", &[]);
    b.run("G55 X1", &["RAPID 101 21 0"]);
    b.run("G59.3 G0 X1", &["RAPID 1 21 0"]);
    b.run("G54", &[]);
    b.run("G92 X0", &[]);
    b.run("X5", &["RAPID 6 21 0"]);
    b.run("G92.2", &[]);
    b.run("X5", &["RAPID 15 21 0"]);
    b.run("G92.3", &[]);
    b.run("X5", &["RAPID 6 21 0"]);
    b.run("G92.1", &[]);
    b.run("X5", &["RAPID 15 21 0"]);
    assert!(b.interpreter.dirty);
}

/// The value read back after `G10 L20` and `G92` is the one given, with a tool length in effect
#[test]
fn offsets_and_tool_length_add_up() {
    let mut b = Bench::new();
    b.run("G10 L1 P3 Z25 R3", &[]);
    b.run("T3 G43 H3", &[]);
    b.run("G0 Z10", &["RAPID 0 0 35"]);
    b.run("G10 L20 P1 Z7", &[]);
    b.run("Z7", &["RAPID 0 0 35"]);
    b.run("G92 Z1", &[]);
    b.run("Z1", &["RAPID 0 0 35"]);
    b.run("G92.1 G49", &[]);
    b.run("G43.1 Z2", &[]);
    b.run("G0 Z0", &["RAPID 0 0 5"]);
    // L10: the length that makes the position read the value
    b.run("G49", &[]);
    b.run("G10 L10 P1 Z1", &[]);
    b.run("G43 H1", &[]);
    b.run("Z1", &["RAPID 0 0 5"]);
}

#[test]
fn stored_positions() {
    let mut b = Bench::new();
    b.run("G0 X5 Y6 Z7", &["RAPID 5 6 7"]);
    b.run("G28.1", &[]);
    b.run("G0 X0 Y0 Z0", &["RAPID 0 0 0"]);
    b.run("G30.1", &[]);
    b.run("G28", &["RAPID 5 6 7"]);
    b.run("G91 G30 Z1", &["RAPID 5 6 8", "RAPID 5 6 0"]);
}

#[cfg(feature = "with-arcs")]
#[test]
fn arcs_are_checked_and_scaled() {
    let mut b = Bench::new();
    b.run("G2 X10 I5 F100", &["ARC 10 0 0 IJKR 5 - - - F100"]);
    // Without axis words: a full circle. The mode is modal
    b.run("I5", &["ARC 10 0 0 IJKR 5 - - - F100"]);
    b.refused("X20", error::ARC_OFFSETS);
    b.refused("X30 I5", error::INVALID_TARGET);
    b.refused("G3 X100 R5", error::ARC_RADIUS);
    b.refused("G3 X12 I1 K1", error::UNUSED_WORDS);
    b.run("G2 X10 I5 K0", &["ARC 10 0 0 IJKR 5 - 0 - F100"]);
    b.run("G90.1 G3 X20 I15 J0", &["ARC 20 0 0 IJKR 5 0 - - F100"]);
    b.run("G91.1 G18 G2 X30 R5", &["G18", "ARC 30 0 0 IJKR - - - 5 F100"]);
    // Inverse time: half a circle of radius 5 in half a minute
    b.run("G17 G93 G2 X40 I5 F2", &["G17", "ARC 40 0 0 IJKR 5 - - - F31.416"]);
}

#[test]
fn inverse_time_feeds() {
    let mut b = Bench::new();
    b.run("G93 G1 X30 Y40 F2", &["FEED 30 40 0 F100"]);
    b.refused("X0", error::UNDEFINED_FEED);
    b.refused("G94 X0", error::UNDEFINED_FEED);
    b.run("G94 X0 F50", &["FEED 0 40 0 F50"]);
}

#[test]
fn exact_stop_rests_after_the_cuts() {
    let mut b = Bench::new();
    b.run("G61 G1 X1 F100", &["FEED 1 0 0 F100", "DWELL 0"]);
    b.run("G0 X2", &["RAPID 2 0 0", "DWELL 0"]);
    b.run("G64 P0.01 Q0.01", &[]);
    b.run("G1 X3", &["FEED 3 0 0 F100"]);
    b.run("G61.1 X4", &["FEED 4 0 0 F100", "DWELL 0"]);
    b.refused("G61 P1", error::UNUSED_WORDS);
}

#[test]
fn the_spindle_follows_its_speed() {
    let mut b = Bench::new();
    b.run("S1000", &[]);
    b.run("M3", &["M3 255"]);
    b.run("S500", &["M3 127.5"]);
    b.run("S500", &[]);
    b.run("S5000", &["M3 255"]);
    b.run("M4 S0", &["M4 0"]);
    b.run("M5", &["M5 0"]);
    b.run("S100", &[]);
}

#[test]
fn stops_and_the_end_of_the_program() {
    let mut b = Bench::new();
    b.run("G4 P1.5", &["DWELL 1500"]);
    b.run("M0", &["Pause(Program)"]);
    b.interpreter.optional_stop = false;
    b.run("M1", &[]);
    b.run("G91 G19 G55 M3 S1000 M7 M8", &["M3 255", "M7", "M8", "G19"]);
    b.run("M30", &["M5 0", "M9", "G17", "End"]);
    assert_eq!(b.modes(), "G1 G54 G17 G21 G90 G94 M5 M9 T0");
}

/// The tool change stops the spindle first, and the same tool changes nothing
#[test]
fn tool_changes() {
    let mut b = Bench::new();
    b.run("M3 S1000", &["M3 255"]);
    b.run("T2", &[]);
    b.run("M6", &["M5 0", "Pause(Tool(2))"]);
    b.run("M6 T2", &[]);
    b.run("T3 M6 M3", &["Pause(Tool(3))", "M3 255"]);
}

#[test]
fn drilling_cycles() {
    let mut b = Bench::new();
    b.run("G0 Z10", &["RAPID 0 0 10"]);
    b.run("G98 G81 X5 Y5 Z-3 R2 F100", &["RAPID 5 5 10", "RAPID 5 5 2", "FEED 5 5 -3 F100", "RAPID 5 5 10"]);
    // The next hole keeps the words
    b.run("G99 X6", &["RAPID 6 5 10", "RAPID 6 5 2", "FEED 6 5 -3 F100", "RAPID 6 5 2"]);
    b.run("G98 X7", &["RAPID 7 5 2", "FEED 7 5 -3 F100", "RAPID 7 5 10"]);
    b.run("G82 X8 Z-1 R2 P0.5", &["RAPID 8 5 10", "RAPID 8 5 2", "FEED 8 5 -1 F100", "DWELL 500", "RAPID 8 5 10"]);
    b.run("G80", &[]);
    b.run("G85 X9 Z-1 R2", &["RAPID 9 5 10", "RAPID 9 5 2", "FEED 9 5 -1 F100", "FEED 9 5 2 F100", "RAPID 9 5 10"]);
    b.refused("G81 X1 Z5 R2", error::INVALID_TARGET);
}

#[test]
fn pecks_reach_the_bottom_exactly() {
    let mut b = Bench::new();
    b.run("G83 X0 Z-5 R1 Q4 F100", &[
        "RAPID 0 0 1", "RAPID 0 0 1", "FEED 0 0 -3 F100", "RAPID 0 0 1", "RAPID 0 0 -2.746", "FEED 0 0 -5 F100", "RAPID 0 0 1",
    ]);
    b.run("G80", &[]);
    b.run("G73 X1 Z-5 R1 Q4", &[
        "RAPID 1 0 1", "FEED 1 0 -3 F100", "RAPID 1 0 -2.746", "FEED 1 0 -5 F100", "RAPID 1 0 1",
    ]);
}

/// Relative cycles: R from the initial level, the bottom from R, and the travel repeated
#[test]
fn relative_repeated_cycles() {
    let mut b = Bench::new();
    b.run("G0 Z5", &["RAPID 0 0 5"]);
    b.run("G91 G99 G81 X10 Z-2 R-4 L2 F100", &[
        "RAPID 10 0 5", "RAPID 10 0 1", "FEED 10 0 -1 F100", "RAPID 10 0 1",
        "RAPID 20 0 1", "FEED 20 0 -1 F100", "RAPID 20 0 1",
    ]);
}

/// Without a known position nothing that depends on it is guessed
#[test]
fn an_unknown_position_needs_a_homing() {
    let mut b = Bench::new();
    b.machine.position = None;
    for line in ["G91 G0 X1", "G92 X0", "G10 L20 P1 X0", "G28.1", "G81 X0 Z-1 R1 F100"] {
        assert_eq!(b.try_run(line), Err(Refusal::Homing), "{}", line);
        b.interpreter.absolute = true;
    }
}

#[test]
fn codes_of_other_dialects_stand_alone() {
    for (ch, value) in [('g', (29, 0)), ('m', (114, 0)), ('m', (500, 0)), ('$', (1, 0))] {
        assert_eq!(Block::new().push(ch, Some(value)), Push::Foreign, "{}{:?}", ch, value);
    }
    // One that this machine does not have either is of the user
    #[cfg(all(feature = "with-gcode-params", not(feature = "with-hot-end")))]
    assert_eq!(Block::new().push('m', Some((104, 0))), Push::Taken);
    // A G code that does not know the frames is refused, not run in the wrong place
    for line in ["G5 X1 Y1 I1 J1 P1 Q1", "G38.1 X1 F1", "G11"] {
        Bench::new().refused(line, error::UNSUPPORTED);
    }
    // Leading zeros and trailing decimals
    assert_eq!(tenths((5910, 2)), Some(591));
    assert_eq!(tenths((10, 1)), Some(10));
}

/// What is stored comes back
#[test]
fn the_persistent_state_round_trips() {
    let mut b = Bench::new();
    b.run("G10 L2 P9 X1 Y2 Z3", &[]);
    b.run("G10 L1 P1 Z4 R5", &[]);
    b.run("G0 X7", &["RAPID 7 0 0"]);
    b.run("G30.1", &[]);
    let mut stored = Vec::new();
    b.interpreter.persistent(|v| stored.push(*v));
    let mut other = Interpreter::new();
    let mut values = stored.iter();
    other.persistent(|v| *v = *values.next().unwrap());
    assert!(values.next().is_none());
    assert_eq!(other.offset(8), xyz(1.0, 2.0, 3.0));
    assert_eq!(other.stored_positions().1, xyz(7.0, 0.0, 0.0));
    assert_eq!(other.tools[0], Tool { length: mm(4.0), radius: mm(5.0) });
}

/// The probing cycles: the target resolved, modal as in GRBL
#[cfg(all(feature = "with-homing", feature = "with-z-axis"))]
#[test]
fn probing_cycles() {
    let mut b = Bench::new();
    b.refused("G38.2 Z-10", error::UNDEFINED_FEED);
    b.refused("G38.2 F100", error::NO_AXIS_WORDS);
    b.refused("G93 G38.2 Z-10 F1", error::UNSUPPORTED);
    b.refused("G53 G38.2 Z-10 F1", error::G53_MOTION);
    b.refused("G38.3 Z0 F100", error::INVALID_TARGET);
    b.run("G10 L2 P1 Z5", &[]);
    for (line, target, mode) in [("G38.2 Z-10 F100", -5.0, 2), ("Z-11", -6.0, 2), ("G91 G38.5 Z3", 3.0, 5)] {
        let words = block(line);
        b.interpreter.check(&words).unwrap();
        let step = b.interpreter.next(&words, &mut Execution::new(), &b.machine).unwrap();
        let Some(Step::Run(GCodeValue::G38(t, m))) = step else { panic!("{}: {:?}", line, step) };
        assert_eq!((t.z, t.f, m), (Some(mm(target)), Some(mm(100.0)), mode), "{}", line);
    }
    assert!(b.modes().starts_with("G38.5 "));
}

/// `G10 L2 R`: the program turns around the origin of its system, `G92` within the rotation and the length
/// of the tool out of it
#[test]
fn a_work_offset_turned() {
    let mut b = Bench::new();
    b.run("G10 L2 P1 X10 Y20 R90", &[]);
    b.run("G0 X5 Y0", &["RAPID 10 25 0"]);
    // The other axis stays where the program has it
    b.run("Y2", &["RAPID 8 25 0"]);
    b.run("G91 X1", &["RAPID 8 26 0"]);
    b.run("G90 G1 X5 Y2 Z-1 F100", &["FEED 8 25 -1 F100"]);
    // G53 and the stored positions are of the machine
    b.run("G53 G0 X1", &["RAPID 1 25 -1"]);
    b.run("G28 X5", &["RAPID 1 25 -1", "RAPID 0 25 -1"]);
    b.run("G0 X0 Y0 Z0", &["RAPID 10 20 0"]);
    // R alone, and it is kept by an L20
    b.run("G10 L2 P1 R180", &[]);
    b.run("X1 Y1", &["RAPID 9 19 0"]);
    b.run("G10 L20 P1 X0", &[]);
    b.run("X1", &["RAPID 8 19 0"]);
    b.run("X0 Y0", &["RAPID 9 20 0"]);
    b.run("G92 X10", &[]);
    b.run("X11 Y1", &["RAPID 8 19 0"]);
    b.run("G92.1", &[]);
    // Another system is not turned
    b.run("G55 X1 Y1", &["RAPID 1 1 0"]);
    b.run("G54", &[]);
    #[cfg(feature = "with-arcs")]
    {
        b.run("G10 L2 P1 X0 Y0 R90", &[]);
        b.run("G0 X0 Y0", &["RAPID 0 0 0"]);
        b.run("G2 X10 I5 F100", &["ARC 0 10 0 IJKR 0 5 - - F100"]);
        b.run("G90.1 G3 X0 Y0 I5 J0", &["ARC 0 0 0 IJKR 0 -5 - - F100"]);
        b.run("G91.1 G2 X10 R5", &["ARC 0 10 0 IJKR - - - 5 F100"]);
        b.refused("G18 G2 X0 Z0 R5", error::UNSUPPORTED);
    }
    b.refused("G10 L20 P1 X0 R5", error::UNUSED_WORDS);
    b.refused("G19 G81 X1 R1 Z1 F100", error::UNSUPPORTED);
    b.run("G17 G81 X1 Y0 R1 Z-1 F100", &["RAPID 0 10 1", "RAPID 0 1 1", "FEED 0 1 -1 F100", "RAPID 0 1 1"]);
    // The offset a host subtracts gives the position of the program
    let position = b.machine.position.unwrap();
    let work = position - b.interpreter.offset_at(&position);
    assert_eq!([CoordSel::X, CoordSel::Y, CoordSel::Z].map(|a| number(work.get_coord(a).unwrap())), ["1", "0", "1"]);
}

/// The jogs go along the axes of the program
#[test]
fn a_jog_in_a_turned_system() {
    use crate::processing::grbl::Jog;
    let mut b = Bench::new();
    b.run("G10 L2 P1 X10 Y20 R90", &[]);
    let jog = |relative, machine, x: Option<f32>, y: Option<f32>| {
        let mut target = TVector::new();
        target.set_coord(CoordSel::X, x.map(mm));
        target.set_coord(CoordSel::Y, y.map(mm));
        let position = xyz(8.0, 25.0, 0.0);
        let jog = Jog { coords: efsxyz(&target), relative: Some(relative), inches: None, machine, assigned: true, invalid: false };
        let v = b.interpreter.resolve_jog(&jog, Some(&position)).ok().unwrap().coords.as_vector();
        [CoordSel::X, CoordSel::Y].map(|a| v.get_coord(a).map(number))
    };
    let some = |x: &str, y: &str| [Some(String::from(x)), Some(String::from(y))];
    assert_eq!(jog(true, false, Some(3.0), None), some("0", "3"));
    assert_eq!(jog(false, false, Some(0.0), None), some("8", "20"));
    assert_eq!(jog(false, true, Some(3.0), None), [Some(String::from("3")), None]);
}

#[test]
fn the_sines_are_exact_enough() {
    for tenths in (-7300i64..7300).step_by(37) {
        let (sin, cos) = sin_cos(Real::from_lit(tenths, 1));
        let angle = (tenths as f64 / 10.0).to_radians();
        assert!((sin.to_f64() - angle.sin()).abs() < 5e-7 && (cos.to_f64() - angle.cos()).abs() < 5e-7, "{}", tenths);
    }
    assert_eq!(sin_cos(Real::from_lit(-90, 0)), (-math::ONE, math::ZERO));
}

#[test]
fn g52_shifts_the_origin() {
    let mut b = Bench::new();
    b.run("G10 L2 P1 X10 Y10", &[]);
    b.run("G52 X5", &[]);
    b.run("G0 X0 Y0", &["RAPID 15 10 0"]);
    // Of every system, and the same thing as G92
    b.run("G55 X0 Y0", &["RAPID 5 0 0"]);
    b.run("G92.2 X1", &["RAPID 1 0 0"]);
    b.run("G92.3 X1", &["RAPID 6 0 0"]);
    b.run("G52 X0", &[]);
    b.run("G0 X1", &["RAPID 1 0 0"]);
    b.refused("G52", error::NO_AXIS_WORDS);
    b.refused("G52 X1 G1 F100", error::AXIS_CONFLICT);
}

#[test]
fn the_additional_work_offsets() {
    let mut b = Bench::new();
    b.run("G10 L2 P10 X10 Y10", &[]);
    b.run("G10 L2 P11 X20 R90", &[]);
    b.run("G54.1 P1 G0 X1 Y1", &["RAPID 11 11 0"]);
    assert!(b.modes().contains(" G54.1 P1 "), "{}", b.modes());
    // In a cycle in effect, the P is the one of the system, not a dwell
    b.run("G82 X0 Y0 R1 Z-1 P2 F100", &["RAPID 11 11 1", "RAPID 10 10 1", "FEED 10 10 -1 F100", "DWELL 2000", "RAPID 10 10 1"]);
    b.run("G54.1 P2 X1 Y0", &["RAPID 20 1 1", "FEED 20 1 -1 F100", "DWELL 2000", "RAPID 20 1 1"]);
    b.run("G10 L2 P0 X5 R0", &[]);
    b.run("G0 X1 Y0", &["RAPID 6 0 1"]);
    b.refused("G54.1 X1", error::MISSING_WORD);
    b.refused("G54.1 P0", error::INVALID_WCS);
    b.refused(&alloc::format!("G54.1 P{}", CNC_WCS_EXTRA + 1), error::INVALID_WCS);
    b.refused("G54.1 P1 G4", error::AXIS_CONFLICT);
    b.refused("G54.1 P1 G84 X1 Z-1 R1 F100", error::AXIS_CONFLICT);
    b.refused("G54.1 P1 G55", error::MODAL_GROUP);
    // The end of the program goes back to G54, and keeps them
    b.run("M2", &["M5 0", "End"]);
    assert!(b.modes().contains(" G54 "));
    assert_eq!(number(b.interpreter.offset(10).get_coord(CoordSel::X).unwrap()), "5");
}

/// The feed rate goes with the spindle, that comes back at the bottom
#[test]
fn tapping() {
    let mut b = Bench::new();
    b.refused("G84 X1 Y1 Z-3 R1 F100", error::TAP_SPINDLE);
    b.run("S500 M3", &["M3 127.5"]);
    b.run("G0 Z5", &["RAPID 0 0 5"]);
    b.refused("G74 X1 Y1 Z-3 R1 F100", error::TAP_SPINDLE);
    b.refused("G84 X1 Y1 Z-3 R1 F100 Q1", error::UNSUPPORTED);
    b.run("G98 G84 X1 Y1 Z-3 R1 P0.5 F100", &[
        "RAPID 1 1 5", "RAPID 1 1 1", "Tapping(true)", "FEED 1 1 -3 F100", "M5 0", "DWELL 500", "M4 127.5", "FEED 1 1 5 F100",
        "M3 127.5", "Tapping(false)",
    ]);
    b.run("G99 X2 P0", &[
        "RAPID 2 1 5", "RAPID 2 1 1", "Tapping(true)", "FEED 2 1 -3 F100", "M5 0", "M4 127.5", "FEED 2 1 1 F100", "M3 127.5",
        "Tapping(false)",
    ]);
    assert!(b.modes().contains(" M3 ") && b.modes().starts_with("G84 "), "{}", b.modes());
    // The next holes need it on too
    b.run("M5", &["M5 0"]);
    b.refused("X3", error::TAP_SPINDLE);
    b.run("M4", &["M4 127.5"]);
    b.run("G74 X3 Z-3 R1", &[
        "RAPID 3 1 1", "Tapping(true)", "FEED 3 1 -3 F100", "M5 0", "M3 127.5", "FEED 3 1 1 F100", "M4 127.5", "Tapping(false)",
    ]);
}

#[test]
fn lengths_added_and_from_the_setter() {
    let mut b = Bench::new();
    b.run("G10 L1 P1 Z10", &[]);
    b.run("G43 H1", &[]);
    b.run("G43.2 Z2", &[]);
    b.run("G0 Z0", &["RAPID 0 0 12"]);
    b.run("G43.2 H1", &[]);
    b.run("G0 Z0", &["RAPID 0 0 22"]);
    b.run("G0 G43.2 H1", &[]);
    #[cfg(feature = "with-gcode-params")]
    {
        // The one of the tool in the spindle, not the one in effect
        assert_eq!(b.interpreter.system_parameter(5403), math::ZERO);
        b.run("M61 Q1", &[]);
        assert_eq!(b.interpreter.system_parameter(5403), mm(10.0));
        assert_eq!(b.interpreter.system_parameter(5401), math::ZERO);
    }
    b.refused("G43.2", error::MISSING_WORD);
    b.refused("G43.2 H1 Z1", error::AXIS_CONFLICT);
    b.refused("G43.2 H99", error::INVALID_TOOL);
    b.refused("G0 G43.2 Z1", error::AXIS_CONFLICT);
    // L11: neither G92, nor the system in use, nor the length in effect count
    b.run("G49 G10 L2 P9 Z-27", &[]);
    b.run("G10 L2 P1 Z5", &[]);
    b.run("G92 Z3", &[]);
    b.run("G53 G0 Z-30", &["RAPID 0 0 -30"]);
    b.run("G10 L11 P2 Z0", &[]);
    b.run("G10 L11 P3 Z1", &[]);
    b.run("G92.1", &[]);
    b.run("G10 L2 P1 Z0", &[]);
    b.run("G43 H2 G0 Z0", &["RAPID 0 0 -3"]);
    b.run("G43 H3 G0 Z0", &["RAPID 0 0 -4"]);
}

#[cfg(all(feature = "with-homing", feature = "with-z-axis"))]
#[test]
fn a_tool_change_with_a_setter() {
    let mut b = Bench::new();
    b.interpreter.set_change_setting(341, mm(3.0)).unwrap();
    assert_eq!(b.interpreter.set_change_setting(341, mm(1.0)), Err(error::UNSUPPORTED));
    assert_eq!(b.interpreter.set_change_setting(343, mm(0.0)), Err(error::NEGATIVE));
    // Where is it?
    b.refused("T1 M6", error::INVALID_WCS);
    b.run("G10 L2 P9 X50 Y60 Z7", &[]);
    b.run("G0 X1 Y2 Z3", &["RAPID 1 2 3"]);
    // The bench does not move for a probing: every contact is where the tool was, the last one at 997
    b.run(
        "T1 M6 M3 S500",
        &["RAPID 1 2 995", "RAPID 50 60 995", "Pause(Tool(1))", "probe", "RAPID 50 60 995", "probe", "RAPID 50 60 995", "RAPID 1 2 995", "M3 127.5"],
    );
    b.run("G0 Z0", &["RAPID 1 2 988"]);
    b.run("G49", &[]);
    b.run("G43 H1 G0 Z1", &["RAPID 1 2 989"]);
    // Nothing to measure, or nothing at all to do
    b.run("M5 T0 M6", &["M5 0", "RAPID 1 2 995", "RAPID 50 60 995", "Pause(Tool(0))", "RAPID 1 2 995", "M5 0"]);
    b.interpreter.set_change_setting(341, mm(4.0)).unwrap();
    b.run("T5 M6", &[]);
    b.interpreter.restore(true, false, false);
    b.run("T6 M6", &["Pause(Tool(6))"]);
}

#[test]
fn what_is_stored_comes_back() {
    let mut from = Interpreter::new();
    from.set_change_setting(342, mm(33.0)).unwrap();
    from.set_change_setting(341, mm(4.0)).unwrap();
    #[cfg(feature = "with-gcode-params")]
    {
        use crate::processing::params::{CNC_PARAMS_STORED, Key};
        from.params.set(Key::number(500), mm(1.5), 0).unwrap();
        from.params.set(Key::number(499 + CNC_PARAMS_STORED as u16), mm(2.5), 3).unwrap();
        assert_eq!(from.params.used(), 0);
        from.dirty = false;
        from.parameters_changed();
        assert!(from.dirty);
        // The same value again is no change
        from.dirty = false;
        from.params.set(Key::number(500), mm(1.5), 0).unwrap();
        from.parameters_changed();
        assert!(!from.dirty);
        // Nor is what a program only checked does
        from.check_begin(None);
        from.params.set(Key::number(500), mm(9.0), 0).unwrap();
        from.parameters_changed();
        assert!(!from.dirty);
        from.check_end();
    }
    let mut values = Vec::new();
    from.persistent(|v| values.push(*v));
    assert_eq!(values.len(), Interpreter::PERSISTENT);
    let mut to = Interpreter::new();
    let mut k = 0;
    to.persistent(|v| {
        *v = values[k];
        k += 1;
    });
    assert_eq!(to.change_setting(342), Some(mm(33.0)));
    assert_eq!(to.change_setting(341), Some(mm(4.0)));
    assert_eq!(to.dialect, None);
    #[cfg(feature = "with-gcode-params")]
    {
        use crate::processing::params::Key;
        assert_eq!(to.params.get(Key::number(500), 2), Some(mm(1.5)));
        to.restore(false, false, true);
        assert_eq!(to.params.get(Key::number(500), 0), Some(math::ZERO));
    }
}

#[test]
fn boring_by_hand() {
    let mut b = Bench::new();
    b.run("G0 Z5", &["RAPID 0 0 5"]);
    b.run("S500 M3", &["M3 127.5"]);
    b.run("G99 G88 X1 Y1 Z-3 R1 P0.5 F100", &[
        "RAPID 1 1 5", "RAPID 1 1 1", "FEED 1 1 -3 F100", "DWELL 500", "M5 0", "Pause(Program)", "RAPID 1 1 1", "M3 127.5",
    ]);
    b.run("M5", &["M5 0"]);
    b.run("X2 P0", &["RAPID 2 1 1", "FEED 2 1 -3 F100", "Pause(Program)", "RAPID 2 1 1"]);
}

#[test]
fn back_boring() {
    let mut b = Bench::new();
    b.run("G0 Z5", &["RAPID 0 0 5"]);
    let hole = "G98 G87 X10 Y10 Z-20 R1 I-3 K-15 F100";
    b.refused(hole, error::TAP_SPINDLE);
    b.run("S500 M3", &["M3 127.5"]);
    b.run(hole, &[
        "RAPID 10 10 5", "RAPID 10 10 1", "M5 0", "Pause(Orient)", "Under(true)", "RAPID 7 10 1", "RAPID 7 10 -20",
        "RAPID 10 10 -20", "M3 127.5", "FEED 10 10 -15 F100", "FEED 10 10 -20 F100", "M5 0", "Pause(Orient)",
        "RAPID 7 10 -20", "RAPID 7 10 5", "RAPID 10 10 5", "M3 127.5", "Under(false)",
    ]);
    // The next holes keep everything
    let next = b.try_run("G99 X20").unwrap();
    assert_eq!((next[5].as_str(), next[14].as_str()), ("RAPID 17 10 1", "RAPID 17 10 1"), "{:?}", next);
    // The top from the bottom, and the shift along the axes of a turned system
    b.run("G80", &[]);
    b.run("G10 L2 P1 R90", &[]);
    let turned = b.try_run("G91 G87 X0 Y0 Z-21 R0 J2 K5").unwrap();
    assert!(turned.iter().any(|s| s == "RAPID 18 10 -20") && turned.iter().any(|s| s == "FEED 20 10 -15 F100"), "{:?}", turned);
    b.run("G90 G80 G10 L2 P1 R0", &[]);
    b.refused("G87 X10 Z-20 R1 K-15", error::MISSING_WORD);
    b.refused("G87 X10 Z-20 R1 I0 K-15", error::MISSING_WORD);
    b.refused("G87 X10 Z-20 R1 I3", error::MISSING_WORD);
    b.refused("G87 X10 Z-20 R1 I3 K-15 P1", error::UNSUPPORTED);
    b.refused("G87 X10 Z-20 R1 I3 K2", error::INVALID_TARGET);
    b.refused("G87 X10 Z-20 R1 I3 K-21", error::INVALID_TARGET);
    b.refused("G18 G87 X10 Y-20 Z1 R1 I3 K-15", error::UNSUPPORTED);
}

#[test]
fn inputs_and_outputs() {
    let mut b = Bench::new();
    #[cfg(feature = "with-fan-layer")]
    {
        let set = |percent: u8, now: bool| alloc::format!("Output {{ output: 0, percent: {}, now: {} }}", percent, now);
        // Before the move of its line
        b.run("G1 X5 F100 M62 P0", &[&set(100, false), "FEED 5 0 0 F100"]);
        b.run("M63 P0", &[&set(0, false)]);
        b.run("M64 P0", &[&set(100, true)]);
        b.run("M65 P0", &[&set(0, true)]);
        b.run("M67 E0 Q40.4", &[&set(40, false)]);
        b.run("M68 E0 Q100", &[&set(100, true)]);
        b.refused("M67 E0 Q101", error::OUT_OF_RANGE);
        b.refused("M67 E0", error::MISSING_WORD);
        b.refused("M62", error::MISSING_WORD);
        b.refused("M62 P0 M63 P0", error::REPEATED_WORD);
        b.refused("M62 M63 P0", error::MODAL_GROUP);
        b.refused("G4 P0 M62", error::AXIS_CONFLICT);
        b.refused("M62 P0 Q1", error::UNUSED_WORDS);
        // With the compensation on they stay between the same moves
        #[cfg(feature = "with-cutter-comp")]
        {
            b.run("G0 X0 Y0", &["RAPID 0 0 0"]);
            b.run("G41.1 D2 G1 X10 F100", &[]);
            b.run("X20", &["FEED 10 1 0 F100"]);
            b.run("M62 P0", &[]);
            b.run("X30", &["FEED 20 1 0 F100", &set(100, false)]);
            b.refused("M66 P0", error::COMP_ACTIVE);
            b.run("G40 G1 X40", &["FEED 30 1 0 F100", "FEED 40 0 0 F100"]);
        }
    }
    b.refused("M62 P7", error::OUT_OF_RANGE);
    let wait = b.try_run("M66 P5 L3 Q2").unwrap();
    assert!(wait.len() == 1 && wait[0].starts_with("Wait(Wait { input: 5, until: On, timeout_s: 2"), "{:?}", wait);
    b.refused("M66 P5 L3", error::MISSING_WORD);
    b.refused("M66 P5 L5 Q1", error::OUT_OF_RANGE);
    b.refused("M66 L3 Q1", error::MISSING_WORD);
    b.refused("M66 E0 L0", error::OUT_OF_RANGE);
    #[cfg(feature = "with-gcode-params")]
    for (input, value) in [(Some(true), 1.0), (Some(false), 0.0), (None, -1.0)] {
        b.interpreter.set_waited(input);
        assert_eq!(b.interpreter.system_parameter(5399), mm(value));
    }
}

/// A program read up to a line, and how it begins there
#[cfg(feature = "with-print-job")]
fn read_up_to(b: &mut Bench, lines: &[&str]) -> Result<Vec<String>, Option<u16>> {
    let real = b.machine.position;
    b.interpreter.scan_begin(real);
    for line in lines {
        b.try_run(line).unwrap();
        let at = b.machine.position.unwrap();
        b.interpreter.check_moved(&at);
    }
    b.machine.position = real;
    let approach = b.interpreter.scan_end()?;
    Ok(b.steps(&Block::new(), Execution::approaching(approach)).unwrap())
}

#[cfg(feature = "with-print-job")]
#[test]
fn a_program_begins_at_a_line() {
    let mut b = Bench::new();
    b.interpreter.laser_mode = false;
    let before = ["G20 G0 X1 Y2 Z1", "S500 M3", "M8", "G21 G10 L2 P2 X10", "G55 G1 X20 Z-3 F150", "G91"];
    assert_eq!(read_up_to(&mut b, &before).unwrap(), [
        "RAPID 0 0 1000", "RAPID 30 50.8 1000", "Pause(Approach)", "M3 127.5", "M8", "FEED 30 50.8 -3 F150",
    ]);
    // The rest of the program finds its modes and its offsets
    b.run("X5", &["FEED 35 50.8 -3 F150"]);
    b.run("G90 X0", &["FEED 10 50.8 -3 F150"]);

    // A laser only burns once it is down
    let mut b = Bench::new();
    b.interpreter.laser_mode = true;
    assert_eq!(read_up_to(&mut b, &["S500 M3", "G1 X10 F200"]).unwrap(), [
        "RAPID 0 0 1000", "RAPID 10 0 1000", "Pause(Approach)", "FEED 10 0 0 F200", "M3 127.5",
    ]);

    // Another tool, or in a contour
    let mut b = Bench::new();
    b.run("M61 Q1", &[]);
    assert_eq!(read_up_to(&mut b, &["T2 M6"]), Err(Some(2)));
    b.interpreter.check_end();
    assert_eq!(read_up_to(&mut b, &["T2 M6", "G0 X3", "T1 M6"]).unwrap()[1], "RAPID 3 0 1000");
    #[cfg(feature = "with-cutter-comp")]
    assert_eq!(read_up_to(&mut b, &["G0 X0 Y0", "G41.1 D2 G1 X10 F100"]), Err(None));
}
