use super::programs_tests::{Move, run};
use super::*;
use std::{format, string::String, vec, vec::Vec};

type P = [f64; 2];

fn sub(a: P, b: P) -> P {
    [a[0] - b[0], a[1] - b[1]]
}

fn norm(a: P) -> f64 {
    a[0].hypot(a[1])
}

/// The steps of a program, each one with where it begins
fn steps(program: &str) -> Result<Vec<Step>, String> {
    let mut interpreter = Interpreter::new();
    let mut at = TVector::new_with_coord(CoordSel::motion_relevant_axis(), Some(math::ZERO));
    let mut out = Vec::new();
    for line in program.lines() {
        let mut block = Block::new();
        for word in line.split_whitespace() {
            let (ch, value) = word.split_at(1);
            let value: f64 = value.parse().unwrap();
            block.push(ch.to_ascii_lowercase().chars().next().unwrap(), Some(((value * 1e4).round() as i32, 4)));
        }
        interpreter.check(&block).map_err(|e| format!("{line}: {e}"))?;
        let mut run = Execution::new();
        loop {
            let machine = Machine { position: Some(at), rapid: Real::from_lit(5000, 0), travel: Some((Real::from_lit(-1000, 0), Real::from_lit(1000, 0))) };
            match interpreter.next(&block, &mut run, &machine).map_err(|e| format!("{line}: {e:?}"))? {
                None => break,
                Some(step) => {
                    let target: Option<TVector<Real>> = match &step {
                        Step::Run(GCodeValue::G0(t)) => Some(t.into()),
                        Step::Run(GCodeValue::G1(t)) => Some(t.as_vector()),
                        Step::Run(GCodeValue::G2(t) | GCodeValue::G3(t)) => Some(t.coords.as_vector()),
                        _ => None,
                    };
                    if let Some(t) = target {
                        at.assign_if_set(CoordSel::motion_relevant_axis(), &t);
                    }
                    out.push(step);
                }
            }
        }
    }
    Ok(out)
}

/// Points along the moves of a program, every 0.05 mm or less, each one with the number of its move
fn points(steps: &[Step]) -> Vec<(usize, P)> {
    let mut at = [0.0, 0.0];
    let mut out = Vec::new();
    let r = |v: Option<Real>, or: f64| v.map_or(or, |v| v.to_f64());
    for (k, step) in steps.iter().enumerate() {
        let around = |t: &crate::processing::ARC, clockwise: bool| {
            let real = |v: f64| super::programs_tests::real(v);
            let to = [r(t.coords.x, at[0]), r(t.coords.y, at[1])];
            let g = hwa::controllers::motion_control::ArcGeometry::new(
                (real(at[0]), real(at[1])), (real(to[0]), real(to[1])), (t.i, t.j), t.r, clockwise).unwrap();
            (to, Some(([g.center.0.to_f64(), g.center.1.to_f64()], if clockwise { -1.0 } else { 1.0 })))
        };
        let (to, center) = match step {
            Step::Run(GCodeValue::G0(t)) => ([r(t.x, at[0]), r(t.y, at[1])], None),
            Step::Run(GCodeValue::G1(t)) => ([r(t.x, at[0]), r(t.y, at[1])], None),
            Step::Run(GCodeValue::G2(t)) => around(t, true),
            Step::Run(GCodeValue::G3(t)) => around(t, false),
            _ => continue,
        };
        match center {
            None => {
                let n = (norm(sub(to, at)) / 0.05).ceil().max(1.0) as usize;
                for i in 0..=n {
                    let f = i as f64 / n as f64;
                    out.push((k, [at[0] + (to[0] - at[0]) * f, at[1] + (to[1] - at[1]) * f]));
                }
            }
            Some((c, sense)) => {
                let (a, b) = (sub(at, c), sub(to, c));
                assert!((norm(a) - norm(b)).abs() < 0.01, "not an arc: {:?} {:?}", norm(a), norm(b));
                let mut angle = sense * (b[1].atan2(b[0]) - a[1].atan2(a[0]));
                if angle <= 1e-4 {
                    angle += std::f64::consts::TAU;
                }
                let n = (angle * norm(a) / 0.05).ceil().max(1.0) as usize;
                for i in 0..=n {
                    let t = a[1].atan2(a[0]) + sense * angle * i as f64 / n as f64;
                    out.push((k, [c[0] + norm(a) * t.cos(), c[1] + norm(a) * t.sin()]));
                }
            }
        }
        at = to;
    }
    out
}

/// Where the moves end
fn ends(program: &str) -> Vec<[f64; 3]> {
    run(program.as_bytes(), &mut tooled()).moves.iter().filter_map(|m| match m {
        Move::Rapid(p) | Move::Feed(p) | Move::Arc(p) => Some(*p),
        _ => None,
    }).collect()
}

/// With a tool 1 of radius 2
fn tooled() -> Interpreter {
    let mut interpreter = Interpreter::new();
    interpreter.tools[0].radius = Real::from_lit(2, 0);
    interpreter
}

fn assert_ends(program: &str, expected: &[[f64; 2]]) {
    let got = ends(program);
    let same = got.len() == expected.len() && got.iter().zip(expected).all(|(g, e)| (g[0] - e[0]).abs() < 2e-3 && (g[1] - e[1]).abs() < 2e-3);
    assert!(same, "{program}\n{got:?}\nexpected {expected:?}");
}

#[test]
fn around_a_square() {
    // Outside, clockwise with the tool on the left: an arc around each corner
    assert_ends(
        "G1 X10 F100\nG41 D1 Y10\nY20\nX20\nG40 X30 Y30\n",
        &[[10.0, 0.0], [8.0, 10.0], [8.0, 20.0], [10.0, 22.0], [20.0, 22.0], [30.0, 30.0]],
    );
}

#[test]
fn inside_a_square() {
    // Inside, the moves are cut at the inner corners
    assert_ends(
        "G1 X20 Y30 F100\nG41 D1 Y20\nX30\nY40\nX10\nY20\nX20\nG40 Y30\n",
        &[[20.0, 30.0], [22.0, 22.0], [28.0, 22.0], [28.0, 38.0], [12.0, 38.0], [12.0, 22.0], [20.0, 22.0], [20.0, 30.0]],
    );
}

#[test]
fn after_g40_it_goes_on_from_the_point_programmed() {
    // Up first, where it is
    assert_ends("G1 X10 F100\nG41 D1 Y10\nY20\nG40\nG0 Z5\nG0 Y30\nG91 X5\n",
        &[[10.0, 0.0], [8.0, 10.0], [8.0, 20.0], [8.0, 20.0], [10.0, 30.0], [15.0, 30.0]]);
    assert_ends("G1 X10 F100\nG41 D1 Y10\nY20\nG91 G40 X5\n",
        &[[10.0, 0.0], [8.0, 10.0], [8.0, 20.0], [15.0, 20.0]]);
    assert!(steps("G41.1 D4 G1 X10 F100\nX20\nG40\nG2 X30 I5").unwrap_err().ends_with("(92)"));
}

/// Stopped in the middle, or refused, nothing cuts without it
#[test]
fn a_contour_lost_waits_for_g40() {
    // One that does not fit. (What is refused before it does anything, as `G18`, loses nothing)
    let program = "G42 D1 G1 X20 F100\nX30\nY-1\nX20\nY5\nM5\nG28\nG0 X1\nG40 G0 X3\nX4\n";
    let out = run(program.as_bytes(), &mut tooled());
    let codes: Vec<&str> = out.refused.iter().map(|(_, why)| if why.contains("91") { "91" } else if why.contains("90") { "90" } else { "?" }).collect();
    assert_eq!(codes, ["91", "90", "90", "90"], "{:?}", out.refused);
    assert!(matches!(out.moves[out.moves.len() - 2..], [Move::Rapid(a), Move::Rapid(b)] if (a[0], b[0]) == (3.0, 4.0)), "{:?}", out.moves);
    let mut interpreter = tooled();
    run(b"G41 D1 G1 X20 F100\nX30\n", &mut interpreter);
    interpreter.stops(interpreter.comp_stops + 1);
    assert_eq!(run(b"X40\n", &mut interpreter).refused.len(), 1);
    assert_eq!(run(b"M30\nX40\n", &mut interpreter).refused.len(), 0);
}

/// The one of the guide (doc/GCODE_DIALECTS.md)
#[test]
fn the_example_of_the_guide() {
    let out = run(b"T1 M6\nG0 X-10 Y-10\nG41 D1 G1 X0 Y0 F600\nY50\nX50\nG40 G0 X70 Y70\n", &mut tooled());
    assert!(out.refused.is_empty(), "{:?}", out.refused);
    assert!(out.moves.iter().any(|m| matches!(m, Move::Feed(p) if (p[0] + 2.0).abs() < 1e-3 && (p[1] - 50.0).abs() < 1e-3)), "{:?}", out.moves);
}

#[test]
fn into_a_cusp() {
    // The arc comes down beside the line that goes up: the tool on their inner side stops where it fits
    let ends = ends("G1 X30 Y-10 F100\nG42.1 D1 X30 Y0\nG3 X10 Y0 I-10\nG1 Y30\nG40 X0\n");
    let last = ends[ends.len() - 3];
    assert!((last[0] - 10.5).abs() < 2e-3 && (last[1] - 4.472).abs() < 2e-3, "{ends:?}");
}

#[test]
fn what_is_between_two_moves_keeps_its_place() {
    let out = steps("G41.1 D4 G1 X10 F100\nX20\nZ-3\nM8\nG4 P1\nY20\nX0\nG40 Y40\n").unwrap();
    let kinds: Vec<&str> = out.iter().map(|s| match s {
        Step::Run(GCodeValue::G1(t)) if t.x.is_none() && t.y.is_none() => "z",
        Step::Run(GCodeValue::G1(t)) if t.x.is_none() => "y",
        Step::Run(GCodeValue::G1(_)) => "line",
        Step::Run(GCodeValue::G3(_) | GCodeValue::G2(_)) => "arc",
        Step::Run(GCodeValue::M8) => "m8",
        Step::Run(GCodeValue::G4(_)) => "dwell",
        _ => "?",
    }).collect();
    assert_eq!(kinds, vec!["line", "line", "z", "m8", "dwell", "line", "line", "line"]);
}

#[test]
fn refused() {
    for (program, code) in [
        // The tool does not fit
        ("G41.1 D10 G1 X10 F100\nX20\nG3 X20 Y6 J3\nG40 X0", 91),
        ("G41.1 D10 G1 X10 F100\nX20\nY2\nX10\nY20\nG40 X0", 91),
        // The first move
        ("G41.1 D4 G2 X10 I5 F100", 92),
        ("G41.1 D10 G1 X3 F100", 92),
        // What can not be done meanwhile
        ("G41.1 D4 G1 X10 F100\nG41.1 D4", 90),
        ("G41.1 D4 G1 X10 F100\nG18", 90),
        ("G41.1 D4 G1 X10 F100\nG55 X0", 90),
        ("G41.1 D4 G1 X10 F100\nG92 X0", 90),
        ("G41.1 D4 G1 X10 F100\nG81 X1 Z-1 R1", 90),
        ("G41.1 D4 G1 X10 F100\nT2 M6", 90),
        ("G41 D99 G1 X10 F100", 38),
        ("G42.1 G1 X10 F100", 28),
    ] {
        let out = steps(program);
        let said = out.as_ref().err().cloned().unwrap_or_default();
        assert!(said.ends_with(&format!(": {code}")) || said.ends_with(&format!("Error({code})")), "{program}: {out:?}");
    }
}

#[test]
fn it_ends_with_its_program() {
    let out = steps("G42.1 D4 G1 X10 F100\nX20\nM30").unwrap();
    assert!(matches!(out.last(), Some(Step::End)));
    assert_eq!(points(&out).last().map(|(_, p)| p.map(|v| v.round())), Some([20.0, -2.0]));
}

#[test]
fn in_the_other_planes() {
    for (plane, a, b) in [("G18", 'Z', 'X'), ("G19", 'Y', 'Z')] {
        let out = steps(&format!("{plane}\nG41.1 D4 G1 {a}10 F100\n{a}20\n{b}-20\nG40 {b}-40")).unwrap();
        let Some(Step::Run(GCodeValue::G1(t))) = out.get(2) else { panic!("{out:?}") };
        let v: TVector<Real> = t.as_vector();
        let axis = |c| v.get_coord(match c { 'X' => CoordSel::X, 'Y' => CoordSel::Y, _ => CoordSel::Z }).unwrap().to_f64();
        assert!((axis(a) - 20.0).abs() < 1e-3 && (axis(b) - 2.0).abs() < 1e-3, "{plane} {out:?}");
        assert!(matches!(out.get(3), Some(Step::Run(GCodeValue::G2(_)))), "{plane} {out:?}");
    }
}

#[test]
fn the_tool_never_cuts_the_contour() {
    // Contours at random, of lines and arcs: the center stays at the radius of all of what was cut
    let mut seed = 7u64;
    let mut random = move || {
        seed = seed.wrapping_mul(6364136223846793005).wrapping_add(1442695040888963407);
        (seed >> 33) as f64 / (1u64 << 31) as f64
    };
    let (mut right, mut refused) = (0, 0);
    for _ in 0..200 {
        let left = random() < 0.5;
        let r = 0.5 + random() * 2.5;
        let round = |v: f64| (v * 1000.0).round() / 1000.0;
        let r = round(r);
        // The contour turns either way, along a way that goes on (it does not cross itself)
        let mut at = [60.0, 60.0];
        let mut heading = random() * 1.0;
        let mut program = format!("G1 X50 Y60 F100\nG4{} D{} X{} Y{}\n", if left { "1.1" } else { "2.1" }, r * 2.0, at[0], at[1]);
        let mut contour = format!("G0 X{} Y{}\n", at[0], at[1]);
        for _ in 0..4 {
            heading = (heading + (random() - 0.5) * 2.0).clamp(-1.2, 1.2);
            let long = 8.0 + random() * 12.0;
            let to = [round(at[0] + long * heading.cos()), round(at[1] + long * heading.sin())];
            let line = match (random() * 3.0) as u8 {
                0 => format!("G1 X{} Y{}\n", to[0], to[1]),
                k => format!("G{} X{} Y{} R{}\n", 1 + k, to[0], to[1], round(long * (0.8 + random()))),
            };
            program += &line;
            contour += &line;
            at = to;
        }
        contour = contour.replacen("G0", "F100 G0", 1);
        program += &format!("G40 G1 X{} Y{}\n", at[0] + 30.0, at[1]);
        let out = match steps(&program) {
            Ok(out) => out,
            Err(e) => {
                assert!(e.ends_with("(91)"), "{program}{e}");
                refused += 1;
                continue;
            }
        };
        right += 1;
        let wall = points(&steps(&contour).unwrap());
        let wall: Vec<P> = wall.iter().filter(|(k, _)| *k > 0).map(|(_, p)| *p).collect();
        let path = points(&out);
        let last = path.last().unwrap().0;
        // Neither the first two moves (up to the contour) nor the one that leaves it
        for (k, p) in path.iter().filter(|(k, _)| *k > 1 && *k < last) {
            let near = wall.iter().map(|w| norm(sub(*w, *p))).fold(f64::MAX, f64::min);
            assert!((near - r).abs() < 0.012, "{program}move {k} at {p:?}: {near} from the contour, not {r}\n{out:?}");
        }
    }
    assert!(right > 100 && right + refused == 200, "{right} right, {refused} refused");
}
