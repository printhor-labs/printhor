//! The expressions, the parameters and the flow control of the programs
use super::programs_tests::{Move, Program, run};
use super::*;
use crate::processing::GCodeLineParser;
use crate::processing::params::{self, Key, Scope, error as wrong};
use alloc::string::String;
use alloc::vec::Vec;
use hwa::CommChannel;

/// The value of an expression, as the parser would give its text
fn eval(text: &str) -> Result<f64, u8> {
    let machine = Interpreter::new();
    eval_in(&machine, text)
}

fn eval_in(machine: &Interpreter, text: &str) -> Result<f64, u8> {
    let text: String = text.chars().filter(|c| *c != ' ').collect::<String>().to_lowercase();
    params::value(text.as_bytes(), Scope { machine, level: 0 }).map(|v| v.to_f64())
}

#[test]
fn expressions_have_their_value() {
    for (text, expected) in [
        ("[1 + 2 * 3]", 7.0),
        ("[[1 + 2] * 3]", 9.0),
        ("[10 - 4 - 3]", 3.0),
        ("[2 * 3 ** 2]", 18.0),
        ("[2 ** 3 ** 2]", 64.0),
        ("[2 ** -1]", 0.5),
        ("[4 ** 0.5]", 2.0),
        ("[-2 ** 3]", -8.0),
        ("-[3]", -3.0),
        ("[ - 3 + 5]", 2.0),
        ("[3 * -2]", -6.0),
        ("[7 MOD 3]", 1.0),
        ("[-7 MOD 3]", 2.0),
        ("[1 LT 2]", 1.0),
        ("[1 + 1 GT 2 AND 1]", 0.0),
        ("[1 + 1 GE 2 AND 5]", 1.0),
        ("[1 EQ 1.00001]", 1.0),
        ("[1 NE 1.01]", 1.0),
        ("[0 OR 0]", 0.0),
        ("[1 XOR 1]", 0.0),
        ("[3 LE 2]", 0.0),
        ("SIN[30]", 0.5),
        ("COS[60]", 0.5),
        ("SIN[390]", 0.5),
        ("COS[-60]", 0.5),
        ("TAN[45]", 1.0),
        ("ASIN[0.5]", 30.0),
        ("ACOS[0.5]", 60.0),
        ("ATAN[1]/[1]", 45.0),
        ("ATAN[1]/[-1]", 135.0),
        ("[ATAN[1]/[1] / 9]", 5.0),
        ("SIN[10]", 0.173648),
        ("COS[200]", -0.939693),
        ("TAN[80]", 5.671282),
        ("ASIN[0.1]", 5.739170),
        ("ASIN[-1]", -90.0),
        ("ACOS[-0.9]", 154.158067),
        ("ATAN[1]/[2]", 26.565051),
        ("ATAN[-5]/[1]", -78.690068),
        ("LN[10]", 2.302585),
        ("EXP[1]", 2.718282),
        ("[2 ** 0.3]", 1.231144),
        ("SQRT[2.25]", 1.5),
        ("ABS[-4]", 4.0),
        ("ROUND[2.6]", 3.0),
        ("FIX[-2.6]", -3.0),
        ("FUP[2.1]", 3.0),
        ("LN[EXP[2]]", 2.0),
        ("[ATAN[1]/[-1000000]]", 179.999943),
        ("LN[2000000000]", 21.416413),
        ("0.123456789012345678901", 0.123456789),
        ("#5", 0.0),
        ("EXISTS[#<nope>]", 0.0),
        ("EXISTS[#99999]", 0.0),
        ("EXISTS[#<_x>]", 1.0),
        ("#<_metric>", 1.0),
        ("#5220", 1.0),
    ] {
        let v = eval(text).unwrap_or_else(|e| panic!("{text}: error {e}"));
        assert!((v - expected).abs() < 2e-5, "{text}: {v}, not {expected}");
    }
}

/// Everything that is wrong is an error, never a panic
#[test]
fn wrong_expressions_are_refused() {
    for (text, expected) in [
        ("[1/0]", wrong::DIVISION_BY_ZERO),
        ("[1 MOD 0]", wrong::DIVISION_BY_ZERO),
        ("SQRT[-1]", wrong::OUT_OF_RANGE),
        ("ASIN[2]", wrong::OUT_OF_RANGE),
        ("LN[0]", wrong::OUT_OF_RANGE),
        ("[-2 ** 0.5]", wrong::OUT_OF_RANGE),
        ("[1 + ]", wrong::SYNTAX),
        ("[1", wrong::SYNTAX),
        ("[1]]", wrong::SYNTAX),
        ("[1 2 3 x]", wrong::SYNTAX),
        ("", wrong::SYNTAX),
        (".", wrong::SYNTAX),
        ("#<>", wrong::SYNTAX),
        ("ATAN[1]", wrong::SYNTAX),
        ("FOO[1]", wrong::UNKNOWN_OPERATION),
        ("#<nope>", wrong::INVALID_PARAMETER),
        ("#1.5", wrong::INVALID_PARAMETER),
        ("#-1", wrong::INVALID_PARAMETER),
        ("#0", wrong::INVALID_PARAMETER),
        ("#9999", wrong::INVALID_PARAMETER),
        ("[1000000 * 1000000]", wrong::INVALID_RESULT),
        ("[10 ** 60]", wrong::INVALID_RESULT),
        ("EXP[1000]", wrong::INVALID_RESULT),
        ("1234567890123456789", wrong::INVALID_RESULT),
        (&"[".repeat(60), wrong::TOO_DEEP),
        (&"-".repeat(60), wrong::TOO_DEEP),
    ] {
        assert_eq!(eval(text), Err(expected), "{text}");
    }
}

/// Texts put together at random: an error or a value, but no panic (nor an overflow of the stack)
#[test]
fn no_text_panics() {
    const PARTS: [&str; 34] = [
        "[", "]", "#", "<", ">", "<a>", "1", "0", "9999999", ".", "-", "+", "*", "**", "/", "mod", "eq", "and", "xor", "sin",
        "cos", "tan", "atan", "ln", "exp", "sqrt", "acos", "exists", "round", "fix", "5.5", "0.0001", "=", "é",
    ];
    let mut seed = 12345u32;
    let mut next = |n: usize| {
        seed = seed.wrapping_mul(1_103_515_245).wrapping_add(12345);
        (seed >> 16) as usize % n
    };
    let machine = Interpreter::new();
    let mut right = 0;
    for _ in 0..60_000 {
        let text: String = (0..1 + next(9)).map(|_| PARTS[next(PARTS.len())]).collect();
        let scope = Scope { machine: &machine, level: 0 };
        let _ = params::assignment(text.as_bytes(), scope);
        right += usize::from(params::value(text.as_bytes(), scope).is_ok());
    }
    assert!(right > 100, "{right}");
}

/// Where a program goes, by its feeds and rapids
fn path(program: &str) -> Vec<[f64; 3]> {
    let out = run(program.as_bytes(), &mut Interpreter::new());
    assert_eq!(out.refused, [], "{program}");
    out.moves
        .iter()
        .filter_map(|m| match m {
            Move::Rapid(p) | Move::Feed(p) => Some(*p),
            _ => None,
        })
        .collect()
}

fn xs(program: &str) -> Vec<f64> {
    path(program).iter().map(|p| (p[0] * 1000.0).round() / 1000.0).collect()
}

/// Why each line of a program is refused
fn refused(program: &str) -> Vec<(u32, String)> {
    run(program.as_bytes(), &mut Interpreter::new()).refused
}

#[test]
fn parameters_of_a_program() {
    assert_eq!(xs("#1=2 #2=[#1+3]\nG0 X#1\nG0 X#2\n"), [2.0, 3.0], "a line reads what was before it");
    assert_eq!(xs("#1=5\n#1=7 G0 X#1\nX#1\n"), [5.0, 7.0]);
    assert_eq!(xs("#<my depth> = 4\n#3=1\n#1=3\nG0 X#<MyDepth>\nX##1\nX#[#1 - 2]"), [4.0, 1.0, 3.0]);
    assert_eq!(xs("#1=1\nG#1 F100 X[#1 * 10]\nG[90 + 1] X1\n"), [10.0, 11.0], "also the codes");
    assert_eq!(xs("G20\nG0 X[1/2]\nX[#5420 + 1]\n"), [12.7, 38.1], "in the units of the program");
    assert_eq!(xs("G10 L2 P2 X10\nG55 G0 X5\nX[#5420 * 2]\nG53 X[#5241]\n"), [15.0, 20.0, 10.0]);
    assert_eq!(refused("G0 X[1/0]\n")[0].1, "error:72");
    assert_eq!(refused("#5221=3\n")[0].1, "error:74");
    assert_eq!(refused("G0 X#<nope>\n")[0].1, "error:74");
    assert_eq!(refused("M114 S[1/0]\n")[0].1, "error:72");
    // An assignment of a line refused has no effect
    let mut machine = Interpreter::new();
    run(b"#1=1\n#1=2 X[1/0]\n", &mut machine);
    assert_eq!(machine.params.get(Key::number(1), 0).map(|v| v.to_f64()), Some(1.0));
    assert_eq!(machine.params.used(), 1);
}

#[test]
fn conditions_and_loops() {
    let count = "#1=0\no1 while [#1 LT 3]\n#1=[#1+1]\nG0 X#1\no1 endwhile\nX9\n";
    assert_eq!(xs(count), [1.0, 2.0, 3.0, 9.0]);
    assert_eq!(xs(&count.replace('\n', "\r\n")), [1.0, 2.0, 3.0, 9.0]);
    assert_eq!(xs("o1 while [0]\nG0 X1\no1 endwhile\nG0 X2\n"), [2.0]);
    assert_eq!(xs("#1=0\no1 do\n#1=[#1+1]\nG0 X#1\no1 while [#1 LT 2]\nX9\n"), [1.0, 2.0, 9.0]);
    assert_eq!(xs("G91\no1 repeat [3]\nG0 X1\no1 endrepeat\no2 repeat [0]\nX5\no2 endrepeat\n"), [1.0, 2.0, 3.0]);
    let branch = |v: &str| {
        xs(&alloc::format!(
            "#1={v}\no1 if [#1 EQ 1]\nG0 X1\no1 elseif [#1 EQ 2]\nG0 X2\no1 elseif [#1 EQ 3]\nG0 X3\no1 else\nG0 X4\no1 endif\nG0 X9\n"
        ))
    };
    for v in 1..=4 {
        assert_eq!(branch(&alloc::format!("{v}")), [f64::from(v), 9.0]);
    }
    // Out of a loop, and to its next turn, from blocks within it
    let jump = |word: &str, begin: &str, end: &str| {
        xs(&alloc::format!(
            "#1=0\no1 {begin}\n#1=[#1+1]\no2 if [#1 EQ 2]\no1 {word}\no2 endif\nG0 X#1\no1 {end}\nG0 X9\n"
        ))
    };
    for (begin, end) in [("while [#1 LT 4]", "endwhile"), ("do", "while [#1 LT 4]"), ("repeat [4]", "endrepeat")] {
        assert_eq!(jump("continue", begin, end), [1.0, 3.0, 4.0, 9.0], "{begin}");
        assert_eq!(jump("break", begin, end), [1.0, 9.0], "{begin}");
    }
}

#[test]
fn subroutines() {
    // Before and after the program, by number and by name
    assert_eq!(xs("o100 sub\nG0 X#1\nX#2\no100 endsub\no100 call [1] [2]\no100 call [3]\n"), [1.0, 2.0, 3.0, 0.0]);
    assert_eq!(xs("o<go> call [4]\nG0 X9\nM2\no<go> sub\nG0 X#1\no<go> endsub\n"), [4.0, 9.0]);
    assert_eq!(xs("o1 call\no1 sub\nG0 X1\no1 endsub"), [1.0], "without the end of the last line");
    // What they give, and their own parameters
    assert_eq!(
        xs("o1 sub\n#<a>=[#1*2]\n#5=1\n#<_g>=7\no1 endsub [#<a>+1]\n#<a>=5 #5=6\no1 call [10]\nG0 X#<_value>\nX#<a>\nX#5\nX#<_g>\n"),
        [21.0, 5.0, 6.0, 7.0]
    );
    // Back from the middle of a loop
    assert_eq!(
        xs("o1 sub\no2 while [1]\no3 if [#1 GT 2]\no1 return [#1]\no3 endif\n#1=[#1+1]\no2 endwhile\no1 endsub\no1 call [0]\nG0 X#<_value>\n"),
        [3.0]
    );
    assert_eq!(xs("o1 sub\no7 return [4]\no1 endsub\no1 call\nG0 X#<_value>\n"), [4.0], "the label of a return is any");
    // It calls itself
    let factorial = "o<f> sub\no1 if [#1 LE 1]\no<f> return [1]\no1 endif\no<f> call [#1-1]\no<f> endsub [#1*#<_value>]\n";
    assert_eq!(xs(&alloc::format!("{factorial}o<f> call [5]\nG0 X#<_value>\n")), [120.0]);
    // As Fanuc
    assert_eq!(xs("%\nO1000 (MAIN)\nG91\nM98 P200 L2\nM98 P200\nM30\nO200\nG0 X1\nM99\n%\n"), [1.0, 2.0, 3.0]);
}

#[test]
fn wrong_flow_control_is_refused() {
    for (program, code) in [
        ("o1 while [1]\nG0 X1\n", wrong::FLOW),
        ("o1 if [0]\nG0 X1\n", wrong::FLOW),
        ("o1 endwhile\n", wrong::FLOW),
        ("o1 else\n", wrong::FLOW),
        ("o1 endif\n", wrong::FLOW),
        ("o1 break\n", wrong::FLOW),
        ("o1 return\n", wrong::FLOW),
        ("o1 call\n", wrong::FLOW),
        ("o1 frobnicate\n", wrong::FLOW),
        ("o1 if\n", wrong::FLOW),
        ("o1 if [1/0]\n", wrong::DIVISION_BY_ZERO),
        ("o1 sub\no1 call\no1 endsub\no1 call\n", wrong::TOO_DEEP),
        ("M98 P77\n", wrong::FLOW),
    ] {
        let why = refused(program);
        assert!(why.iter().any(|(_, w)| w.contains(&alloc::format!(", {code})"))), "{program}: {why:?}");
    }
    assert!(!refused("M98\n").is_empty());
    assert!(!refused("G0 X1 M98 P1\n").is_empty());
}

/// More parameters than there is room for: refused, and the calls leave none behind
#[test]
fn the_room_of_the_parameters() {
    let program: String = (100..101 + params::CNC_PARAMS).map(|n| alloc::format!("#{n}=1\n")).collect();
    assert_eq!(refused(&program), [(params::CNC_PARAMS as u32 + 1, "error:83".into())]);
    let mut machine = Interpreter::new();
    run(b"o1 sub\n#<b>=2\no1 endsub\nG91\no2 repeat [500]\no1 call [1] [2]\no2 endrepeat\n", &mut machine);
    assert_eq!(machine.params.used(), 2, "only what it gave");
}

/// The lines of a host: parameters yes, but not what goes back
#[futures_test::test]
async fn hosts_have_no_flow_control() {
    use crate::processing::GCodeLineParserError as E;
    let channel = CommChannel::Sink;
    ask(channel, Some(true));
    let mut parser = GCodeLineParser::new(Program::new(b"o1 call\no1000\no1 while [1]\n"));
    assert_eq!(parser.next_gcode(channel).await.map(|_| ()), Err(E::Flow(0, wrong::NOT_IN_A_PROGRAM)));
    assert!(matches!(parser.next_gcode(channel).await.unwrap().value, GCodeValue::Block(b) if b.is_empty()));
    assert_eq!(parser.next_gcode(channel).await.map(|_| ()), Err(E::Flow(2, wrong::NOT_IN_A_PROGRAM)));
}

/// Runs a program with macro files
fn with_files(program: &str, files: &[(&str, &str)]) -> (super::programs_tests::Outcome, Interpreter) {
    let machine: &'static SharedInterpreter = alloc::boxed::Box::leak(alloc::boxed::Box::new(SharedInterpreter::new(Interpreter::new())));
    let mut stream = Program::new(program.as_bytes());
    stream.files = files.iter().map(|(name, text)| (String::from(*name), text.as_bytes().to_vec())).collect();
    let out = super::programs_tests::run_from(stream, machine);
    let after = machine.try_lock().unwrap().clone();
    (out, after)
}

fn rapids(out: &super::programs_tests::Outcome) -> Vec<f64> {
    out.moves.iter().filter_map(|m| if let Move::Rapid(p) | Move::Feed(p) = m { Some(p[0]) } else { None }).collect()
}

#[test]
fn macros_in_files() {
    let files = [
        ("100.ngc", "O100 (a label of Fanuc)\nG0 X#1\nG65 P200 A[#1 + 1]\nG0 X#1\nM99\nG0 X99\n"),
        ("200.ngc", "G0 X#1\n"),
        ("named.ngc", "o<other> sub\nG0 X50\no<other> endsub\no<named> sub\no<other> call\nG0 X#1\no<named> endsub [7]\nG0 X99\n"),
        ("m123.ngc", "G0 X[#16 + #12]\n"),
    ];
    // Nested, each one with its arguments, and back to the line after the call
    let (out, _) = with_files("#1=9\nG65 P100 A1\nG0 X#1\n", &files);
    assert_eq!((rapids(&out), out.refused.len()), (alloc::vec![1.0, 2.0, 1.0, 9.0], 0), "{:?}", out.refused);
    // Its own subroutines, its value
    let (out, _) = with_files("o<named> call [3]\nG0 X#<_value>\no<named> call [4]\n", &files);
    assert_eq!(rapids(&out), [50.0, 3.0, 7.0, 50.0, 4.0], "{:?}", out.refused);
    // The times, with the same arguments, and none
    let (out, _) = with_files("G65 P200 L3 A5\nG65 P200 L0 A6\nM98 P200 L2\n", &files);
    // `M98` has no arguments: nothing in `#1`
    assert_eq!((rapids(&out), out.refused.len()), (alloc::vec![5.0, 5.0, 5.0, 0.0, 0.0], 0), "{:?}", out.refused);
    let (out, _) = with_files("M123 P5 L2\n", &files);
    assert_eq!(rapids(&out), [7.0]);
    // The program has it: not the file
    let (out, _) = with_files("G65 P200 A1\nM30\nO200\nG0 X[#1 + 10]\nM99\n", &files);
    assert_eq!(rapids(&out), [11.0]);
    // More files than those whose place is kept
    let many: Vec<(String, String)> = (1..=7).map(|k| (alloc::format!("{k}.ngc"), alloc::format!("G0 X{k}\n"))).collect();
    let many: Vec<(&str, &str)> = many.iter().map(|(a, b)| (a.as_str(), b.as_str())).collect();
    let (out, _) = with_files("#2=0\no1 repeat [2]\nM98 P1\nM98 P2\nM98 P3\nM98 P4\nM98 P5\nM98 P6\nM98 P7\no1 endrepeat\n", &many);
    assert_eq!(rapids(&out), [1.0, 2.0, 3.0, 4.0, 5.0, 6.0, 7.0, 1.0, 2.0, 3.0, 4.0, 5.0, 6.0, 7.0], "{:?}", out.refused);
}

#[test]
fn macros_refused() {
    let files = [("100.ngc", "o1 if [1]\nG0 X1\n"), ("300.ngc", "G65 P300\n")];
    for (program, expected) in [
        ("G65 P7\n", "81"),
        ("G65 A1\n", "28"),
        ("G65 P100 M3\n", "36"),
        ("M199\n", "20"),
        ("o<none> call\n", "81"),
        // A block without its end, in its own file
        ("M98 P100\n", "81"),
        // It calls itself for ever
        ("G65 P300\n", "82"),
    ] {
        let (out, _) = with_files(program, &files);
        assert!(out.refused.first().is_some_and(|(_, why)| why.contains(expected)), "{program}: {:?}", out.refused);
    }
    // Those of this firmware are not macros
    let (out, _) = with_files("M114\n", &[("m114.ngc", "G0 X1\n")]);
    assert!(rapids(&out).is_empty());
}

#[test]
fn the_macro_of_m6() {
    let files = [("m6.ngc", "(DEBUG, from #<_current_tool>%d to #<_selected_tool>)\nG0 X[#<_selected_tool> * 10]\n")];
    let (out, after) = with_files("M3 S100\nT3 M6 G0 Y5\nG0 X1\nT3 M6\nT4\nM6\n", &files);
    assert_eq!(rapids(&out), [30.0, 30.0, 1.0, 40.0], "{:?}", out.refused);
    assert_eq!((after.tool, out.refused.len()), (4, 0), "{:?}", out.refused);
    assert_eq!(out.said, ["[MSG:from 0.0000 to 3]", "[MSG:from 3.0000 to 4]"]);
    // The one of the firmware within it
    let (out, after) = with_files("T3 M6\nG0 X1\n", &[("m6.ngc", "M6\nG0 X7\n")]);
    assert_eq!((rapids(&out), after.tool), (alloc::vec![7.0, 1.0], 3), "{:?}", out.refused);
    let (out, after) = with_files("M61 Q5\nM61\nM61 Q1.5\n", &[]);
    assert_eq!((after.tool, after.selected_tool, out.refused.len()), (5, 5, 2), "{:?}", out.refused);
}

#[test]
fn messages() {
    let (out, _) = with_files(
        "#1=2.5 #<Big One>=-3\n(MSG, It is #1)\nG0 X1 (print, #1%d, #1 and %.2f#<Big One>% #7x)\n/(MSG, no)\n(just a comment)\n(DEBUG, #<none>)\n",
        &[],
    );
    assert_eq!(out.said[0], "[MSG:It is #1]");
    assert_eq!(out.said[1], "[MSG:2.5000, 3 and -3.00% 0.00x]", "{:?}", out.said);
    assert!(out.said.iter().all(|s| !s.contains("just")));
}
