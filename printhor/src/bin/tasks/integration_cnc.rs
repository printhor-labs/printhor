//! T51: the RS274NGC dialect (`dialect-rs274ngc`) end to end, over the simulated serial port: the lines
//! a CAM and a GRBL host send, and where the machine goes. The language itself is tested by the unit
//! tests of `processing::rs274`
use super::{serial_until, expect_err};
use crate::hwa;
use crate::processing::{GCodeProcessor, rs274};
use alloc::format;
use alloc::string::String;
use embassy_time::{Duration, Instant, Timer};
use printhor_hwi_native::test_hooks;

const WAIT: Duration = Duration::from_secs(60);

struct Host<'a> {
    processor: &'a GCodeProcessor,
}

impl Host<'_> {
    /// A line answered with a single `ok`, its answer containing every text of `must`
    async fn ok(&self, line: &str, must: &[&str]) -> Result<String, String> {
        let out = serial_until(&format!("{}\n", line), "ok\n", WAIT).await;
        match out.lines().filter(|l| *l == "ok").count() == 1 && must.iter().all(|m| out.contains(m)) {
            true => Ok(out),
            false => Err(format!("{:?} answered {:?}, expected {:?}", line, out, must)),
        }
    }

    /// A line refused with a GRBL error code
    async fn refused(&self, line: &str, code: u8) -> Result<(), String> {
        expect_err(line);
        let needle = if cfg!(grbl_replies) { "error:" } else { "ok\n" };
        let out = serial_until(&format!("{}\n", line), needle, WAIT).await;
        match !cfg!(grbl_replies) || (out.contains(&format!("error:{}\n", code)) && !out.lines().any(|l| l == "ok")) {
            true => Ok(()),
            false => Err(format!("{:?} answered {:?}, expected error:{}", line, out, code)),
        }
    }

    /// The machine stands at X, Y, Z (machine frame) once the motion ends
    async fn at(&self, what: &str, expected: [f64; 3]) -> Result<(), String> {
        self.processor.wait_for_motion_idle().await;
        let p = self.processor.motion_planner.motion_status().get_current_position().world_pos;
        let p = [p.x, p.y, p.z].map(|v| v.map_or(f64::NAN, |v| v.to_f64()));
        match p.iter().zip(expected).all(|(a, b)| (a - b).abs() < 0.02) {
            true => Ok(()),
            false => Err(format!("{}: at {:?}, expected {:?}", what, p, expected)),
        }
    }

    /// Writes a file with `lines` on the SD card and runs it until it says `end`
    #[cfg(all(feature = "with-sd-card", feature = "with-print-job"))]
    async fn job(&self, lines: &[&str], end: &str) -> Result<(), String> {
        self.ok("M28 cnc.nc", &["Writing to file"]).await?;
        for line in lines {
            self.ok(line, &[]).await?;
        }
        self.ok("M29", &["Done saving file"]).await?;
        self.ok("M23 cnc.nc", &[]).await?;
        expect_err("the end of the job");
        let out = serial_until("M24\n", end, WAIT).await;
        // Let the job task close the file
        Timer::after(Duration::from_millis(300)).await;
        match out.contains(end) {
            true => Ok(()),
            false => Err(format!("The job {:?} answered {:?}, expected {:?}", lines, out, end)),
        }
    }

    /// `lines` sent at once, answered with an `ok` each one, and a `?` in between: with the first one still
    /// running, it is answered before it
    #[cfg(feature = "with-gcode-params")]
    async fn ahead(&self, lines: &str, count: usize) -> Result<(), String> {
        test_hooks::serial_port_1_capture_start();
        test_hooks::serial_port_1_input(lines.as_bytes()).await;
        Timer::after(Duration::from_millis(100)).await;
        test_hooks::serial_port_1_input(b"?").await;
        let deadline = Instant::now() + WAIT;
        while test_hooks::serial_port_1_captured().matches("ok\n").count() < count && Instant::now() < deadline {
            Timer::after(Duration::from_millis(5)).await;
        }
        Timer::after(Duration::from_millis(50)).await;
        let out = test_hooks::serial_port_1_capture_stop();
        self.processor.wait_for_motion_idle().await;
        let status = out.find("|MPos:");
        let first = out.find("ok\n");
        // The probing of the simulator takes no time
        let attended = !lines.starts_with("G4") || matches!((status, first), (Some(s), Some(o)) if s < o);
        match out.matches("ok\n").count() == count && status.is_some() && attended {
            true => Ok(()),
            false => Err(format!("{:?} answered {:?}", lines, out)),
        }
    }

    /// A line that waits: `line`, then once `ready` the bytes `then`, and its `ok` only after them
    async fn waits(&self, line: &str, ready: &str, then: &[u8]) -> Result<(), String> {
        test_hooks::serial_port_1_capture_start();
        test_hooks::serial_port_1_input(format!("{}\n", line).as_bytes()).await;
        let deadline = Instant::now() + WAIT;
        while !test_hooks::serial_port_1_captured().contains(ready) && Instant::now() < deadline {
            Timer::after(Duration::from_millis(5)).await;
        }
        Timer::after(Duration::from_millis(100)).await;
        let out = test_hooks::serial_port_1_captured();
        if !out.contains(ready) || out.lines().any(|l| l == "ok") {
            return Err(format!("{:?} does not wait: {:?}", line, out));
        }
        test_hooks::serial_port_1_input(then).await;
        while !test_hooks::serial_port_1_captured().lines().any(|l| l == "ok") {
            if Instant::now() > deadline {
                return Err(format!("{:?} never ends", line));
            }
            Timer::after(Duration::from_millis(5)).await;
        }
        test_hooks::serial_port_1_capture_stop();
        Ok(())
    }
}

/// Runs the scenario, and leaves the machine in the RepRap dialect
pub async fn run(processor: &GCodeProcessor) -> Result<(), String> {
    rs274::set_enabled(true);
    let result = scenario(&Host { processor }).await;
    rs274::set_enabled(false);
    rs274::ask(hwa::CommChannel::SerialPort1, None);
    processor.motion_planner.motion_status().set_absolute_positioning(true);
    result
}

async fn scenario(h: &Host<'_>) -> Result<(), String> {
    #[cfg(feature = "with-ps-on")]
    h.ok("M80", &[]).await?;
    h.ok("M803", &["RS274NGC"]).await?;
    h.ok("$H", &[]).await?;
    // One part alone: they run side by side, each one in its machine
    if let Ok(part) = std::env::var("INTEGRATION_CNC_PART") {
        h.ok("G21 G90 G0 X20 Y20 Z20", &[]).await?;
        h.at("before the part", [20.0, 20.0, 20.0]).await?;
        match part.as_str() {
            #[cfg(feature = "with-homing")]
            "probing" => return probing(h).await,
            #[cfg(feature = "with-homing")]
            "hard_limits" => return hard_limits(h).await,
            "overrides" => return overrides(h).await,
            "door" => return door(h).await,
            #[cfg(feature = "with-laser-or-spindle")]
            "tapping" => return tapping(h).await,
            "inputs" => return inputs(h).await,
            "protocol" => return protocol(h).await,
            "stored" => return stored(h).await,
            "outputs" => return outputs(h).await,
            #[cfg(all(feature = "with-spindle-vfd", feature = "with-homing"))]
            "vfd" => return vfd(h).await,
            #[cfg(all(feature = "with-homing", feature = "with-sd-card", feature = "with-print-job", feature = "with-gcode-params"))]
            "from_line" => return from_line(h).await,
            #[cfg(all(feature = "with-homing", feature = "with-laser-or-spindle"))]
            "boring" => return boring(h).await,
            #[cfg(feature = "with-homing")]
            "setter" => return setter(h).await,
            #[cfg(feature = "with-gcode-params")]
            "macros" => return macros(h).await,
            "program" => {}
            other => return Err(format!("INTEGRATION_CNC_PART: {:?}", other)),
        }
    }
    h.ok("$G", &["[GC:G0 G54 G17 G21 G90 G94 M5 M9 T0 "]).await?;

    // The lines that lost their moves (roadmap, C0.1)
    h.ok("G21 G90 G17 G94", &[]).await?;
    h.ok("G90 G0 X30 Y30 Z20", &[]).await?;
    h.at("G90 G0", [30.0, 30.0, 20.0]).await?;
    h.ok("G91 G1 X5 F1200", &[]).await?;
    h.at("G91 G1", [35.0, 30.0, 20.0]).await?;
    h.ok("G0 G90 X30", &[]).await?;
    h.at("G0 G90", [30.0, 30.0, 20.0]).await?;
    // Modal: only the words
    h.ok("Y32", &[]).await?;
    h.at("Y32", [30.0, 32.0, 20.0]).await?;

    // The work offsets: the reports and the moves
    h.ok("G10 L20 P1 X0 Y0 Z0", &[]).await?;
    h.ok("$#", &["[G54:30.000,32.000,20.000]", "[G59.3:0.000,0.000,0.000]", "[TLO:0.000]"]).await?;
    let out = serial_until("?\n", ">\n", WAIT).await;
    if !out.contains("MPos:30.000,32.000,20.000") || !out.contains("|WCO:30.000,32.000,20.000") {
        return Err(format!("? answered {:?}", out));
    }
    h.ok("G0 X5 Y-5", &[]).await?;
    h.at("G54 X5 Y-5", [35.0, 27.0, 20.0]).await?;
    h.ok("G20 G0 X1", &[]).await?;
    h.at("G20", [55.4, 27.0, 20.0]).await?;
    h.ok("G21", &[]).await?;
    h.ok("G53 G0 X40", &[]).await?;
    h.at("G53", [40.0, 27.0, 20.0]).await?;
    // A jog: in the work coordinates, or in the machine's
    h.ok("$J=G90 X0 F1200", &[]).await?;
    h.at("$J=G90", [30.0, 27.0, 20.0]).await?;
    h.ok("$J=G53 X32 F1200", &[]).await?;
    h.at("$J=G53", [32.0, 27.0, 20.0]).await?;

    // Another origin, turned: the reports follow the position of the program
    h.ok("G54.1 P2", &[]).await?;
    h.ok("G10 L2 P0 X40 Y30 R90", &[]).await?;
    h.ok("G0 X5 Y0", &[]).await?;
    h.at("G54.1 turned", [40.0, 35.0, 20.0]).await?;
    status(&["|MPos:40.000,35.000,", "|WCO:35.000,35.000,0.000"]).await?;
    h.ok("$#", &["[G54.1 P2:40.000,30.000,0.000]", "[MSG:G54.1 P2 turned 90.000 degrees]"]).await?;
    h.ok("$G", &[" G54.1 P2 "]).await?;
    h.ok("$J=G91 X2 F1200", &[]).await?;
    h.at("a jog turned", [40.0, 37.0, 20.0]).await?;
    h.ok("$J=G90 X0 F1200", &[]).await?;
    h.at("an absolute jog turned", [40.0, 30.0, 20.0]).await?;
    #[cfg(feature = "with-arcs")]
    {
        h.ok("G2 X10 I5 F1200", &[]).await?;
        h.at("an arc turned", [40.0, 40.0, 20.0]).await?;
    }
    h.ok("G10 L2 P0 X0 Y0 R0", &[]).await?;
    h.ok("G52 X30 Y2", &[]).await?;
    h.ok("G0 X0 Y5", &[]).await?;
    h.at("G52", [30.0, 7.0, 20.0]).await?;
    h.ok("G52 X0 Y0", &[]).await?;
    h.ok("G54 G53 G0 X32 Y27", &[]).await?;
    h.at("back to G54", [32.0, 27.0, 20.0]).await?;

    // Refused as a whole: neither its modes nor its moves
    h.refused("G91 G0 X1 X2", 25).await?;
    h.refused("G0 G1 X1", 21).await?;
    h.refused("G84 X1", 20).await?;
    h.refused("G0 X9999", 15).await?;
    // A command of the firmware in every build: `M104` is a code of the user (`error:36`) without a hot-end
    h.refused("G1 X1 M114", 20).await?;
    h.ok("$G", &[" G90 "]).await?;
    h.at("refused", [32.0, 27.0, 20.0]).await?;

    // Arcs and cycles
    #[cfg(feature = "with-arcs")]
    {
        h.ok("G0 X0 Y0", &[]).await?;
        h.ok("G2 X10 I5 F1200", &[]).await?;
        h.at("G2", [40.0, 32.0, 20.0]).await?;
    }
    h.ok("G98 G83 X2 Y2 Z-6 R-1 Q3 F1200", &[]).await?;
    h.at("G83", [32.0, 34.0, 20.0]).await?;
    h.ok("G80", &[]).await?;

    // The spindle and its settings
    #[cfg(feature = "with-laser-or-spindle")]
    {
        h.ok("$30=24000", &[]).await?;
        h.ok("$32=0", &[]).await?;
        h.ok("$$", &["$30=24000.000\n", "$32=0\n"]).await?;
        h.ok("S12000 M3", &[]).await?;
        h.ok("$G", &[" M3 ", " S12000]"]).await?;
        h.ok("G4 P0.05", &[]).await?;
        let cutter = hwa::controllers::motion_control::STEP_DRIVER.applied_tools().cutter;
        if cutter != Some(hwa::controllers::CutterState::Clockwise(500)) {
            return Err(format!("S12000 of 24000: {:?}", cutter));
        }
        h.refused("$32=1", 8).await?;
        h.ok("M5", &[]).await?;
        spindle(h).await?;
        h.ok("$32=1", &[]).await?;
        h.ok("$30=1000", &[]).await?;
    }

    // The program waits for the cycle start
    h.waits("M0", "[MSG:Program paused", b"~").await?;
    h.waits("T2 M6", "[MSG:Put tool 2", b"~").await?;
    // Every line has its answer: the hosts count them
    for line in ["", "(a comment)", "; another", "%", "/G53 G0 X0"] {
        h.ok(line, &["ok"]).await?;
    }
    h.refused("G0 X0 (never closed", 1).await?;
    h.at("the lines with nothing", [32.0, 34.0, 20.0]).await?;
    // With a probe, Z0 is the bed: the moves below it are let through
    #[cfg(not(feature = "with-probe"))]
    h.refused("G53 G0 Z-5", 15).await?;
    // A host that sends ahead, without waiting for each answer: the cycle start and the status come behind
    // the lines not run yet, and do not wait for them
    test_hooks::serial_port_1_capture_start();
    test_hooks::serial_port_1_input(b"T4 M6\nG53 G0 X31\n(not! a hold~)\nG53 G0 Y33\n").await;
    Timer::after(Duration::from_millis(300)).await;
    test_hooks::serial_port_1_input(b"?").await;
    Timer::after(Duration::from_millis(300)).await;
    let out = test_hooks::serial_port_1_captured();
    if !out.contains("[MSG:Put tool 4") || !out.contains("|MPos:32.000,34.000,") || out.lines().any(|l| l == "ok") {
        return Err(format!("A tool change with lines behind: {:?}", out));
    }
    test_hooks::serial_port_1_input(b"~").await;
    let deadline = Instant::now() + WAIT;
    while test_hooks::serial_port_1_captured().lines().filter(|l| *l == "ok").count() < 4 {
        if Instant::now() > deadline {
            return Err(format!("The lines sent ahead: {:?}", test_hooks::serial_port_1_captured()));
        }
        Timer::after(Duration::from_millis(5)).await;
    }
    test_hooks::serial_port_1_capture_stop();
    h.at("the lines sent ahead", [31.0, 33.0, 20.0]).await?;
    // A soft reset drops them
    test_hooks::serial_port_1_input(b"T5 M6\nG53 G0 X40\nG53 G0 Y40\n").await;
    Timer::after(Duration::from_millis(300)).await;
    byte(0x18).await;
    Timer::after(Duration::from_millis(500)).await;
    h.ok("G4 P0.01", &[]).await?;
    h.at("the lines dropped by Ctrl-X", [31.0, 33.0, 20.0]).await?;
    h.ok("G53 G0 X32 Y34", &[]).await?;
    h.at("back", [32.0, 34.0, 20.0]).await?;
    // The switches of the optional stop and the block delete
    h.waits("M1", "[MSG:Program paused", b"~").await?;
    h.ok("$O", &["[MSG:Optional stop off]"]).await?;
    h.ok("M1", &["ok"]).await?;
    let out = serial_until("\u{88}", "]\n", WAIT).await;
    if !out.contains("[MSG:Optional stop on]") {
        return Err(format!("0x88 answered {:?}", out));
    }
    h.waits("M1", "[MSG:Program paused", b"~").await?;
    h.ok("$B", &["[MSG:Block delete off]"]).await?;
    h.ok("/G53 G0 X33", &[]).await?;
    h.at("/ with the switch off", [33.0, 34.0, 20.0]).await?;
    h.ok("$B", &["[MSG:Block delete on]"]).await?;
    // A stop drops the rest of the block
    h.ok("G53 G0 X30 Y27 Z20", &[]).await?;
    h.at("before the stop", [30.0, 27.0, 20.0]).await?;
    test_hooks::serial_port_1_capture_start();
    test_hooks::serial_port_1_input(b"T3 M6 G0 X20\n").await;
    let deadline = Instant::now() + WAIT;
    while !test_hooks::serial_port_1_captured().contains("[MSG:Put tool 3") && Instant::now() < deadline {
        Timer::after(Duration::from_millis(5)).await;
    }
    test_hooks::serial_port_1_input(b"M410\n").await;
    while test_hooks::serial_port_1_captured().lines().filter(|l| *l == "ok").count() < 2 {
        if Instant::now() > deadline {
            return Err(String::from("M410 in M6: not answered"));
        }
        Timer::after(Duration::from_millis(5)).await;
    }
    test_hooks::serial_port_1_capture_stop();
    h.at("M410 in M6", [30.0, 27.0, 20.0]).await?;

    // The offsets survive a restart
    #[cfg(feature = "with-eeprom")]
    {
        h.ok("G10 L2 P2 X1.5 Y2.5 Z3.5", &[]).await?;
        *rs274::state().await = rs274::Interpreter::new();
        crate::processing::settings_store::retrieve_offsets(h.processor)
            .await
            .map_err(|e| format!("retrieving the offsets: {}", e.description()))?;
        h.ok("$#", &["[G55:1.500,2.500,3.500]", "[G54:30.000,32.000,20.000]"]).await?;
    }
    // A program on the SD card: it runs to its `M30` (not beyond), and ends at a line it does not know
    #[cfg(all(feature = "with-sd-card", feature = "with-print-job"))]
    {
        h.job(&["%", "O1000", "(a part)", "N10 G21 G90 G54", "G53 G0 X20 Y20", "G91 G1 X3 F1200", "M30", "G90 G53 G0 X0", "%"], "Print job terminated")
            .await?;
        h.at("the job", [23.0, 20.0, 20.0]).await?;
        h.job(&["G53 G0 X25", "G84 X1 Y1 Z-1 R1", "G53 G0 X0"], "Job aborted").await?;
        h.at("the job with G84", [25.0, 20.0, 20.0]).await?;
        h.job(&["G53 G0 X26", "G0 X1 X2", "G53 G0 X0"], "Job aborted").await?;
        h.at("the job with a block refused", [26.0, 20.0, 20.0]).await?;
    }
    h.ok("G91 M30", &["[MSG:Pgm End]"]).await?;
    h.ok("$G", &[" G90 ", " M5 M9 "]).await?;
    h.ok("G10 L2 P1 X0 Y0 Z0", &[]).await?;
    if std::env::var_os("INTEGRATION_CNC_PART").is_none() {
        #[cfg(feature = "with-homing")]
        {
            probing(h).await?;
            hard_limits(h).await?;
            setter(h).await?;
        }
        stored(h).await?;
        outputs(h).await?;
        #[cfg(all(feature = "with-spindle-vfd", feature = "with-homing"))]
        vfd(h).await?;
        #[cfg(all(feature = "with-homing", feature = "with-sd-card", feature = "with-print-job", feature = "with-gcode-params"))]
        from_line(h).await?;
        #[cfg(all(feature = "with-homing", feature = "with-laser-or-spindle"))]
        boring(h).await?;
        overrides(h).await?;
        door(h).await?;
        #[cfg(feature = "with-laser-or-spindle")]
        tapping(h).await?;
        inputs(h).await?;
        protocol(h).await?;
        #[cfg(feature = "with-gcode-params")]
        macros(h).await?;
    }
    h.ok("M803 S0", &["RepRap"]).await?;
    // The other dialect, for this host: one command per line. The jobs keep theirs
    h.refused("G90 G0 X10", 20).await?;
    if !rs274::enabled(hwa::CommChannel::Internal) {
        return Err(String::from("M803 of a host changed the dialect of the jobs"));
    }

    // A jog cancelled: it slows down, the ones queued are discarded and the position is known
    h.ok("G90", &[]).await?;
    h.ok("G0 X20 F6000", &[]).await?;
    h.at("before the jogs", [20.0, 20.0, 20.0]).await?;
    h.ok("$J=G91 X60 F1200", &[]).await?;
    h.ok("$J=G91 Y60 F1200", &[]).await?;
    Timer::after(Duration::from_millis(500)).await;
    test_hooks::serial_port_1_input(b"\x85").await;
    Timer::after(Duration::from_millis(1500)).await;
    h.processor.wait_for_motion_idle().await;
    let p = h.processor.motion_planner.motion_status().get_current_position();
    let [x, y] = [p.world_pos.x, p.world_pos.y].map(|v| v.map_or(f64::NAN, |v| v.to_f64()));
    if !p.is_set || !(20.5..60.0).contains(&x) || (y - 20.0).abs() > 0.02 {
        return Err(format!("0x85 in a jog: at {:?} {:?} (known: {})", x, y, p.is_set));
    }
    // A soft reset: the move stops, and the host is back in the dialect of the machine
    h.ok("G0 X20 F600", &[]).await?;
    test_hooks::serial_port_1_capture_start();
    test_hooks::serial_port_1_input(b"\x18").await;
    Timer::after(Duration::from_millis(500)).await;
    let out = test_hooks::serial_port_1_capture_stop();
    if cfg!(grbl_replies) && !out.contains("Grbl 1.1h ['$' for help]") {
        return Err(format!("Ctrl-X answered {:?}", out));
    }
    h.processor.wait_for_motion_idle().await;
    let p = h.processor.motion_planner.motion_status().get_current_position();
    if !p.is_set || !p.world_pos.x.is_some_and(|x| x.to_f64() > 20.5) {
        return Err(format!("Ctrl-X did not stop the move: at {:?}", p.world_pos.x.map(|v| v.to_f64())));
    }
    h.ok("G90 G0 X30 Y20", &[]).await?;
    h.at("after Ctrl-X", [30.0, 20.0, 20.0]).await
}

async fn status(must: &[&str]) -> Result<String, String> {
    let out = serial_until("?\n", ">\n", WAIT).await;
    match must.iter().all(|m| out.contains(m)) {
        true => Ok(out),
        false => Err(format!("? answered {:?}, expected {:?}", out, must)),
    }
}

/// The report, until it contains `must`
async fn status_until(must: &str) -> Result<String, String> {
    let deadline = Instant::now() + Duration::from_secs(20);
    loop {
        let out = status(&[]).await?;
        if out.contains(must) {
            return Ok(out);
        }
        if Instant::now() > deadline {
            return Err(format!("? never gave {:?}: {:?}", must, out));
        }
        Timer::after(Duration::from_millis(20)).await;
    }
}

async fn byte(b: u8) {
    test_hooks::serial_port_1_input(&[b]).await;
    Timer::after(Duration::from_millis(30)).await;
}

/// The outputs of the spindle: its enable, its direction and its power, and the waits for its speed
#[cfg(feature = "with-laser-or-spindle")]
async fn spindle(h: &Host<'_>) -> Result<(), String> {
    use hwa::controllers::CutterState;
    use printhor_hwi_native::simulation;
    let cutter = || hwa::controllers::motion_control::STEP_DRIVER.applied_tools().cutter;
    h.processor.wait_for_motion_idle().await;
    // The ramp from a standstill to the highest speed takes 400 ms here
    let cases = [
        ("S6072 M3", CutterState::Clockwise(253), (true, false), 101),
        // Nothing to wait for
        ("S6072 M3", CutterState::Clockwise(253), (true, false), 0),
        ("S24000", CutterState::Clockwise(1000), (true, false), 299),
        // It stops before it turns the other way round
        ("S12000 M4", CutterState::CounterClockwise(500), (true, true), 600),
        ("M5", CutterState::Off, (false, true), 200),
        ("M3 S0", CutterState::Clockwise(0), (false, true), 0),
        ("M5", CutterState::Off, (false, true), 0),
    ];
    for (line, state, outputs, ms) in cases {
        let begun = Instant::now();
        h.ok(line, &[]).await?;
        h.processor.wait_for_motion_idle().await;
        let took = begun.elapsed().as_millis();
        if cutter() != Some(state) || simulation::spindle() != outputs {
            return Err(format!("{}: {:?}, outputs {:?}", line, cutter(), simulation::spindle()));
        }
        if took + 5 < ms || took > ms + 250 {
            return Err(format!("{}: {} ms, {} expected", line, took, ms));
        }
    }
    // A stop between the end of a direction and the start of the other: it stays off
    h.ok("S24000 M3", &[]).await?;
    h.processor.wait_for_motion_idle().await;
    test_hooks::serial_port_1_input(b"M4\n").await;
    Timer::after(Duration::from_millis(100)).await;
    byte(0x18).await;
    Timer::after(Duration::from_millis(900)).await;
    if cutter().is_some_and(|c| c.is_on()) || simulation::spindle().0 {
        return Err(format!("After a stop: {:?}, outputs {:?}", cutter(), simulation::spindle()));
    }
    h.ok("G21 G90 M5", &[]).await?;
    h.processor.wait_for_motion_idle().await;
    Ok(())
}

/// The overrides on the motion already queued, its end the same
async fn overrides(h: &Host<'_>) -> Result<(), String> {
    h.ok("G90 G0 X20 Y20 Z20", &[]).await?;
    h.processor.wait_for_motion_idle().await;
    // The time of a move of 40 mm at 20 mm/s, the bytes sent once it runs
    let mut times = [0u64; 5];
    let cases: [(&str, &[u8]); 5] =
        [("G1", b""), ("G1", &[0x92; 5]), ("G1", &[0x91; 10]), ("G0", b""), ("G0", &[0x97])];
    for (k, (code, bytes)) in cases.into_iter().enumerate() {
        let to = if k % 2 == 0 { 60 } else { 20 };
        let begun = Instant::now();
        h.ok(&format!("{} X{} F1200", code, to), &[]).await?;
        for b in bytes {
            test_hooks::serial_port_1_input(&[*b]).await;
        }
        h.at("a move with overrides", [to as f64, 20.0, 20.0]).await?;
        times[k] = begun.elapsed().as_millis();
        if k == 1 {
            status(&["|Ov:50,100,100"]).await?;
            // The next one, planned with it
            byte(0x90).await;
        }
        if k == 2 {
            status(&["|Ov:200,100,100"]).await?;
            byte(0x90).await;
        }
    }
    hwa::info!("Moves with overrides (ms): {:?}", times);
    let [free, half, double, rapid, slow_rapid] = times;
    if half < free * 17 / 10 || double > free * 7 / 10 || slow_rapid < rapid * 2 {
        return Err(format!("The overrides changed the times to {:?}", times));
    }
    status(&["|Ov:100,25,100"]).await?;
    byte(0x95).await;
    // Ten moves queued at 100 %, then twice as fast: also where they are short of cruise
    let mut run = [0u64; 2];
    for (k, time) in run.iter_mut().enumerate() {
        h.ok("G0 X60", &[]).await?;
        h.processor.wait_for_motion_idle().await;
        let begun = Instant::now();
        for n in 1..=10 {
            h.ok(&format!("G1 X{} F1200", 60 - 4 * n), &[]).await?;
        }
        if k == 1 {
            test_hooks::serial_port_1_input(&[0x91; 10]).await;
        }
        h.at("queued moves", [20.0, 20.0, 20.0]).await?;
        *time = begun.elapsed().as_millis();
    }
    byte(0x90).await;
    hwa::info!("Queued moves, at 100 % and at 200 % (ms): {:?}", run);
    if run[1] > run[0] * 65 / 100 {
        return Err(format!("Ten queued moves took {} ms at 200 %, {} ms at 100 %", run[1], run[0]));
    }
    // A jog keeps its speed
    for _ in 0..5 {
        byte(0x92).await;
    }
    let begun = Instant::now();
    h.ok("$J=G90 X20 F1200", &[]).await?;
    h.at("a jog with an override", [20.0, 20.0, 20.0]).await?;
    let jog = begun.elapsed().as_millis();
    if jog > free * 13 / 10 {
        return Err(format!("A jog took {} ms with the feed at 50 %, {} ms without", jog, free));
    }
    // The end of the program takes them back
    h.ok("M30", &[]).await?;
    status(&["|Ov:100,100,100"]).await?;
    Ok(())
}

/// `G84`: the spindle comes back at the bottom, and neither the overrides nor the feed hold nor the door
/// touch the tap in the hole. A stop does
#[cfg(feature = "with-laser-or-spindle")]
async fn tapping(h: &Host<'_>) -> Result<(), String> {
    use crate::motion::overrides;
    use hwa::controllers::CutterState::{self, Clockwise, CounterClockwise};
    let cutter = || hwa::controllers::motion_control::STEP_DRIVER.applied_tools().cutter;
    let z = || h.processor.motion_planner.motion_status().get_live_position().world_pos.z.map_or(0.0, |v| v.to_f64());
    h.ok("G90 G53 G0 X20 Y20 Z20", &[]).await?;
    h.at("before the tapping", [20.0, 20.0, 20.0]).await?;
    // A laser does not tap
    h.refused("G84 X25 Z10 R15 F600", 20).await?;
    h.ok("$32=0", &[]).await?;
    h.refused("G84 X25 Z10 R15 F600", 94).await?;
    h.ok("S500 M3", &[]).await?;
    // What the spindle and Z do along the hole, with a byte sent on the way down
    let mut whole = 0;
    for (k, byte) in [None, Some(0x92u8), Some(b'!'), Some(0x84), Some(0x18)].into_iter().enumerate() {
        test_hooks::serial_port_1_capture_start();
        test_hooks::serial_port_1_input(format!("G98 G84 X{} Z10 R15 F600\n", 25 + k).as_bytes()).await;
        let deadline = Instant::now() + WAIT;
        while !(overrides::tapping() && z() < 14.0) {
            if Instant::now() > deadline {
                return Err(format!("The tapping does not begin: {:?}", test_hooks::serial_port_1_captured()));
            }
            Timer::after(Duration::from_millis(1)).await;
        }
        let begun = Instant::now();
        if let Some(byte) = byte {
            test_hooks::serial_port_1_input(&[byte]).await;
        }
        if byte == Some(0x18) {
            status_until("<Idle").await?;
            let (at, cutter) = (z(), cutter());
            if overrides::tapping() || at > 14.0 || cutter != Some(CutterState::Off) {
                return Err(format!("Ctrl-X in a tapping: at Z{} with {:?}", at, cutter));
            }
            break;
        }
        let mut seen = std::vec::Vec::<CutterState>::new();
        let (mut bottom, mut back_from) = (20.0, None);
        while overrides::tapping() {
            if let Some(now) = cutter()
                && seen.last() != Some(&now)
            {
                if now.is_on() && now != Clockwise(500) {
                    back_from = Some(z());
                }
                seen.push(now);
            }
            bottom = z().min(bottom);
            if Instant::now() > deadline {
                return Err(format!("The tapping does not end, with {:?}: {:?}", byte, seen));
            }
            Timer::after(Duration::from_millis(1)).await;
        }
        let ms = begun.elapsed().as_millis();
        if seen != [Clockwise(500), CutterState::Off, CounterClockwise(500), CutterState::Off, Clockwise(500)] {
            return Err(format!("A tapping with {:?}: the spindle {:?}", byte, seen));
        }
        if (bottom - 10.0).abs() > 0.02 || back_from.is_none_or(|v| (v - 10.0).abs() > 0.02) {
            return Err(format!("A tapping with {:?}: down to {}, back from {:?}", byte, bottom, back_from));
        }
        if k == 0 {
            whole = ms;
        } else if ms.abs_diff(whole) > whole / 5 {
            return Err(format!("A tapping with {:?} took {} ms, {} without", byte, ms, whole));
        }
        match byte {
            Some(b'!') => {
                status_until("<Hold:0").await?;
                test_hooks::serial_port_1_input(b"~").await;
            }
            Some(0x84) => {
                status_until("<Door:0").await?;
                test_hooks::serial_port_1_input(b"~").await;
                status_until("<Idle").await?;
            }
            Some(_) => {
                status(&["|Ov:90,"]).await?;
                test_hooks::serial_port_1_input(&[0x90]).await;
            }
            None => {}
        }
        h.at("after a tapping", [25.0 + k as f64, 20.0, 20.0]).await?;
    }
    hwa::info!("A hole tapped (ms): {}", whole);
    test_hooks::serial_port_1_capture_stop();
    h.ok("$32=1", &[]).await?;
    h.ok("G90 G53 G0 X20 Y20 Z20", &[]).await?;
    h.at("after the tappings", [20.0, 20.0, 20.0]).await
}

/// The safety door: the byte, the input, the parking, and a stop while parked
async fn door(h: &Host<'_>) -> Result<(), String> {
    use hwa::controllers::CutterState;
    use printhor_hwi_native::simulation;
    let cutter = || hwa::controllers::motion_control::STEP_DRIVER.applied_tools().cutter;
    h.ok("$32=0", &[]).await?;
    h.ok("G90 G0 X20 Y20 Z20", &[]).await?;
    h.ok("S500 M3", &[]).await?;
    h.at("before the door", [20.0, 20.0, 20.0]).await?;
    status(&["|A:S"]).await?;
    let result = async {
        // Opened along a move: held, off and parked 5 mm higher
        let z = simulation::head_position()[2];
        h.ok("G1 X60 F1200", &[]).await?;
        Timer::after(Duration::from_millis(400)).await;
        simulation::configure_control_input(1, true);
        let out = status_until("<Door:1").await?;
        if !out.contains("|Pn:") || !out.contains('D') || out.contains("|A:") || cutter() != Some(CutterState::Off) {
            return Err(format!("The open door: {:?}, the spindle {:?}", out, cutter()));
        }
        let raised = simulation::head_position()[2] - z;
        if raised != z * 5 / 20 {
            return Err(format!("Parked {} steps higher, from {}", raised, z));
        }
        let held = simulation::head_position();
        // Not with the door open
        byte(b'~').await;
        Timer::after(Duration::from_millis(200)).await;
        status(&["<Door:1"]).await?;
        simulation::configure_control_input(1, false);
        status_until("<Door:0").await?;
        if simulation::head_position() != held {
            return Err(String::from("It moved with the door open"));
        }
        byte(b'~').await;
        status_until("<Door:3").await?;
        status_until("<Run").await?;
        if cutter() != Some(CutterState::Clockwise(500)) || simulation::head_position()[2] != z {
            return Err(format!("Back with the spindle {:?} at {:?}", cutter(), simulation::head_position()));
        }
        h.at("after the door", [60.0, 20.0, 20.0]).await?;
        // The byte, idle: the next move and the coolant wait for the cycle start
        byte(0x84).await;
        status_until("<Door:0").await?;
        test_hooks::serial_port_1_input(b"M8\n").await;
        Timer::after(Duration::from_millis(200)).await;
        if hwa::controllers::motion_control::STEP_DRIVER.applied_tools().coolant_flood.is_some_and(|s| s.is_on()) {
            return Err(String::from("M8 ran with the door open"));
        }
        byte(b'~').await;
        status_until("|A:SF").await?;
        h.ok("M9", &[]).await?;
        h.ok("G0 X20", &[]).await?;
        h.at("after 0x84", [20.0, 20.0, 20.0]).await?;
        // A stop while parked: Z is not known any more
        byte(0x84).await;
        status_until("<Door:0").await?;
        byte(0x18).await;
        status_until("<Idle").await?;
        if h.processor.motion_planner.motion_status().get_current_position().is_set {
            return Err(String::from("The position is known after a stop while parked"));
        }
        Ok(())
    }
    .await;
    simulation::configure_control_input(1, false);
    result?;
    h.ok("$32=1", &[]).await?;
    h.ok("$H", &[]).await?;
    h.ok("G90 G0 X20 Y20 Z20", &[]).await?;
    h.at("homed after the door", [20.0, 20.0, 20.0]).await
}

/// The control inputs: hold (5), cycle start (3), reset (2) and emergency stop (4)
async fn inputs(h: &Host<'_>) -> Result<(), String> {
    use printhor_hwi_native::simulation::configure_control_input as input;
    let press = async |n: u8| {
        input(n, true);
        Timer::after(Duration::from_millis(60)).await;
        let report = status(&[]).await;
        input(n, false);
        Timer::after(Duration::from_millis(60)).await;
        report
    };
    let result = async {
        h.ok("G1 X60 F1200", &[]).await?;
        Timer::after(Duration::from_millis(400)).await;
        let out = press(5).await?;
        if !out.contains("<Hold") || !out.contains("H") || !out.contains("|Pn:") {
            return Err(format!("The hold input: {:?}", out));
        }
        status_until("<Hold:0").await?;
        press(3).await?;
        status(&["<Run"]).await?;
        h.at("after the hold input", [60.0, 20.0, 20.0]).await?;

        // The reset: the move stops, the position is known
        h.ok("G1 X20 F600", &[]).await?;
        test_hooks::serial_port_1_capture_start();
        input(2, true);
        Timer::after(Duration::from_millis(500)).await;
        input(2, false);
        let out = test_hooks::serial_port_1_capture_stop();
        if cfg!(grbl_replies) && !out.contains("Grbl 1.1h") {
            return Err(format!("The reset input: {:?}", out));
        }
        h.processor.wait_for_motion_idle().await;
        let p = h.processor.motion_planner.motion_status().get_current_position();
        if !p.is_set || !p.world_pos.x.is_some_and(|x| x.to_f64() > 40.0) {
            return Err(format!("The reset input: at {:?} (known: {})", p.world_pos.x.map(|v| v.to_f64()), p.is_set));
        }

        // The emergency stop: halted while pressed
        h.ok("G90 G1 X20 F600", &[]).await?;
        expect_err("the emergency stop input");
        test_hooks::serial_port_1_capture_start();
        input(4, true);
        Timer::after(Duration::from_millis(500)).await;
        let out = test_hooks::serial_port_1_capture_stop();
        if !out.contains("Error:Emergency stop pressed") || (cfg!(grbl_replies) && !out.contains("ALARM:10\n")) {
            return Err(format!("The emergency stop input: {:?}", out));
        }
        h.refused("$X", 9).await?;
        let out = status(&["<Alarm", "|Pn:"]).await?;
        if !out.split("|Pn:").nth(1).is_some_and(|pins| pins.contains('E')) {
            return Err(format!("No E in {:?}", out));
        }
        input(4, false);
        Timer::after(Duration::from_millis(60)).await;
        h.ok("$X", &[]).await.map(|_| ())
    }
    .await;
    (1..=5).for_each(|n| input(n, false));
    result?;
    h.ok("$H", &[]).await?;
    h.ok("G90 G0 X20 Y20 Z20", &[]).await?;
    h.at("homed after the emergency stop", [20.0, 20.0, 20.0]).await
}

/// The reports (`$10`, `$13`), the check mode, the startup lines, the sleep and `$RST=`
async fn protocol(h: &Host<'_>) -> Result<(), String> {
    h.ok("$I", &["[OPT:", ",128]\n"]).await?;
    h.ok("$I=3018 pro", &[]).await?;
    h.ok("$I", &[":3018PRO]\n"]).await?;
    h.refused("$I=a name too long for it of more than its forty letters", 14).await?;
    // What the build says, and nothing else
    h.ok("$$", &["$1=", "$6=", "$26=0\n$27=0\n"]).await?;
    h.refused("$26=250", 3).await?;
    #[cfg(feature = "with-homing")]
    {
        let out = serial_until("$$\n", "ok\n", WAIT).await;
        let of = |key: &str| out.lines().find_map(|l| l.strip_prefix(key)).and_then(|v| v.parse::<f64>().ok());
        match (of("$24="), of("$25=")) {
            (Some(slow), Some(fast)) if slow > 0.0 && (fast / slow - 4.0).abs() < 0.05 => {}
            other => return Err(format!("The speeds of the homing: {:?}", other)),
        }
    }
    // The line of the program that runs: its numbers go as they please
    h.ok("N10 G91 G1 X5 F600", &[]).await?;
    h.ok("N20 X5", &[]).await?;
    h.ok("N15 X-10", &[]).await?;
    // Where the head is, along the move
    let along = |out: &str| {
        out.split("MPos:").nth(1).and_then(|p| p.split(',').next()).and_then(|x| x.parse::<f64>().ok()).unwrap_or(f64::NAN)
    };
    let first = along(&status(&["|Ln:10|"]).await?);
    Timer::after(Duration::from_millis(80)).await;
    let then = along(&status(&["|Ln:10|"]).await?);
    if !(first >= 20.0 && then > first && then < 25.0) {
        return Err(format!("MPos along a move: X{} then X{}", first, then));
    }
    for n in ["|Ln:10|", "|Ln:20|", "|Ln:15|"] {
        status_until(n).await?;
    }
    h.ok("G90", &[]).await?;
    h.at("the numbered lines", [20.0, 20.0, 20.0]).await?;
    if status(&["<Idle"]).await?.contains("|Ln:") {
        return Err(String::from("Ln: at rest"));
    }
    // The reports
    h.ok("G10 L2 P1 X5 Y0 Z0", &[]).await?;
    h.ok("$10=2", &[]).await?;
    status(&["|WPos:15.000,20.000,20.000|Bf:", "|WCO:5.000,"]).await?;
    h.ok("$13=1", &[]).await?;
    status(&["|WPos:0.591,0.787,0.787|", "|WCO:0.197,"]).await?;
    h.ok("$$", &["$10=2\n", "$13=1\n"]).await?;
    h.refused("$10=9", 3).await?;
    h.ok("$13=0", &[]).await?;
    h.ok("$10=1", &[]).await?;
    status(&["|MPos:20.000,20.000,20.000|FS:"]).await?;

    // The check mode: the blocks are judged, nothing moves, is turned on or is stored
    h.ok("$C", &["[MSG:Enabled]"]).await?;
    status(&["<Check"]).await?;
    h.ok("G21 G90 G0 X10 M3 S500 M8", &[]).await?;
    h.ok("G10 L2 P1 X9", &[]).await?;
    h.ok("G92 X0", &[]).await?;
    h.ok("G91 G1 X5 F100", &[]).await?;
    h.ok("G4 P60", &[]).await?;
    h.refused("G0 X9000", 15).await?;
    h.refused("G1 X1 G0", 21).await?;
    h.refused("$J=X1 F100", 8).await?;
    h.refused("$H", 8).await?;
    #[cfg(all(feature = "with-sd-card", feature = "with-print-job"))]
    h.job(&["G90 G1 X30 F100", "M30"], "Print job terminated").await?;
    h.at("the check mode", [20.0, 20.0, 20.0]).await?;
    let tools = hwa::controllers::motion_control::STEP_DRIVER.applied_tools();
    if tools.cutter.is_some_and(|c| c.is_on()) || tools.coolant_flood.is_some_and(|s| s.is_on()) {
        return Err(String::from("The check mode turned something on"));
    }
    h.ok("$C", &["[MSG:Disabled]"]).await?;
    status(&["<Idle", "|WCO:5.000,"]).await?;
    h.ok("$#", &["[G54:5.000,", "[G92:0.000,"]).await?;

    // The startup lines: after a reset and at the end of the homing
    h.refused("$N0=G76 X1", 20).await?;
    h.refused("$N0=G0X1.00000Y1.00000Z1.00000F1000.0000S1000.00", 14).await?;
    h.ok("$N0=G20 G55", &[]).await?;
    h.ok("$N", &["$N0=G20G55\n$N1=\n"]).await?;
    h.ok("$G", &[" G54 ", " G21 "]).await?;
    let out = serial_until("\x18", ">G20G55:ok\n", WAIT).await;
    if !out.contains(">G20G55:ok\n") {
        return Err(format!("The startup line after Ctrl-X: {:?}", out));
    }
    h.ok("$G", &[" G55 ", " G20 "]).await?;
    #[cfg(feature = "with-eeprom")]
    {
        *rs274::state().await = rs274::Interpreter::new();
        crate::processing::settings_store::retrieve_offsets(h.processor)
            .await
            .map_err(|e| format!("retrieving the startup lines: {}", e.description()))?;
        h.ok("$N", &["$N0=G20G55\n"]).await?;
        h.ok("$I", &[":3018PRO]\n"]).await?;
    }

    // Asleep until a reset
    h.ok("$SLP", &["[MSG:Sleeping]"]).await?;
    status(&["<Sleep"]).await?;
    h.refused("G0 X1", 9).await?;
    h.refused("$H", 9).await?;
    byte(0x18).await;
    status(&["<Idle"]).await?;

    // The defaults
    h.ok("$N0=", &[]).await?;
    h.ok("$RST=#", &["[MSG:Restoring defaults]"]).await?;
    h.ok("$#", &["[G54:0.000,0.000,0.000]"]).await?;
    h.ok("$30=777", &[]).await?;
    h.ok("G21 G10 L2 P2 X3", &[]).await?;
    h.ok("$RST=$", &["[MSG:Restoring defaults]"]).await?;
    h.ok("$$", &[&format!("$30={:.3}\n", rs274::SPINDLE_MAX_RPM)]).await?;
    h.ok("$#", &["[G55:3.000,"]).await?;
    h.ok("$N0=G55", &[]).await?;
    h.ok("$RST=*", &["[MSG:Restoring defaults]"]).await?;
    h.ok("$#", &["[G55:0.000,"]).await?;
    h.ok("$N", &["$N0=\n"]).await?;
    byte(0x18).await;
    h.ok("$H", &[]).await?;
    h.ok("G21 G90 G0 X20 Y20 Z20", &[]).await?;
    h.at("homed after the sleep", [20.0, 20.0, 20.0]).await
}

/// `$21`: an end-stop pressed on the way halts the machine, not one pressed where the homing left it
#[cfg(feature = "with-homing")]
async fn hard_limits(h: &Host<'_>) -> Result<(), String> {
    use printhor_hwi_native::simulation::{self, Axis};
    h.ok("$21=1", &[]).await?;
    h.ok("$$", &["$21=1\n"]).await?;
    // Off the end-stops, back to them, and off again: the same, however long the move there is
    h.ok("G53 G1 X0 Y0 F2400", &[]).await?;
    h.ok("G90 G0 X30 Y30", &[]).await?;
    h.ok("G53 G0 X0 Y0", &[]).await?;
    h.ok("G53 G0 X30 Y30", &[]).await?;
    h.at("off the end-stops", [30.0, 30.0, 20.0]).await?;
    let x_steps = simulation::head_position()[0] as f64 / 30.0;
    // Pressed when the motion begins: the head can leave it
    simulation::configure_stuck_end_stop(Axis::X, true);
    // The machine is seen at rest with it (`tasks::task_limits` looks every 5 ms)
    Timer::after(Duration::from_millis(30)).await;
    h.ok("G53 G0 X40", &[]).await?;
    h.at("off a pressed switch", [40.0, 30.0, 20.0]).await?;
    simulation::configure_stuck_end_stop(Axis::X, false);
    // Pressed on the way
    h.ok("G1 X100 F1200", &[]).await?;
    Timer::after(Duration::from_millis(300)).await;
    expect_err("the hard limit");
    test_hooks::serial_port_1_capture_start();
    let hit = simulation::head_position()[0];
    simulation::configure_stuck_end_stop(Axis::X, true);
    Timer::after(Duration::from_millis(1000)).await;
    // The windows already queued are not played: 20 mm/s, so many mm are ms / 50
    let overrun = (simulation::head_position()[0] - hit) as f64 / x_steps;
    hwa::info!("The hard limit stopped X in {:.3} mm at 20 mm/s", overrun);
    if overrun > 0.25 {
        return Err(format!("The hard limit stopped X in {:.3} mm: the windows queued were played", overrun));
    }
    simulation::configure_stuck_end_stop(Axis::X, false);
    let out = test_hooks::serial_port_1_capture_stop();
    if !out.contains("Error:Hard limit: X") || (cfg!(grbl_replies) && !out.contains("ALARM:1\n")) {
        return Err(format!("A hard limit answered {:?}", out));
    }
    h.ok("$X", &[]).await?;
    #[cfg(feature = "with-ps-on")]
    h.ok("M80", &[]).await?;
    #[cfg(not(feature = "with-probe"))]
    {
        h.ok("$H", &[]).await?;
        h.ok("G90 G0 X20 Y20 Z20", &[]).await?;
        h.ok("G1 Z60 F600", &[]).await?;
        Timer::after(Duration::from_millis(300)).await;
        expect_err("the hard limit of Z");
        test_hooks::serial_port_1_capture_start();
        simulation::configure_stuck_end_stop(Axis::Z, true);
        Timer::after(Duration::from_millis(500)).await;
        simulation::configure_stuck_end_stop(Axis::Z, false);
        let out = test_hooks::serial_port_1_capture_stop();
        if !out.contains("Error:Hard limit: Z at its minimum") {
            return Err(format!("A hard limit of Z answered {:?}", out));
        }
        h.ok("$X", &[]).await?;
        #[cfg(feature = "with-ps-on")]
        h.ok("M80", &[]).await?;
        // The probe on the same input is no limit
        h.ok("$H", &[]).await?;
        h.ok("G90 G0 X20 Y20 Z20", &[]).await?;
        let steps = simulation::head_position()[2] / 20;
        simulation::configure_probe_object(Some([[0, i64::MAX], [0, i64::MAX], [0, steps * 12]]));
        let probed = h.ok("G38.2 Z5 F600", &[":1]"]).await;
        let away = h.ok("G0 Z20", &[]).await;
        simulation::configure_probe_object(None);
        probed?;
        away?;
        h.at("a probing with the limit of Z", [20.0, 20.0, 20.0]).await?;
    }
    h.ok("$21=0", &[]).await?;
    h.ok("$H", &[]).await?;
    h.ok("G90 G0 X20 Y20 Z20", &[]).await?;
    h.at("homed after the hard limit", [20.0, 20.0, 20.0]).await
}

/// The parameters of a host, and the loops and the subroutines of a job
#[cfg(feature = "with-gcode-params")]
async fn macros(h: &Host<'_>) -> Result<(), String> {
    use crate::processing::params::error as wrong;
    h.ok("G21 G90 G94 G54", &[]).await?;
    h.ok("G10 L2 P1 X0 Y0 Z0", &[]).await?;
    h.ok("G53 G0 X20 Y20 Z20", &[]).await?;
    h.ok("#1=5 #<depth>=[2 * 3]", &[]).await?;
    h.ok("G0 X[#1 * 4 + 10] Y[20 + #<depth>]", &[]).await?;
    h.at("parameters", [30.0, 26.0, 20.0]).await?;
    // Where the machine is, once the line before it ran
    h.ok("G0 X[#5420 - 5] Y#<_z>", &[]).await?;
    h.at("#5420", [25.0, 20.0, 20.0]).await?;
    h.refused("G0 X[1 / 0]", wrong::DIVISION_BY_ZERO).await?;
    h.refused("G0 X#<nothing>", wrong::INVALID_PARAMETER).await?;
    h.refused("o1 while [1]", wrong::NOT_IN_A_PROGRAM).await?;
    h.refused("M98 P1", if cfg!(feature = "with-print-job") { wrong::FLOW } else { wrong::NOT_IN_A_PROGRAM }).await?;
    h.at("refused", [25.0, 20.0, 20.0]).await?;
    #[cfg(feature = "with-homing")]
    {
        use printhor_hwi_native::simulation;
        h.ok("G0 X40", &[]).await?;
        h.at("before probing", [40.0, 20.0, 20.0]).await?;
        let steps = simulation::head_position()[2] / 20;
        simulation::configure_probe_object(Some([[0, i64::MAX], [0, i64::MAX], [0, steps * 12]]));
        // All of it sent at once: each line reads what the one before it did
        let answered = h.ahead("G38.2 Z5 F300\n#100=#5063\nG0 Z[#100 + 6]\n", 3).await;
        simulation::configure_probe_object(None);
        answered?;
        h.at("#5063", [40.0, 20.0, 18.0]).await?;
    }
    // The host is attended while its next lines wait for what runs
    h.ahead("G4 P0.6\n#101=[#5420 + 2]\nG0 X#101\n", 3).await?;
    #[cfg(all(feature = "with-sd-card", feature = "with-print-job"))]
    {
        // Longer than two blocks of the card: the loops and the calls go back in the file
        let far = format!("({})", "far ".repeat(20));
        let mut lines = std::vec!["%", "O1000", "G21 G90 G54", "G53 G0 X20 Y20 Z20", "o<step> sub", "G91 G1 X#1 F3000", "G90", "o<step> endsub [#1 + 1]"];
        lines.extend([far.as_str(); 14]);
        lines.extend(["#1=0 #2=1", "o1 while [#1 LT 3]", "o<step> call [#2]", "#2=#<_value>", "#1=[#1 + 1]", "o1 endwhile"]);
        lines.extend([far.as_str(); 14]);
        lines.extend(["o2 if [#5420 EQ 26]", "M98 P200 L2", "o2 else", "G53 G0 X0", "o2 endif", "M30", "O200", "G91 G1 Y[2 * 1.5] F3000", "G90", "M99", "%"]);
        h.job(&lines, "Print job terminated").await?;
        h.at("the job with loops", [26.0, 26.0, 20.0]).await?;
        h.job(&["G53 G0 X20 Y20", "o1 while [1]", "G53 G0 X21"], "Job line 2 refused: error 81").await?;
        h.at("the job without the end of its loop", [21.0, 20.0, 20.0]).await?;
        // A loop that does nothing can be stopped, and the rest of the machine runs meanwhile
        for line in ["M28 cnc.nc", "o1 while [1]", "o1 endwhile", "M29", "M23 cnc.nc", "M24"] {
            h.ok(line, &[]).await?;
        }
        h.ok("G53 G0 X22", &[]).await?;
        h.at("beside an endless job", [22.0, 20.0, 20.0]).await?;
        h.ok("M524", &[]).await?;
        Timer::after(Duration::from_millis(300)).await;
        h.job(&["G53 G0 X23", "M30"], "Print job terminated").await?;
        h.at("after an endless job", [23.0, 20.0, 20.0]).await?;
        macro_files(h).await?;
    }
    h.ok("G53 G0 X20 Y20 Z20", &[]).await?;
    h.at("after the macros", [20.0, 20.0, 20.0]).await
}

/// The macros in files of the card, called by a job and by a host
#[cfg(all(feature = "with-gcode-params", feature = "with-sd-card", feature = "with-print-job"))]
async fn macro_files(h: &Host<'_>) -> Result<(), String> {
    use std::{vec, vec::Vec};
    use crate::processing::params::error as wrong;
    h.refused("G65 P100 A2", wrong::FLOW).await?;
    h.refused("M150 P2", rs274::error::UNSUPPORTED).await?;
    let far = format!("({})", "far ".repeat(20));
    let files: [(&str, Vec<&str>); 4] = [
        // Its body after its label, longer than a block of the card
        ("100", [vec!["o100 sub"], vec![far.as_str(); 6], vec!["G91 G1 X#1 Y#2 F3000", "G90", "(DEBUG, at #5420)", "o<deep> call [1]", "o100 endsub"]].concat()),
        ("deep", vec!["G91 G1 Z[0 - #1] F3000", "G90"]),
        ("m150", vec!["G91 G1 X#16 F3000", "G90", "M99"]),
        ("m6", vec!["(PRINT, tool #<_selected_tool>%d for #<_current_tool>)", "G53 G0 X10", "M61 Q#<_selected_tool>"]),
    ];
    for (name, lines) in &files {
        h.ok(&format!("M28 macros/{}.ngc", name), &[]).await?;
        for line in lines {
            h.ok(line, &[]).await?;
        }
        h.ok("M29", &[]).await?;
    }
    // From a host: answered once it ends
    h.ok("G53 G0 X20 Y20 Z20", &[]).await?;
    h.ok("G65 P100 A2 B3", &["[MSG:at 22.0000]"]).await?;
    h.at("G65", [22.0, 23.0, 19.0]).await?;
    h.ok("G65 P100 L2 A1 B0", &[]).await?;
    h.at("G65 L2", [24.0, 23.0, 17.0]).await?;
    h.ok("M150 P2", &[]).await?;
    h.at("M150", [26.0, 23.0, 17.0]).await?;
    h.ok("(MSG, Hello there)", &["[MSG:Hello there]"]).await?;
    h.ok("T2 M6 G0 Y25", &["[MSG:tool 2"]).await?;
    h.at("M6", [10.0, 25.0, 17.0]).await?;
    h.ok("$G", &[" T2 "]).await?;
    // The tool is there already
    h.ok("M6", &[]).await?;
    // From a job, that goes on after them
    h.job(&["G53 G0 X20 Y20 Z20", far.as_str(), "G65 P100 A2 B1", "M150 P3", far.as_str(), "T1 M6", "G0 X[#5420 + 1]", "M30"], "Print job terminated").await?;
    h.at("a job with macros", [11.0, 21.0, 19.0]).await?;
    h.job(&["G53 G0 X20", "M151"], "Job line 2 refused: error 20").await?;
    // The card is as it was, and the next macro runs
    h.ok("G65 P100 A1 B1", &[]).await?;
    h.at("after a job refused", [21.0, 22.0, 18.0]).await?;
    // The compensation: the last move waits for the next one, and a job ends it
    #[cfg(feature = "with-cutter-comp")]
    {
        h.job(&["G53 G0 X20 Y20 Z20", "G41.1 D4 G1 X30 F3000", "X40", "Y30", "G40 G0 Y35", "M30"], "Print job terminated").await?;
        h.at("G41.1", [40.0, 35.0, 20.0]).await?;
        h.ok("G42.1 D4 G1 X30 Y20", &["ok"]).await?;
        h.at("G42.1 waits", [40.0, 35.0, 20.0]).await?;
        h.ok("$G", &[" G42 "]).await?;
        h.ok("X20", &[]).await?;
        h.refused("G55", rs274::error::COMP_ACTIVE).await?;
        h.ok("G40", &[]).await?;
        h.at("G40", [20.0, 22.0, 20.0]).await?;
        h.ok("G0 X21", &[]).await?;
        h.at("after G40", [21.0, 20.0, 20.0]).await?;
    }
    h.ok("T0 M61 Q0", &[]).await.map(|_| ())
}

/// `G38.x` over an object: a plate and its side, the misses, and the alarm of the first ones
#[cfg(feature = "with-homing")]
async fn probing(h: &Host<'_>) -> Result<(), String> {
    use printhor_hwi_native::simulation;
    h.ok("G21 G90 G94 G54", &[]).await?;
    h.ok("G10 L2 P1 X0 Y0 Z0", &[]).await?;
    h.ok("G49", &[]).await?;
    h.ok("G92.1", &[]).await?;
    h.ok("G53 G0 X20 Y20 Z20", &[]).await?;
    h.at("before probing", [20.0, 20.0, 20.0]).await?;
    // The object: from X 30 to 50, everywhere in Y, up to Z 12
    let head = simulation::head_position();
    let steps = |axis: usize, mm: i64| head[axis] * mm / 20;
    simulation::configure_probe_object(Some([[steps(0, 30), steps(0, 50)], [0, i64::MAX], [0, steps(2, 12)]]));
    let result = async {
        h.ok("G0 X40", &[]).await?;
        // Its top: the machine stops there, and the origin of the part is set on it
        h.ok("G38.2 Z5 F600", &["[PRB:40.000,20.000,12.0", ":1]"]).await?;
        h.at("G38.2 Z", [40.0, 20.0, 12.0]).await?;
        h.ok("$#", &["[PRB:40.000,20.000,12.0", ":1]"]).await?;
        h.ok("$G", &["[GC:G38.2 "]).await?;
        h.ok("G10 L20 P1 Z0", &[]).await?;
        // Away from it until the contact is lost
        h.ok("G38.4 Z5 F600", &[":1]"]).await?;
        h.at("G38.4", [40.0, 20.0, 12.0]).await?;
        // Its side, in X
        h.ok("G0 Z8", &[]).await?;
        h.ok("G53 G0 X20", &[]).await?;
        h.ok("G53 G0 Z8", &[]).await?;
        h.ok("G38.3 X45 F1200", &["[PRB:30.0", ":1]"]).await?;
        h.at("G38.3 X", [30.0, 20.0, 8.0]).await?;
        // The planner goes on from there
        h.ok("G0 X20 Y25", &[]).await?;
        h.at("after probing", [20.0, 25.0, 8.0]).await?;
        // Nothing on the way: `G38.3` goes on, `G38.2` halts the machine
        h.ok("G38.3 Y30 F1200", &["[PRB:20.000,30.000,8.000:0]"]).await?;
        h.at("G38.3 without contact", [20.0, 30.0, 8.0]).await?;
        expect_err("the alarm of G38.2");
        let out = serial_until("G38.2 Y35 F1200\n", "kill() called!\n", WAIT).await;
        if !out.contains(":0]") || (cfg!(grbl_replies) && !out.contains("ALARM:5\n")) || !out.contains("Error:Probing failed\n") {
            return Err(format!("G38.2 without contact answered {:?}", out));
        }
        Ok(())
    }
    .await;
    simulation::configure_probe_object(None);
    result?;
    Timer::after(Duration::from_millis(300)).await;
    h.ok("$X", &[]).await?;
    #[cfg(feature = "with-ps-on")]
    h.ok("M80", &[]).await?;
    h.ok("$H", &[]).await?;
    h.ok("G10 L2 P1 Z0", &[]).await?;
    h.ok("G90 G0 X20 Y20 Z20", &[]).await?;
    h.at("homed after the alarm", [20.0, 20.0, 20.0]).await
}

/// `$341=3`: `M6` measures the tool on the tool setter
#[cfg(feature = "with-homing")]
async fn setter(h: &Host<'_>) -> Result<(), String> {
    use printhor_hwi_native::simulation;
    h.ok("G21 G90 G94 G54 G49 G92.1", &[]).await?;
    h.ok("G53 G0 X20 Y20 Z20", &[]).await?;
    h.at("before the tool setter", [20.0, 20.0, 20.0]).await?;
    let head = simulation::head_position();
    let steps = |axis: usize, mm: i64| head[axis] * mm / 20;
    // As high as the tool is long
    let tool = |mm: i64| {
        simulation::configure_probe_object(Some([[steps(0, 40), steps(0, 50)], [steps(1, 40), steps(1, 50)], [0, steps(2, mm)]]))
    };
    let result = async {
        for setting in ["$341=3", "$342=1000", "$343=600", "$344=3000"] {
            h.ok(setting, &[]).await?;
        }
        h.ok("$$", &["$341=3\n", "$342=1000.000\n"]).await?;
        h.ok("G10 L2 P9 X0 Y0 Z0", &[]).await?;
        h.refused("T1 M6", 29).await?;
        h.ok("G10 L2 P9 X45 Y45 Z10", &[]).await?;
        tool(12);
        h.waits("T1 M6", "[MSG:Put tool 1", b"~").await?;
        h.ok("$#", &["[TLO:2.0"]).await?;
        // The origin of the part, with this tool
        h.ok("G0 X30 Y20 Z3", &[]).await?;
        h.at("with the first tool", [30.0, 20.0, 5.0]).await?;
        // Another one, 4 mm longer: its tip goes to the same place
        tool(16);
        h.waits("T2 M6", "[MSG:Put tool 2", b"~").await?;
        h.ok("$#", &["[TLO:6.0"]).await?;
        h.ok("Z3", &[]).await?;
        h.at("with the second tool", [30.0, 20.0, 9.0]).await?;
        h.ok("G49", &[]).await?;
        h.ok("G43 H1", &[]).await?;
        h.ok("$#", &["[TLO:2.0"]).await?;
        h.ok("$341=4", &[]).await?;
        h.ok("T3 M6", &[]).await?;
        h.at("M6 ignored", [30.0, 20.0, 9.0]).await
    }
    .await;
    simulation::configure_probe_object(None);
    result?;
    for line in ["$341=0", "$342=50", "$343=25", "$344=200", "T0 M61 Q0", "G49", "G10 L2 P9 X0 Y0 Z0", "G10 L1 P1 Z0", "G10 L1 P2 Z0"] {
        h.ok(line, &[]).await?;
    }
    h.ok("G53 G0 X20 Y20 Z20", &[]).await?;
    h.at("after the tool setter", [20.0, 20.0, 20.0]).await
}

/// What a power off keeps: the parameters from `#500` on and the dialect of the machine
async fn stored(h: &Host<'_>) -> Result<(), String> {
    let restart = async || -> Result<(), String> {
        #[cfg(feature = "with-eeprom")]
        {
            *rs274::state().await = rs274::Interpreter::new();
            crate::processing::settings_store::retrieve_offsets(h.processor)
                .await
                .map_err(|e| format!("retrieving what is stored: {}", e.description()))?;
        }
        Ok(())
    };
    #[cfg(feature = "with-gcode-params")]
    {
        h.ok("#500=12.5 #501=-3 #100=4", &[]).await?;
        #[cfg(feature = "with-print-job")]
        h.job(&["#501=[#500 * 2]", "M30"], "Print job terminated").await?;
        restart().await?;
        #[cfg(all(feature = "with-print-job", feature = "with-eeprom"))]
        h.ok("(DEBUG, #500 #501 #100)", &["[MSG:12.5000 25.0000 0.0000]"]).await?;
        h.ok("#500=0 #501=0", &[]).await?;
    }
    // One for the machine: for the jobs too, and after a power off
    h.ok("M803 S0 P1", &["RepRap on the machine"]).await?;
    h.refused("G90 G0 X10", 20).await?;
    let is = |on: bool| match rs274::enabled(hwa::CommChannel::Internal) == on {
        true => Ok(()),
        false => Err(format!("M803 P1: the machine is not in the dialect {}", on as u8)),
    };
    is(false)?;
    #[cfg(feature = "with-eeprom")]
    {
        rs274::set_enabled(true);
        restart().await?;
        is(false)?;
    }
    // From the next line on
    let out = serial_until("M803 S1 P1\nG90 G55\n$G\n", " G55 ", WAIT).await;
    if !out.contains("RS274NGC on the machine") || !out.contains(" G55 ") {
        return Err(format!("M803 S1 P1 answered {:?}", out));
    }
    is(true)?;
    h.refused("M803 S1 P2", 20).await?;
    h.ok("G54", &[]).await?;
    rs274::state().await.dialect = None;
    h.ok("G21 G90 G0 X20 Y20 Z20", &[]).await?;
    h.at("after what is stored", [20.0, 20.0, 20.0]).await
}

/// `M62` to `M68`: the outputs switched where they are in the path, and the wait for an input
async fn outputs(h: &Host<'_>) -> Result<(), String> {
    use printhor_hwi_native::simulation;
    // One without a role of its own
    const INPUT: u8 = 6;
    h.ok("G21 G90 G94 G54 G0 X20 Y20 Z20", &[]).await?;
    h.at("before the outputs", [20.0, 20.0, 20.0]).await?;
    #[cfg(feature = "with-fan-layer")]
    {
        use hwa::controllers::{motion_control::STEP_DRIVER, step_trace, tool_trace};
        let layer = || STEP_DRIVER.applied_tools().fan_layer;
        // Without the lag of the shaped axes
        #[cfg(feature = "with-input-shaping")]
        let shaping = h.processor.motion_planner.motion_config().get_input_shaping();
        #[cfg(feature = "with-input-shaping")]
        h.ok("M593 F0", &[]).await?;
        let from = step_trace::current();
        tool_trace::start();
        test_hooks::serial_port_1_capture_start();
        let lines = "G1 X25 F1200\nX30\nM62 P0\nX35\nM67 E0 Q40\nX40 M63 P0\nX60\n";
        test_hooks::serial_port_1_input(lines.as_bytes()).await;
        let deadline = Instant::now() + WAIT;
        while test_hooks::serial_port_1_captured().matches("ok\n").count() < 7 && Instant::now() < deadline {
            Timer::after(Duration::from_millis(5)).await;
        }
        let answered = test_hooks::serial_port_1_capture_stop();
        h.at("the outputs along the path", [60.0, 20.0, 20.0]).await?;
        let to = step_trace::current();
        let changes = tool_trace::stop();
        // Of the 40 mm of the path, at 10 and 15: the last change there is the one that counts
        let at = |mm: i64| from[0] + (to[0] - from[0]) * mm / 40;
        let seen: std::vec::Vec<_> = changes.iter().map(|(a, steps)| (a.fan_layer, steps[0])).collect();
        if seen != [(Some(100), at(10)), (Some(0), at(15))] {
            return Err(format!("The outputs changed at {:?}, from {} to {}: {:?}", seen, from[0], to[0], answered));
        }
        #[cfg(feature = "with-input-shaping")]
        h.processor.motion_planner.motion_config().set_input_shaping(shaping);
        // At once, along a move
        h.ok("G1 X20 F1200", &[]).await?;
        h.ok("M68 E0 Q70", &[]).await?;
        if layer() != Some(70) || !h.processor.event_bus.has_flags(hwa::EventFlags::MOVING).await {
            return Err(format!("M68 along a move: {:?}", layer()));
        }
        h.ok("M65 P0", &[]).await?;
        h.at("after M65", [20.0, 20.0, 20.0]).await?;
        if layer() != Some(0) {
            return Err(format!("M65: {:?}", layer()));
        }
    }
    h.refused("M62 P7", 39).await?;
    h.refused("M66 P7 L0", 39).await?;

    let result = async {
        // It waits, and the next line knows how it ended
        for (closed, line) in [(true, "M66 P5 L3 Q20"), (false, "M66 P5 L2 Q20"), (true, "M66 P5 L1 Q20"), (false, "M66 P5 L4 Q20")] {
            let begun = Instant::now();
            let (out, ()) = embassy_futures::join::join(serial_until(&format!("{}\n", line), "ok\n", WAIT), async {
                Timer::after(Duration::from_millis(300)).await;
                simulation::configure_control_input(INPUT, closed);
            })
            .await;
            let took = begun.elapsed().as_millis();
            if !out.contains("ok\n") || !(290..2000).contains(&took) {
                return Err(format!("{:?} answered {:?} in {} ms", line, out, took));
            }
            #[cfg(feature = "with-gcode-params")]
            h.ok("(DEBUG, %d#5399)", &[if closed { "[MSG:1]" } else { "[MSG:0]" }]).await?;
        }
        h.ok("M66 P5 L3 Q0.2", &[]).await?;
        #[cfg(feature = "with-gcode-params")]
        {
            h.ok("(DEBUG, %d#5399)", &["[MSG:-1]"]).await?;
            // It is read after the moves before it, and before the lines behind it
            simulation::configure_control_input(INPUT, true);
            Timer::after(Duration::from_millis(30)).await;
            h.ahead("G4 P0.2\nM66 P5 L0\n#100=#5399\nG0 X[20 + #100]\n", 4).await?;
            h.at("#5399", [21.0, 20.0, 20.0]).await?;
        }
        // A stop ends it
        test_hooks::serial_port_1_input(b"M66 P5 L2 Q60\n").await;
        Timer::after(Duration::from_millis(100)).await;
        byte(0x18).await;
        status_until("<Idle").await?;
        h.ok("G21 G90 G0 X20", &[]).await?;
        h.at("Ctrl-X in M66", [20.0, 20.0, 20.0]).await
    }
    .await;
    simulation::configure_control_input(INPUT, false);
    result
}

/// `G87`: with the tool under the part, the door does not raise Z
#[cfg(all(feature = "with-homing", feature = "with-laser-or-spindle"))]
async fn boring(h: &Host<'_>) -> Result<(), String> {
    use hwa::controllers::CutterState;
    use printhor_hwi_native::simulation;
    let cutter = || hwa::controllers::motion_control::STEP_DRIVER.applied_tools().cutter;
    let live = || h.processor.motion_planner.motion_status().get_live_position().world_pos;
    h.ok("G21 G90 G94 G54 G0 X20 Y20 Z20", &[]).await?;
    h.ok("$32=0", &[]).await?;
    h.ok("S500 M3", &[]).await?;
    h.at("before the boring", [20.0, 20.0, 20.0]).await?;
    const TURN: &str = "[MSG:Turn the tool by hand";
    test_hooks::serial_port_1_capture_start();
    test_hooks::serial_port_1_input(b"G98 G87 X30 Y20 Z8 R18 I-2 K12 F600\n").await;
    let paused = async |times: usize, z: f64| -> Result<(), String> {
        let deadline = Instant::now() + WAIT;
        while test_hooks::serial_port_1_captured().matches(TURN).count() < times {
            if Instant::now() > deadline {
                return Err(format!("G87 does not wait: {:?}", test_hooks::serial_port_1_captured()));
            }
            Timer::after(Duration::from_millis(5)).await;
        }
        Timer::after(Duration::from_millis(100)).await;
        let at = live().z.map_or(f64::NAN, |v| v.to_f64());
        match (at - z).abs() < 0.05 && cutter() == Some(CutterState::Off) {
            true => Ok(()),
            false => Err(format!("G87 waits at Z{} with {:?}", at, cutter())),
        }
    };
    let result = async {
        paused(1, 18.0).await?;
        test_hooks::serial_port_1_input(b"~").await;
        paused(2, 8.0).await?;
        // Somebody opens it to turn the tool
        let under = simulation::head_position();
        simulation::configure_control_input(1, true);
        Timer::after(Duration::from_millis(600)).await;
        if simulation::head_position() != under {
            return Err(format!("The door moved the tool under the part, from {:?} to {:?}", under, simulation::head_position()));
        }
        simulation::configure_control_input(1, false);
        Timer::after(Duration::from_millis(100)).await;
        let deadline = Instant::now() + WAIT;
        while !test_hooks::serial_port_1_captured().lines().any(|l| l == "ok") {
            if Instant::now() > deadline {
                return Err(format!("G87 never ends: {:?}", test_hooks::serial_port_1_captured()));
            }
            test_hooks::serial_port_1_input(b"~").await;
            Timer::after(Duration::from_millis(300)).await;
        }
        h.at("after G87", [30.0, 20.0, 20.0]).await?;
        match cutter() {
            Some(CutterState::Clockwise(500)) => Ok(()),
            other => Err(format!("The spindle after G87: {:?}", other)),
        }
    }
    .await;
    simulation::configure_control_input(1, false);
    test_hooks::serial_port_1_capture_stop();
    result?;
    h.waits("G99 G88 X40 Z10 R15 F600", "[MSG:Program paused", b"~").await?;
    h.at("G88", [40.0, 20.0, 15.0]).await?;
    h.ok("G80 M5", &[]).await?;
    h.ok("$32=1", &[]).await?;
    h.ok("G0 X20 Y20 Z20", &[]).await?;
    h.at("after the boring", [20.0, 20.0, 20.0]).await
}

/// `$L`: a job that begins at a line of its file
#[cfg(all(feature = "with-homing", feature = "with-sd-card", feature = "with-print-job", feature = "with-gcode-params"))]
async fn from_line(h: &Host<'_>) -> Result<(), String> {
    const PROGRAM: [&str; 11] = [
        "G21 G90 G54 G53 G0 X20 Y20 Z20", "S500 M3", "M106 S255", "G91", "o1 repeat [3]", "G1 X2 F1200", "o1 endrepeat",
        "G1 Z-5", "G1 Y10", "G90 G53 G0 Z20", "M30",
    ];
    let cutter_on = || hwa::controllers::motion_control::STEP_DRIVER.applied_tools().cutter.is_some_and(|c| c.is_on());
    // Writes and selects the program, and starts it at `line`. What it says until `end`
    let start = async |lines: &[&str], line: u32, end: &str| -> Result<(), String> {
        h.ok("M28 line.nc", &["Writing to file"]).await?;
        for line in lines {
            h.ok(line, &[]).await?;
        }
        h.ok("M29", &["Done saving file"]).await?;
        h.ok("M23 line.nc", &[]).await?;
        h.ok(&format!("$L={}", line), &[]).await?;
        let out = serial_until("M24\n", end, WAIT).await;
        Timer::after(Duration::from_millis(300)).await;
        match out.contains(end) {
            true => Ok(()),
            false => Err(format!("$L={} answered {:?}, expected {:?}", line, out, end)),
        }
    };
    h.ok("$32=0", &[]).await?;
    h.ok("M5", &[]).await?;
    h.ok("G21 G90 G53 G0 X40 Y40 Z10", &[]).await?;
    h.at("before $L", [40.0, 40.0, 10.0]).await?;
    h.refused("$L=2", 8).await?;

    // Over the place, with everything off, until the cycle start
    start(&PROGRAM, 9, "[MSG:Over the line").await?;
    let live = h.processor.motion_planner.motion_status().get_live_position().world_pos;
    let (x, y, z) = (live.x.map_or(0.0, |v| v.to_f64()), live.y.map_or(0.0, |v| v.to_f64()), live.z.map_or(0.0, |v| v.to_f64()));
    if (x - 26.0).abs() > 0.05 || (y - 20.0).abs() > 0.05 || z < 21.0 || cutter_on() {
        return Err(format!("$L waits at X{} Y{} Z{}, the spindle on: {}", x, y, z, cutter_on()));
    }
    h.refused("$L=3", 8).await?;
    let out = serial_until("~", "Print job terminated", WAIT).await;
    if !out.contains("Print job terminated") {
        return Err(format!("The job from a line does not end: {:?}", out));
    }
    h.at("the job from a line", [26.0, 30.0, 20.0]).await?;

    // A stop there: nothing of the program is left
    start(&PROGRAM, 9, "[MSG:Over the line").await?;
    byte(0x18).await;
    Timer::after(Duration::from_millis(300)).await;
    h.ok("$X", &[]).await?;
    h.ok("$G", &[" G90 ", " M5 M9 "]).await?;
    h.ok("$H", &[]).await?;
    h.ok("G90 G53 G0 X40 Y40 Z10", &[]).await?;
    h.at("after a stop over the line", [40.0, 40.0, 10.0]).await?;

    // Where it can not begin nothing moves
    for (lines, line, said) in [
        (&PROGRAM[..], 40, "Job line 40 refused: error 95"),
        (&["G53 G0 X20", "T7 M6", "G53 G0 X21"][..], 3, "[MSG:It needs the tool 7"),
        (&["G53 G0 X20", "G91 G38.2 Z-1 F100", "G53 G0 X21"][..], 3, "Job line 2 refused: error 95"),
    ] {
        start(lines, line, said).await?;
        h.ok("$G", &[" G90 "]).await?;
        h.at(said, [40.0, 40.0, 10.0]).await?;
    }
    // The next job begins at its beginning
    h.job(&["G90 G53 G0 X20 Y20 Z20", "G53 G0 X22", "M30"], "Print job terminated").await?;
    h.at("a whole job", [22.0, 20.0, 20.0]).await?;
    h.ok("$32=1", &[]).await?;
    h.ok("G53 G0 X20", &[]).await?;
    h.at("after $L", [20.0, 20.0, 20.0]).await
}

/// The spindle of an inverter (`with-spindle-vfd`): 400 Hz at `$30`
#[cfg(all(feature = "with-spindle-vfd", feature = "with-homing"))]
async fn vfd(h: &Host<'_>) -> Result<(), String> {
    use printhor_hwi_native::simulation::spindle_drive;
    let turns = |what: &str, hz: f64| -> Result<(), String> {
        let output = spindle_drive::output();
        match (output - hz).abs() < 9.0 {
            true => Ok(()),
            false => Err(format!("{}: the inverter is at {} Hz, not at {}", what, output, hz)),
        }
    };
    let wait = Duration::from_millis(900);
    h.ok("G21 G90 G94 G54 G0 X20 Y20 Z20", &[]).await?;
    h.ok("S500 M3", &[]).await?;
    Timer::after(wait).await;
    turns("M3 of a laser", 0.0)?;
    h.ok("M5", &[]).await?;
    h.ok("$30=1000", &[]).await?;
    h.ok("$32=0", &[]).await?;
    // Answered once it turns, stopped before it turns the other way
    h.ok("S1000 M3", &[]).await?;
    turns("M3", 400.0)?;
    // Answered within 2 % of it
    Timer::after(wait).await;
    status(&["FS:0,1000"]).await?;
    h.ok("S500 M4", &[]).await?;
    turns("M4", -200.0)?;
    h.ok("M5", &[]).await?;
    turns("M5", 0.0)?;
    // The override, the door and a stop
    h.ok("S500 M3", &[]).await?;
    byte(0x9a).await;
    Timer::after(wait).await;
    turns("the override", 220.0)?;
    byte(0x99).await;
    byte(0x84).await;
    Timer::after(wait).await;
    turns("the door", 0.0)?;
    byte(b'~').await;
    Timer::after(wait).await;
    turns("the door closed", 200.0)?;
    byte(0x18).await;
    Timer::after(wait).await;
    turns("Ctrl-X", 0.0)?;
    // Faults: a drive that cuts its output, that does not start, and that does not answer
    let home = async || -> Result<(), String> {
        h.ok("$X", &[]).await?;
        h.ok("$H", &[]).await?;
        h.ok("G21 G90 G54 G0 X20 Y20 Z20", &[]).await.map(|_| ())
    };
    let result = async {
        h.ok("S500 M3", &[]).await?;
        let out = {
            spindle_drive::set_tripped(true);
            serial_until("", "ALARM:14", WAIT).await
        };
        if !out.contains("ALARM:14") {
            return Err(format!("A spindle that stops by itself: {:?}", out));
        }
        home().await?;
        let out = serial_until("S500 M3\n", "ALARM:14", WAIT).await;
        if !out.contains("ALARM:14") {
            return Err(format!("A spindle that does not start: {:?}", out));
        }
        spindle_drive::set_tripped(false);
        home().await?;
        // While it goes to the speed of an override, without any command
        h.ok("S500 M3", &[]).await?;
        spindle_drive::set_tripped(true);
        let out = {
            byte(0x91).await;
            serial_until("", "ALARM:14", WAIT)
        }.await;
        spindle_drive::set_tripped(false);
        if !out.contains("ALARM:14") {
            return Err(format!("A spindle that does not reach the speed of an override: {:?}", out));
        }
        home().await?;
        h.ok("S500 M3", &[]).await?;
        spindle_drive::set_mute(true);
        let out = serial_until("", "ALARM:14", WAIT).await;
        if !out.contains("ALARM:14") {
            return Err(format!("An inverter that does not answer: {:?}", out));
        }
        spindle_drive::set_mute(false);
        // It is told to stop as soon as it listens
        Timer::after(Duration::from_millis(1500)).await;
        turns("the inverter back", 0.0)?;
        home().await
    }
    .await;
    spindle_drive::set_tripped(false);
    spindle_drive::set_mute(false);
    result?;
    // As it was: the other parts take S over it
    h.ok(&format!("$30={}", rs274::SPINDLE_MAX_RPM), &[]).await?;
    h.ok("$32=1", &[]).await?;
    h.at("after the inverter", [20.0, 20.0, 20.0]).await
}
