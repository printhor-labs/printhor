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

    // Refused as a whole: neither its modes nor its moves
    h.refused("G91 G0 X1 X2", 25).await?;
    h.refused("G0 G1 X1", 21).await?;
    h.refused("G84 X1", 20).await?;
    h.refused("G0 X9999", 15).await?;
    h.refused("G1 X1 M104", 20).await?;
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
        if cutter != Some(hwa::controllers::CutterState::Clockwise(50)) {
            return Err(format!("S12000 of 24000: {:?}", cutter));
        }
        h.ok("$32=1", &[]).await?;
        h.ok("$30=1000", &[]).await?;
        h.ok("M5", &[]).await?;
    }

    // The program waits for the cycle start
    h.waits("M0", "[MSG:Program paused", b"~").await?;
    h.waits("T2 M6", "[MSG:Put tool 2", b"~").await?;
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
    #[cfg(feature = "with-homing")]
    {
        probing(h).await?;
        hard_limits(h).await?;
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

/// `$21`: an end-stop pressed on the way halts the machine, not one pressed where the homing left it
#[cfg(feature = "with-homing")]
async fn hard_limits(h: &Host<'_>) -> Result<(), String> {
    use printhor_hwi_native::simulation::{self, Axis};
    h.ok("$21=1", &[]).await?;
    h.ok("$$", &["$21=1\n"]).await?;
    // Off the end-stops, back to them, and off again
    h.ok("G90 G0 X30 Y30", &[]).await?;
    h.ok("G53 G0 X0 Y0", &[]).await?;
    h.ok("G53 G0 X30 Y30", &[]).await?;
    h.at("off the end-stops", [30.0, 30.0, 20.0]).await?;
    // Pressed when the motion begins: the head can leave it
    simulation::configure_stuck_end_stop(Axis::X, true);
    h.ok("G53 G0 X40", &[]).await?;
    h.at("off a pressed switch", [40.0, 30.0, 20.0]).await?;
    simulation::configure_stuck_end_stop(Axis::X, false);
    // Pressed on the way
    h.ok("G1 X100 F1200", &[]).await?;
    Timer::after(Duration::from_millis(300)).await;
    expect_err("the hard limit");
    test_hooks::serial_port_1_capture_start();
    simulation::configure_stuck_end_stop(Axis::X, true);
    Timer::after(Duration::from_millis(1000)).await;
    simulation::configure_stuck_end_stop(Axis::X, false);
    let out = test_hooks::serial_port_1_capture_stop();
    if !out.contains("Error:Hard limit: X") || (cfg!(grbl_replies) && !out.contains("ALARM:1\n")) {
        return Err(format!("A hard limit answered {:?}", out));
    }
    h.ok("$X", &[]).await?;
    #[cfg(feature = "with-ps-on")]
    h.ok("M80", &[]).await?;
    h.ok("$21=0", &[]).await?;
    h.ok("$H", &[]).await?;
    h.ok("G90 G0 X20 Y20 Z20", &[]).await?;
    h.at("homed after the hard limit", [20.0, 20.0, 20.0]).await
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
