//! The G-code writer of the generated tests (the print tests, the laser tests): the lines, the
//! position of the head, the feed rate (an `F` word only when it changes) and the time estimate

use crate::settings::gcode_number;

/// Writes G-code lines, keeping the position, the feed rate and the time
pub(crate) struct GcodeWriter {
    pub(crate) gcode: String,
    /// The command lines (comments left out)
    pub(crate) commands: usize,
    /// Where the head is (mm)
    pub(crate) pos: [f64; 3],
    /// The feed rate of the last `F` word (mm/s)
    pub(crate) feed: f64,
    /// The time estimate (s)
    pub(crate) time_s: f64,
    /// The acceleration of the time estimate (mm/s²)
    accel: f64,
}

impl GcodeWriter {
    pub(crate) fn new(pos: [f64; 3], accel: f64) -> Self {
        GcodeWriter { gcode: String::new(), commands: 0, pos, feed: 0.0, time_s: 0.0, accel }
    }

    pub(crate) fn cmd(&mut self, text: impl AsRef<str>) {
        self.gcode.push_str(text.as_ref());
        self.gcode.push('\n');
        self.commands += 1;
    }

    pub(crate) fn comment(&mut self, text: impl AsRef<str>) {
        self.gcode.push_str("; ");
        self.gcode.push_str(text.as_ref());
        self.gcode.push('\n');
    }

    /// The time of a move of `d` mm at `v` mm/s, from and to a stop (a trapezoid)
    pub(crate) fn move_time(&self, d: f64, v: f64) -> f64 {
        let a = self.accel;
        if d * a >= v * v { d / v + v / a } else { 2.0 * (d / a).sqrt() }
    }

    /// The `F` word of a move at `speed` mm/s: empty when the feed rate is that one already
    pub(crate) fn f(&mut self, speed: f64) -> String {
        if (speed - self.feed).abs() < 1e-9 {
            return String::new();
        }
        self.feed = speed;
        format!(" F{}", gcode_number(speed * 60.0))
    }

    /// The distance (mm) from the head to X, Y
    pub(crate) fn distance(&self, x: f64, y: f64) -> f64 {
        (x - self.pos[0]).hypot(y - self.pos[1])
    }

    /// A rapid to Z (mm) at `speed` mm/s, when it is not there
    pub(crate) fn move_z(&mut self, z: f64, speed: f64) {
        if (z - self.pos[2]).abs() < 1e-9 {
            return;
        }
        let f = self.f(speed);
        self.cmd(format!("G0 Z{}{f}", gcode_number(z)));
        self.time_s += (z - self.pos[2]).abs() / speed;
        self.pos[2] = z;
    }

    /// A move to X, Y at `speed` mm/s: `code` (`G0`, `G1`) with the `words` after X and Y (` E1.2`)
    pub(crate) fn move_xy(&mut self, code: &str, x: f64, y: f64, words: &str, speed: f64) {
        let d = self.distance(x, y);
        let f = self.f(speed);
        self.cmd(format!("{code} X{} Y{}{words}{f}", gcode_number(x), gcode_number(y)));
        self.time_s += self.move_time(d, speed);
        self.pos[0] = x;
        self.pos[1] = y;
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn lines_feed_rates_and_time() {
        let mut w = GcodeWriter::new([0.0, 0.0, 10.0], 1000.0);
        w.comment("start");
        w.move_z(10.0, 10.0);
        w.move_z(5.0, 10.0);
        w.move_xy("G0", 30.0, 40.0, "", 100.0);
        w.move_xy("G1", 30.0, 50.0, " E0.5", 100.0);
        w.move_xy("G1", 30.0, 60.0, "", 20.0);
        assert_eq!(w.gcode, "; start\nG0 Z5 F600\nG0 X30 Y40 F6000\nG1 X30 Y50 E0.5\nG1 X30 Y60 F1200\n");
        assert_eq!((w.commands, w.pos, w.feed), (4, [30.0, 60.0, 5.0], 20.0));
        // 0.5 s down, 50 mm at full speed (0.5 s + 0.1 s), 10 mm without reaching it (2 × 0.1 s),
        // 10 mm at 20 mm/s (0.5 s + 0.02 s)
        assert!((w.time_s - (0.5 + 0.6 + 0.2 + 0.52)).abs() < 1e-9, "{}", w.time_s);
        assert_eq!(w.distance(33.0, 64.0), 5.0);
    }
}
