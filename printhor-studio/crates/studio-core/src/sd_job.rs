//! A job of the SD card of the board, started from the studio (`M20`, `M23`, `M24`), also from a line of
//! its file (`$L=<line>`, the CNC dialect): the files listed, and how the job goes, by what the board says.

/// A file of the card
#[derive(Clone, Debug, PartialEq, Eq)]
pub struct SdFile {
    /// What `M23` takes: short names, without spaces
    pub path: String,
    pub size: u64,
    /// Its long path
    pub name: String,
}

/// The programs in the reply of `M20 L`: `<path> <size> <long path>`, between its first and last lines
pub fn parse_list<S: AsRef<str>>(lines: &[S]) -> Vec<SdFile> {
    let mut files: Vec<SdFile> = lines
        .iter()
        .map(|l| l.as_ref().trim())
        .skip_while(|l| !l.starts_with("Begin file list"))
        .skip(1)
        .take_while(|l| !l.starts_with("End file list"))
        .filter_map(|l| {
            let mut words = l.splitn(3, ' ');
            let path = words.next()?.to_string();
            let size = words.next()?.parse().ok()?;
            let name = words.next().map(str::trim).filter(|n| !n.is_empty()).map_or_else(|| path.clone(), str::to_string);
            is_program(&name).then_some(SdFile { path, size, name })
        })
        .collect();
    files.sort_by_key(|f| f.name.to_lowercase());
    files
}

/// Whether a file is G-code, by the end of its name
fn is_program(name: &str) -> bool {
    const ENDS: [&str; 9] = ["gcode", "gco", "g", "gc", "nc", "ngc", "tap", "cnc", "txt"];
    name.rsplit_once('.').is_some_and(|(_, end)| ENDS.iter().any(|e| end.eq_ignore_ascii_case(e)))
}

/// The commands that start a file at a line (counted from 1)
pub fn start_commands(path: &str, line: u32) -> Vec<String> {
    let mut commands = vec![format!("M23 {path}")];
    if line > 1 {
        commands.push(format!("$L={line}"));
    }
    commands.push("M24".into());
    commands
}

/// What the machine waits a `~` for
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum Wait {
    /// The tool is over the line where the job begins
    Approach,
    /// `M0`, `M1`
    Program,
    /// This tool in the spindle
    Tool(u32),
    /// The tool turned by hand (`G87`)
    Turn,
}

/// Why a job stopped, or did not begin
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum Reason {
    /// It needs this tool in the spindle
    Tool(u32),
    NotHomed,
    /// A line of the program refused, with its code
    Refused { line: u32, code: u32 },
}

/// A job can not begin at the line asked (the firmware's `error:95`)
pub const NOT_FROM_HERE: u32 = 95;

#[derive(Clone, Copy, Debug, Default, PartialEq, Eq)]
pub enum State {
    #[default]
    Idle,
    /// The program is read up to this line, nothing moves
    Reading(u32),
    Waiting(Wait),
    Running,
    Paused,
    Done,
    /// The line where it stopped, as far as the board said. It reads ahead of the tool
    Stopped(Option<u32>),
    /// By a host (`M524`)
    Cancelled,
}

/// The job, as the board tells it
#[derive(Clone, Copy, Debug, Default, PartialEq, Eq)]
pub struct SdJob {
    pub state: State,
    pub reason: Option<Reason>,
}

impl SdJob {
    pub fn is_active(&self) -> bool {
        matches!(self.state, State::Reading(_) | State::Waiting(_) | State::Running | State::Paused)
    }

    /// The line to begin again from, when the job stopped by itself in the middle
    pub fn stopped_line(&self) -> Option<u32> {
        match (self.state, self.reason) {
            (_, Some(Reason::Tool(_) | Reason::NotHomed | Reason::Refused { code: NOT_FROM_HERE, .. })) => None,
            (_, Some(Reason::Refused { line, .. })) => Some(line),
            (State::Stopped(line), None) => line.filter(|l| *l > 0),
            _ => None,
        }
    }

    /// The job once the board said `line`
    #[must_use]
    pub fn after(mut self, line: &str) -> SdJob {
        let line = line.trim();
        let line = line.strip_prefix("echo:").map_or(line, str::trim_start);
        let message = line.strip_prefix("[MSG:").map(|m| m.trim_end_matches(']'));
        let active = self.is_active();
        if let Some(message) = message {
            if let Some(n) = message.strip_prefix("Reading up to the line ") {
                self.state = State::Reading(number(n).unwrap_or(0));
            } else if let Some(n) = message.strip_prefix("It needs the tool ") {
                self.reason = number(n).map(Reason::Tool);
            } else if message.starts_with("Home the machine before") {
                self.reason = Some(Reason::NotHomed);
            } else if let Some((place, code)) = message.split_once(" refused: error ") {
                if let Some((_, n)) = place.rsplit_once(" line ")
                    && self.reason.is_none()
                    && let (Some(line), Some(code)) = (number(n), number(code))
                {
                    self.reason = Some(Reason::Refused { line, code });
                }
            } else if active {
                let wait = if message.starts_with("Over the line") {
                    Wait::Approach
                } else if message.starts_with("Program paused") {
                    Wait::Program
                } else if let Some(n) = message.strip_prefix("Put tool ").and_then(number) {
                    Wait::Tool(n)
                } else if message.starts_with("Turn the tool") {
                    Wait::Turn
                } else {
                    return self;
                };
                self.state = State::Waiting(wait);
            }
        } else if line.starts_with("Print job resumed") {
            // Written after the first lines of the job, maybe
            if matches!(self.state, State::Idle | State::Paused) {
                self.state = State::Running;
            }
        } else if line.starts_with("Print job paused") {
            if active {
                self.state = State::Paused;
            }
        } else if line.starts_with("SD printing byte") {
            // Started by another host, or before this connection
            if !active {
                self = SdJob { state: State::Running, reason: None };
            }
        } else if line.starts_with("Print job terminated") || line.starts_with("Done printing file") {
            self.state = State::Done;
        } else if line.starts_with("Print job aborted") {
            self = SdJob { state: State::Cancelled, reason: None };
        } else if line.starts_with("Job aborted") && self.state != State::Cancelled {
            // Before or after the one of the `M524`, if there was one
            self.state = State::Stopped(line.split_once("at line ").and_then(|(_, n)| number(n)));
        }
        self
    }
}

/// The number at the beginning of a text
fn number(text: &str) -> Option<u32> {
    let digits = text.len() - text.trim_start_matches(|c: char| c.is_ascii_digit()).len();
    text[..digits].parse().ok()
}

#[cfg(test)]
mod tests {
    use super::*;

    fn job(lines: &[&str]) -> SdJob {
        lines.iter().fold(SdJob::default(), |job, line| job.after(line))
    }

    #[test]
    fn the_files_of_the_card() {
        let reply = ["Begin file list", "PARTS/POCKET~1.NC 120 parts/pocket big.nc", "NOTES.PDF 9 notes.pdf", "a.gco 1234", "End file list"];
        let file = |path: &str, size, name: &str| SdFile { path: path.into(), size, name: name.into() };
        assert_eq!(parse_list(&reply), [file("a.gco", 1234, "a.gco"), file("PARTS/POCKET~1.NC", 120, "parts/pocket big.nc")]);
        assert!(parse_list(&["echo: M20: Unable to list"]).is_empty());
    }

    #[test]
    fn it_starts_whole_or_from_a_line() {
        assert_eq!(start_commands("a.gco", 1), ["M23 a.gco", "M24"]);
        assert_eq!(start_commands("a.gco", 120), ["M23 a.gco", "$L=120", "M24"]);
    }

    #[test]
    fn a_job_from_a_line() {
        // The board may say the first ones in another order
        for start in [["echo: Print job resumed", "[MSG:Reading up to the line 9]"], ["[MSG:Reading up to the line 9]", "echo: Print job resumed"]] {
            let reading = job(&start);
            assert_eq!(reading.state, State::Reading(9));
            let over = reading.after("[MSG:Over the line: check the place, then ~]");
            assert_eq!(over.state, State::Waiting(Wait::Approach));
            assert!(over.is_active());
            assert_eq!(over.after("echo: Print job terminated").state, State::Done);
            // Cancelled there: its two answers come in any order
            for order in [["echo: Print job aborted", "echo: Job aborted (error at line 8)"], ["echo: Job aborted (error at line 8)", "echo: Print job aborted"]] {
                let cancelled = order.iter().fold(over, |job, line| job.after(line));
                assert_eq!((cancelled.state, cancelled.stopped_line()), (State::Cancelled, None));
            }
        }
    }

    #[test]
    fn it_can_not_begin_there() {
        let start = ["echo: Print job resumed", "[MSG:Reading up to the line 40]"];
        let then = |lines: &[&str]| lines.iter().fold(job(&start), |job, line| job.after(line));
        let missing = then(&["[MSG:Job line 40 refused: error 95]", "echo: Job aborted (error at line 12)"]);
        assert_eq!(missing.reason, Some(Reason::Refused { line: 40, code: NOT_FROM_HERE }));
        assert_eq!((missing.state, missing.stopped_line()), (State::Stopped(Some(12)), None));
        let tool = then(&["[MSG:It needs the tool 7: T7 M6 before, or M61 Q7]", "[MSG:Job line 3 refused: error 95]", "echo: Job aborted (error at line 3)"]);
        assert_eq!((tool.reason, tool.stopped_line()), (Some(Reason::Tool(7)), None));
        assert_eq!(then(&["[MSG:Home the machine before]"]).reason, Some(Reason::NotHomed));
    }

    #[test]
    fn it_stops_in_the_middle() {
        let running = job(&["echo: Print job resumed"]);
        let refused = running.after("[MSG:Job line 14 refused: error 20]").after("echo: Job aborted (error at line 16)");
        assert_eq!(refused.stopped_line(), Some(14));
        assert_eq!(running.after("Job aborted at line 31: printer halted").stopped_line(), Some(31));
        assert_eq!(running.after("[MSG:Put tool 3, then ~]").state, State::Waiting(Wait::Tool(3)));
        let paused = running.after("echo: Print job paused");
        assert_eq!(paused.state, State::Paused);
        assert_eq!(paused.after("echo: Print job resumed").state, State::Running);
    }

    #[test]
    fn what_is_not_of_a_job() {
        // A tool change sent by hand, and any other line
        for line in ["[MSG:Put tool 3, then ~]", "echo: Print job paused", "ok", "[MSG:", "echo:", "[MSG:Caf\u{e9}]"] {
            assert_eq!(job(&[line]), SdJob::default(), "{line}");
        }
        assert_eq!(job(&["SD printing byte 10/200"]).state, State::Running);
    }
}
