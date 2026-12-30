# G-code dialects

printhor reads two dialects of G-code. The same code may mean different things in each one (`G28`,
`G4 P`, `M3 S`), so a machine is in one of them at a time.

| | RepRap | RS274NGC (`dialect-rs274ngc`, incubation) |
|---|---|---|
| For | FDM printers (Marlin, slicers) | CNC machines (GRBL, LinuxCNC, CAM post-processors) |
| Commands in a line | One. A line with several is refused as a whole | Several, one of each modal group, in the order of RS274NGC |
| A line with only words (`X10`) | Not supported | The modal motion |
| Words nobody uses | Ignored | The line is refused (`error:36`) |
| `G28` | Homing | Go to the stored position (`G28.1`). The homing is `$H` |
| `G4 P` | Milliseconds | Seconds |
| `M3 S` | 0 to 255 | rpm, up to `$30` |
| `G10` | Firmware retraction | Work offsets and tool table |
| `G92` | Sets the position | An offset (`G92.1`, `G92.2`, `G92.3`) |
| `M0`, `M1`, `M6` | Not supported | The program waits for the cycle start (`~`) |

The CNC profiles (`cartessian-cnc`, `core-xy-cnc`, `wasm_cnc`) include `dialect-rs274ngc`: the machine
starts in the RS274NGC dialect, its print jobs too (`DIALECT_RS274NGC=false` at build time: in the
RepRap one). The FDM profiles do not have it.

`M803 S0` changes the port that sends it to RepRap from the next line on, `M803 S1` back, and `M803`
tells which one it uses. The other ports and the jobs keep theirs. The change is not stored: a restart
or a soft reset (Ctrl-X) ends it. Printhor Studio sends `M803 S0` on its own port, as it writes RepRap
G-code. The codes that only printhor or Marlin have
(`M500`, `M114`, `M104`...) and the `$` commands work in both dialects, alone in their line.

`M803 S0 P1` changes the dialect of the **machine**, `M803 S1 P1` back: that of the jobs and of every port that
does not ask for another one. It is stored at once in the EEPROM (without `M500`), and `$RST=$` goes back to
that of the build (`DIALECT_RS274NGC`). Not while something moves or a job runs.

## Codes of the RS274NGC dialect

- **Motion**: `G0`, `G1`, `G2`/`G3` (`with-arcs`), `G80`, and the cycles `G73`, `G81`, `G82`, `G83`,
  `G85`, `G86`, `G89` (`R`, `Q`, `P`, `L`; `G98`/`G99`), and the tapping ones `G84`, `G74` (see
  [Tapping](#tapping)), and the boring ones that need a hand, `G87`, `G88` (see [Boring](#boring)).
- **Inputs and outputs**: `M62`-`M65`, `M66`, `M67`, `M68` (see [Inputs and outputs](#inputs-and-outputs)).
- **Probing**: `G38.2`-`G38.5` (see below).
- **Modes**: `G17`-`G19`, `G20`/`G21`, `G90`/`G91`, `G90.1`/`G91.1`, `G93`/`G94`, `G61`/`G61.1`/`G64`.
- **Cutter compensation** (`with-cutter-comp`): `G40`, `G41`, `G42`, `G41.1`, `G42.1` (see below).
- **Frames**: `G53`, `G54`-`G59.3`, `G54.1 P<n>`, `G10 L1`/`L2`/`L10`/`L11`/`L20`, `G52`, `G92`-`G92.3`, `G43`, `G43.1`, `G43.2`, `G49`,
  `G28`, `G28.1`, `G30`, `G30.1` (see [Work offsets](#work-offsets)).
- **Program**: `G4`, `M0`-`M9`, `M30`, `M61 Q<tool>` (the tool that is in the spindle, without a change), `F`, `S`, `T`, `N`, `O<number>`, `/`, `%`.
- **Parameters** (`with-gcode-params`): `#`, `[...]`, the O-codes, `M98`, `M99`, `G65`, `M100`-`M199`, a macro for `M6` (see below).

`G61` and `G61.1` rest at the end of every move. `G64` takes the tolerances of LinuxCNC (`P`, `Q`), but the
corners never leave the path, whatever they allow.

## Program flow

- `M0`, `M1` and `M6` wait for the cycle start (`~`), also with more lines sent behind them. `M6` can also
  [measure the tool](#tool-setter).
- **Optional stop**: whether `M1` stops. On at the start; `$O` or the real-time `0x88` (grblHAL's) change it.
- **Block delete**: whether the lines that begin with `/` are skipped. On at the start; `$B` changes it.
- Both are of the whole machine (hosts and jobs), and are not stored.
- Every line has one answer, also an empty one, a comment, a `%` or a line skipped: the hosts count them.
- A comment not closed in its line is refused (`error:1`), and hides nothing of the next one.
- The decimals that do not fit (beyond nine digits or so) are dropped, not refused.

With an EEPROM, the work offsets, the stored positions, the tool table, the parameters from `#500`, the texts (`$N0`, `$N1`, `$I=`)
and `$10`, `$13`, `$21` and `$30`-`$32` are stored when they change, as GRBL does.

### Run from a line

`$L=<line>` between `M23` and `M24` begins the job of the SD card at that line of its file, counted from 1 (the
one of `Ln:` and of `Job line <n> refused`). Printhor Studio does it too: "Job of the SD card", in Verify and
adjust, with the program, the line, Go on (`~`), a pause and a cancel.

1. The program is read from its beginning without moving, to know its state there: the units, the offsets, the
   position, the spindle, the coolant, the feed rate, the parameters.
2. Z goes up to the top of its travel, then the tool over the place, and the machine waits: **look at it**, then
   `~`.
3. The spindle and the coolant start, Z goes down at the feed rate of the program, and the job goes on. A laser is
   turned on once down.

- What the program writes before the line is written: `G10`, `G28.1`, `G30.1`, the parameters stored. Its dwells, its
  pauses and its waits for an input are skipped. Its outputs are set at once, before moving.
- A line within a loop is reached the first time. One within a subroutine that is not run: the next one.
- Refused, without moving (`error:95`): a line that is not in the program or is in a contour with the cutter
  compensation, a probing before it, another tool than the one in the spindle (`T<n> M6` or `M61 Q<n>` first) and a
  machine not homed.
- The descent is vertical: begin at a line out of the material, or where the hole or the slot is already cut.
- `$L` is for one start; `$L=0` forgets it. `error:8` without a file selected, or with the job begun.

## Parameters, expressions and subroutines

With `with-gcode-params` (in the CNC profiles), the language of LinuxCNC. The value of any word can be a
parameter or an expression: `G1 X[#1 * 2 + 5] F#<feed>`.

- **Parameters**: `#1` to `#5602`, and names (`#<depth>`). `#1`-`#30` and the names are of each subroutine
  call; the others, and the names that begin with `_`, of the whole machine: hosts and jobs share them.
  They are lost when the machine restarts. A name without a value is an error, a number is 0.
- **Assignments**: `#1=5 #2=[#1 + 1]`. They take effect at the end of their line, as in LinuxCNC: `#2` gets
  the previous value of `#1` there.
- **Operators**: `**`, `* / MOD`, `+ -`, `EQ NE GT GE LT LE`, `AND OR XOR`. **Functions**: `SIN COS TAN ASIN
  ACOS ATAN[y]/[x]` (degrees), `SQRT ABS ROUND FIX FUP LN EXP EXISTS[#<name>]`.
- **State of the machine**, to read: the last probing (`#5061`-`#5070`), the last `M66` (`#5399`), `G28` and `G30` (`#5161`-, `#5181`-),
  `G92` (`#5210`-`#5219`), the work offsets (`#5220`-`#5389`, their rotation in `#5230`, `#5250`...), the position in the machine
  frame (`#5021`-`#5029`, `#<_abs_x>`), the tool in the spindle (`#5400`-`#5410`), the position
  (`#5420`-`#5428`), and names as `#<_x>`, `#<_feed>`, `#<_metric>`, `#<_current_tool>`.
- **`#500` to `#515` are stored in the EEPROM**, as FANUC's (`CNC_PARAMS_STORED` says how many): those a host changes
  at the end of its line, those of a job when it ends. The rest are lost without power. `$RST=*` clears them.
- **Flow control**, only in the programs of the SD card: `o100 sub`/`endsub`/`return`/`call [..] [..]`, `if`/`elseif`/
  `else`/`endif`, `while`/`endwhile`, `do`/`while`, `repeat`/`endrepeat`, `break`, `continue`, with numbers
  or names (`o<pocket> call [5]`); and Fanuc's `M98 P100 L2` with `O100` ... `M99`. The subroutines are in the
  same file, before or after their call, or in a file of their own (below). `M99` in the main program begins it
  again.
- **Messages**: `(MSG, text)` is sent to the host as `[MSG:text]`. In `(DEBUG, x is #1)` and `(PRINT, ...)` the
  parameters are replaced by their values, with 4 decimals or as `%d`, `%f` or `%.2f` say. They are sent when
  their line is read: the moves before it may be still in the queue.

A host can use parameters and expressions, but not the O-codes: its lines can not be gone back to. A
line with `#`, `[` or a comment is read once the previous one has ended, so `#1=#5063` right after a `G38.2` has the
new contact.

| `error:` | |
|---|---|
| `71` | A function or an operator that does not exist |
| `72`, `73`, `76` | A division by zero, an argument out of range, a result too large (2147483647) |
| `74` | A parameter that does not exist, or that is only read |
| `75` | Not an expression, or one longer than 192 characters |
| `80` | Flow control from a host (without an SD card, any call) |
| `81` | A block without its beginning or its end, or a subroutine that is missing |
| `82` | Too many blocks and calls within others: `CNC_FLOW_DEPTH` (16) |
| `83` | No room for another parameter: `CNC_PARAMS` (96 with a value at once) |

A job stops there, and says where: `[MSG:Job line 12 refused: error 72]`, or `[MSG:m6.ngc line 3 refused: error 72]` in
a macro.

The precision is that of the firmware: with the 32-bit floats of most boards, about 7 digits.

Not supported: stored parameters (`#500`-`#999`), and writing the state of the machine (`#5220=2`).

## Macros

With an SD card (`with-print-job`), the calls that the program does not have are files of the folder `macros`:

| Call | File |
|------|------|
| `o<pocket> call [5]` | `macros/pocket.ngc` |
| `M98 P100 L2`, `o100 call` | `macros/100.ngc` |
| `G65 P100 A1 B2 L2` | `macros/100.ngc`, with `#1=1 #2=2` |
| `M100` to `M199`, with any words | `macros/m100.ngc`. The codes that the firmware has (`M114`, `M115`...) stay its own |
| `M6`, when the tool changes | `macros/m6.ngc`, if it is there. Otherwise, what [`$341`](#tool-setter) says: the program waits for `~` |

- A file begins at its first line, or after `o<name> sub` or `O100` when it has it. It ends at `M99`, at its
  `endsub`/`return`, or at its end.
- The words of `G65` are, as in Fanuc's, `A B C` `#1`-`#3`, `I J K` `#4`-`#6`, `D E F` `#7`-`#9`, `H` `#11`, `M`
  none, and `Q` to `Z` `#17` to `#26`. In `M100` to `M199`, also `L` `#12` and `P` `#16`.
- The macro of `M6` runs after the spindle stops, with the tool asked for in `#<_selected_tool>` and the one in
  the spindle in `#<_current_tool>`. `M6` within it is the one of the firmware (it waits for `~`). At its end the
  tool is changed, and the rest of the line runs.
- **From a host**, `G65`, `M98`, `M100`-`M199` and `M6` run them too, as a job: the `ok` of the line comes at the
  end. During another job, `error:8`.
- A macro can call others (`CNC_FLOW_DEPTH`), up to four files at once.
- A host can write them: `M28 macros/100.ngc`, the lines, `M29`. The folder is created if it is missing.

`error:20` is an `M1xx` without its file, and `error:81` the other calls.

## Cutter compensation

With `with-cutter-comp` (in the CNC profiles), the program is the contour of the part, and the center of the tool
goes at its radius:

    T1 M6
    G0 X-10 Y-10
    G41 D1 G1 X0 Y0 F600   ; on the left of the contour, with the radius of the tool 1
    Y50
    X50
    G40 G0 X70 Y70

- `G41` left, `G42` right, seen along the motion. `D` is a tool of the table (the current one without it);
  its radius is `G10 L1 P1 R3`. `G41.1 D6` and `G42.1 D6` give the **diameter** instead. In the plane selected.
- The first move is a line longer than the radius, and ends beside the first point. After `G40`, the first
  one in the plane goes from there to its target, and is a line too: leave room for both.
- An arc goes around the outer corners; the inner ones are cut where both paths meet.
- Each move waits for the next one, to know its corner. From a host, the last one runs with the next line,
  or with `G40`.
- Meanwhile `#5420`, `#<_x>` and the like are the programmed position, and the reports (`?`) that of the tool.

| `error:` | |
|---|---|
| `90` | Not with the compensation on: another `G41`/`G42`, another plane, work offset or tool, `G53`, `G28`, `G92`, a cycle, a probing. Also every move after an error, a stop or a jog in the middle of a contour, until `G40`, the end of the program or a reset: it would cut without the compensation |
| `91` | The tool does not fit: an arc smaller than it, or a move too short between two inner corners |
| `92` | The first move, or the one after `G40`, is not such a line |
| `93` | More than six commands without a move in the plane |

It looks one move ahead: a contour that comes back closer than the tool after several moves is not
detected. These four codes are printhor's, not GRBL's.

## Work offsets

- **`G54.1 P1`** and so on are more work offsets, besides `G54` to `G59.3`: 8, or as many as
  `CNC_WCS_EXTRA` says. In `G10 L2` and `L20` they come after `G59.3` (P9): `G10 L2 P10 X40` sets
  `G54.1 P1`. `P0` is always the one in effect. In a line with `G54.1`, `P` is its number: a cycle in effect
  keeps its dwell.
- **`G10 L2 P1 R30`** turns `G54` 30 degrees counter-clockwise around its origin, for a part that is not
  square with the machine. The moves, the arcs, the cycles, the probing and the jogs (`$J=`) follow it, not `G53`
  nor `G28`. `R0` takes it back.
  - It is **stored with the offset**, and the next program finds it: `$#` says `[MSG:G54 turned 30.000 degrees]`.
  - Only around Z: arcs, cycles and cutter compensation in `G18`/`G19` are refused (`error:20`) meanwhile.
  - The `WCO` of the reports changes along the moves, so that the work position of the host is right.
- **`G52 X5`** shifts the origin of every work offset, and `G52 X0` takes it back. As in LinuxCNC, it is the
  offset of `G92`: one replaces the other, `G92.1` clears both, and the end of the program does not.

They are stored in the EEPROM, but `G52` and `G92`.

## Tool setter

`$341` says what `M6` does, with the numbers of grblHAL, unless there is a macro `m6.ngc`:

| `$341` | `M6` |
|---|---|
| `0` (default) | The program waits for `~`: the tool is changed by hand |
| `3` | The same over the tool setter, and then it measures the tool |
| `4` | Nothing: the tool is another one, without waiting |

The tool setter is a switch or a plate at a fixed place, on the input of the probe (that of the Z end-stop).
**G59.3 says where it is**: `G53 G0` over it, then `G10 L20 P9 X0 Y0`, once. Its Z may stay at 0. Then, with
`$341=3` and the machine homed, `T1 M6`:

1. raises Z (5 mm below the end of its travel), goes over the tool setter and waits for `~`;
2. goes down until the contact, at most `$342` mm (50), at `$344` mm/min (200), and touches again at `$343` (25);
3. stores the length in the tool table, puts it in effect (as `G43`), and comes back in X and Y. **Z stays up.**

- Set the origin of the part in Z after the first tool is measured. The next ones cut at the same height.
- Without a contact: `ALARM:5`, and the machine has to be homed. **It goes down to that depth on whatever is
  there**: check the place and `$342` first, with a hand on the emergency stop.
- `error:29` until G59.3 is set. `T0 M6` only waits.
- By hand, or in a macro: `G38.2` down to the tool setter, and `G10 L11 P1 Z0`: as `L10`, but in G59.3
  and without `G92`, whatever work offset is in use.
- `G43.2 H2`, or with axis words, adds another length to the one in effect.

## Tapping

`G84 X10 Y10 Z-8 R2 F500` taps a right-hand thread, with the spindle on (`M3`), and `G74` a left-hand one, with
`M4`. `F` is the speed times the pitch: 500 for 500 rpm and 1 mm.

At the bottom the spindle stops, waits (`P`, in seconds) and comes back, and the tap goes out at the same feed
rate. The turns of the spindle are not measured: it needs a **floating tap holder**, and a `SPINDLE_RAMP_MS` like
that of the spindle, as Z waits while it changes its direction.

- In the hole the overrides are at 100 %, and `!` and the safety door wait until the tap is out. **The door does
  not stop the spindle meanwhile.** Ctrl-X, `M112` and the emergency stop do not wait: the tap stays in the
  part.
- `error:20` without a spindle that turns both ways: the laser mode (`$32=1`), or a board without the output of
  the direction (only the Nucleo with the CNC shield has it). Also with `Q`.
- `error:94` (of printhor) with the spindle stopped, or turning the other way round.

## Boring

`G88 X10 Y10 Z-8 R2 P0.5 F100` feeds down, waits (`P`, in seconds, optional), stops the spindle and **waits for
`~`**. Then the tool goes out as a rapid, with the spindle stopped, and the spindle turns again. The machine
can not be jogged while it waits.

`G87 X10 Y10 Z-20 R2 I-3 K-15 F100` bores from below, with a tool whose edge sticks out to one side:

1. over the hole, at `R`, the spindle stops, and the program waits for `~`: **turn the tool by hand until its edge
   points away from the shift** (`I`, `J`; here, towards +X);
2. it goes `I`, `J` aside, down to `Z` as a rapid, and back to the center;
3. the spindle starts, and it bores up to `K` and back down to `Z`;
4. the spindle stops and waits for `~` again: the same turn by hand. It goes aside, up and out, and back to the center.

- No spindle here stops at a known angle, so both turns are by hand: **a wrong one breaks the tool or the part.** So
  does a `Z` that leaves no room below, or an `I`, `J` shorter than the edge. Try it in the air first.
- `I`, `J` and `K` stay for the next holes. `K` is a height of the program (with `G91`, from `Z`). Only in `G17`.
- Under the part, the safety door stops everything but does not raise Z, and `~` goes on. **After a stop
  (Ctrl-X, an alarm) the tool is still under the part**: take it out by hand. `$H` would raise it through the part.
- `error:94` with the spindle stopped.

## Inputs and outputs

| Code | What it does |
|---|---|
| `M62 P0` / `M63 P0` | Turns the output on / off between the move before it and the next one, without stopping |
| `M64 P0` / `M65 P0` | The same, at once |
| `M67 E0 Q40` / `M68 E0 Q40` | Its power, in percent, between the moves / at once |
| `M66 P0 L3 Q5` | Waits for an input: at most 5 s |

- **The outputs are those of the fans**: `P0` or `E0` is that of `M106` (`with-fan-layer`), and `1` that of `M106 P1`
  (`with-fan-extra-1`). The CNC profiles do not have them on the boards: add the features to the build. They are PWM outputs of 12 V or 24 V on the printer boards, and a logic signal
  on the Nucleo: see the README of the board. In the same line as a move, they change before it.
- **They keep their state** at the end of the program, in a stop, an alarm and the safety door, so that a clamp
  does not let the part go. Never use one for what must turn off in an emergency.
- **The inputs are the control inputs**, from `P0`, the first one. With `CONTROL_INPUT_<n>_ROLE=0` an input does
  nothing else: by default the three have another role, and the first is the safety door.
- `L0` only reads it, `L1` waits until it turns on, `L2` off, `L3` while it is off, `L4` while it is on. Without `L0`,
  `Q` (seconds) is needed. Then `#5399` is `1` or `0`, or `-1` when the time is over: the program goes on, so check it.
- The motion ends before an `M66`. A stop ends the wait.
- `error:39` for an input or an output that the machine has not. There are no analog inputs (`M66 E`).

## Line numbers

The `N` numbers go as they please (`N10`, `N20`...): only a host of the RepRap dialect numbers its lines one by
one, and is asked for the missing ones. `Ln:` in the status report is the one of the block that runs.

## Probing

`G38.2` and `G38.3` move until the probe input is active, `G38.4` and `G38.5` until it is released. The
input is the one of the Z end-stop, whatever the axis that moves: wire the touch plate or the 3D probe
there. It is read at every step, and the machine stops in the step where it changed.

- `[PRB:x,y,z:1]` reports where, in machine coordinates (`:0`, no contact). `$#` repeats it.
- `F` is limited to the homing speed: the move starts and stops in a step.
- Without a contact, `G38.2` and `G38.4` halt the machine (`ALARM:5`), as the lines after them would work
  from a wrong origin. `G38.3` and `G38.5` go on. An input already active (or released) at the start
  halts in the four (`ALARM:4`).
- Unlike GRBL, the alarm loses the position: `$X`, then `$H`. So does a stop during the move.
- A BLTouch is deployed by hand: `M401`, `G38.2`, `M402`.
- The bed mesh is not applied during the move.

A tool length or a work origin, with a plate 12 mm thick: `G38.2 Z-20 F60`, then `G10 L20 P1 Z12`.

## Control inputs

Buttons and switches to GND. What each one does is set at build time, `CONTROL_INPUT_<n>_ROLE`:

| Role | | Report |
|------|---|--------|
| `0` | Not used | |
| `1` | Reset, as Ctrl-X | `Pn:R` |
| `2` | Emergency stop: `ALARM:10`, the motors off. `$X` is refused while it is pressed, and then a homing is needed | `Pn:E` |
| `3` | Feed hold, as `!` | `Pn:H` |
| `4` | Safety door (below) | `Pn:D` |
| `5` | Cycle start, as `~` | `Pn:S` |

| Board | Input 1 (door) | Input 2 (reset) | Input 3 (start) |
|-------|----------------|-----------------|-----------------|
| Nucleo + CNC shield | `Hold` (A1, PA1) | `Abort` (A0, PA0) | `Resume` (A2, PA4), not with `with-ps-on` |
| MKS Robin Nano V3.1 | MT_DET1 (PA4) | MT_DET2 (PE6) | |
| SKR Mini E3 V3, SKR Pico, without an extruder | E0-STOP (PC15, GPIO16) | | |
| The others | | | |

In brackets, the roles by default. `CONTROL_INPUT_<n>_INVERTED=true` for a switch closed at rest: a cut wire
counts as pressed. Prefer it for the door and the emergency stop, but not with the input unwired: it would
always be active. An input is read every 5 ms and acts at its second equal reading.

An emergency stop by software is no safety function: cut the power of the motors and of the spindle by
hardware too.

## Spindle

With `$32=0` (refused with `error:8` while it is on):

- `M3` turns it clockwise and `M4` counter-clockwise, at the same speed all along. On a board without the
  direction output `M4` is refused (`error:20`): it would turn the wrong way.
- The motion waits while it changes its speed: `SPINDLE_RAMP_MS` (4 s) from a standstill to `$30`, its share
  for a smaller change, nothing when the speed stays the same. From `M3` to `M4` it stops first. `0` turns the
  waits off: add your own `G4`. An override of the speed does not wait.
- `SPINDLE_SPEED_AT_25_PERCENT`, `_50_` and `_75_`: the speed measured at those points of the PWM, in
  thousandths of the highest one, for a spindle that is not linear (`250`, `500`, `750`).
- The power has a resolution of 0.1 %, also for a laser.

| Board | Enable (high: on) | Direction (high: counter-clockwise) |
|-------|-------------------|-------------------------------------|
| Nucleo + CNC shield | `SpnEn` (D12, PA6) | `SpnDir` (D13, PA5) |
| The others | | |

The outputs are 3.3 V logic levels, low while the board starts. The enable is on with a laser too.

### Spindle with an inverter (VFD)

`with-spindle-vfd` drives the inverter of the spindle over RS-485: with Modbus RTU, or with the protocol of the
Huanyang ones (`VFD_PROTOCOL=1`). It takes the serial port 2, which is not for a host then: a TFT there needs
another port. **Nothing of this has run with a real inverter yet**: the tests use a simulated one.

- **Wiring**: a 3.3 V RS-485 transceiver on TX and RX of the serial port 2 that turns its direction by itself
  and does not give back what is sent. The README of each board gives its pins; not on the SKR Pico nor the
  Nucleo boards, which do not have that port.
- **Speed of the port**: `SERIAL_PORT2_BAUD_RATE`, that of the inverter (38400 at most, or it does not build),
  8 bits, no parity, 1 stop bit.
- **Commands**: `M3`, `M4` and `M5` stop the motion and are answered once the spindle turns at its speed, read
  from the inverter; so do the door when it closes and the tapping. An override does not wait. `SPINDLE_RAMP_MS`
  is not used, `M4` and `G84` do not need the direction output, and `FS:` in `?` gives the measured speed.
- **A laser too**: `$32=1` drives the PWM output as always, with the inverter stopped; `$32=0` the inverter, with
  the PWM output off.
- **Faults**: `ALARM:14` when the inverter does not answer with the spindle on, when the spindle does not reach its
  speed in `VFD_SPEED_TIMEOUT_MS` (15 s: more than its ramp), or when it loses it for a second.

> **Without its cable the inverter can not be told to stop.** Set in it the stop on a loss of communication,
> and wire the emergency stop to its power or to its own input. This is not a certified safety function.

| Inverter | Set in the firmware | Set in the inverter |
|----------|---------------------|---------------------|
| Delta (VFD-B; MS300 is alike) | The defaults | Command and frequency from RS-485, address 1, RTU 8N1 |
| Huanyang | `VFD_PROTOCOL=1` | PD001 = 2, PD002 = 2, PD163 = 1, PD164 = 1 (9600), PD165 = 3 |
| Another one with Modbus | `VFD_COMMAND_REGISTER`, `VFD_FREQUENCY_REGISTER`, `VFD_OUTPUT_REGISTER`, `VFD_RUN_FORWARD`, `VFD_RUN_REVERSE`, `VFD_STOP`, `VFD_UNITS_PER_HZ`, in decimal, from its manual | |

All of them need `VFD_MAX_HZ`: the frequency (400) at the speed of `$30`. `VFD_ADDRESS` is 1.

## Safety door

The input of the door or the byte `0x84` hold
the motion, turn the laser/spindle and the coolant off and, with a spindle (`$32=0`) and Z homed, raise Z
by `PARKING_LIFT_MM` (0 by default: no parking).

- `?` gives `<Door:2` while it stops and parks, `<Door:1` with the door open, `<Door:0` once closed and
  `<Door:3` while it comes back, and `Pn:D` while the input is open.
- `~` goes on, only with the door closed: the spindle first (`SAFETY_DOOR_SPINDLE_DELAY_MS`, 4 s), then
  Z back down, the coolant (`SAFETY_DOOR_COOLANT_DELAY_MS`, 1 s) and the motion. A laser comes back with
  the motion.
- The position reported is the one the motion goes on from, not the parked one.
- In a homing or a probing the machine halts (the alarm). A jog is cancelled.
- A stop (Ctrl-X, `M410`) while Z is raised loses the position: `$H`.

- While a hole is tapped, it waits until the tap is out (see [Tapping](#tapping)).

It is no certified safety function: cut the power of the spindle by hardware too.

## What to know

- `$32=1` (the default, `LASER_MODE`) drives a **laser**: off during the rapids. For a **spindle** set
  `$32=0` (see [Spindle](#spindle)): it keeps turning in the rapids.
- A target beyond the travel is refused (`error:15`) once homed, not clipped. Only the end of an arc is
  checked. Z has its lower limit too, except with a probe (`with-probe`: Z0 is then the bed). Z0 is
  at the bottom here: a program that lifts the tool with `G53 G0 Z-5` (Carbide Create, for machines with Z0
  at the top) is refused, or without that limit goes down.
- Ctrl-X stops the motion and the tool and resets the modes. The position is kept, unlike GRBL. During a
  print job or a homing it halts the machine (`$X` or `M999` to go on). `0x85` cancels the jogs.
- `$21=1` (off by default) turns on the hard limits of X and Y: an end-stop pressed during a motion halts
  the machine (`ALARM:1`), except within 2 mm of where the homing finds it (`HARD_LIMIT_MARGIN_MM`). The
  switches are read every millisecond, and the steps already queued are dropped, as in any halt (`M112`, the
  emergency stop): the motors stop at once, without a ramp, and a homing is needed.
- Z is no hard limit unless the build says so (`HARD_LIMIT_Z`), as its input is also the probe's: only
  for a switch, not with a touch plate that the tool may press out of a `G38.x`. Never with `with-probe`.
- A print job stops at the first line it can not run.
- Not supported yet: rigid tapping (`G33.1`), and what the
  [section of the parameters](#parameters-expressions-and-subroutines) lists.

## How it is checked

- `printhor/assets/cam` has a program in the style of each of these posts: Fusion (grbl, Fanuc, LinuxCNC),
  Mach3, FreeCAD, Estlcam, Vectric, Carbide Create, Kiri:Moto, LightBurn and SheetCAM. They are written for the
  tests, not the output of those tools. The unit tests run them whole.
- `CAM_PROGRAMS=<directory> cargo test --bin printhor programs_given -- --nocapture` runs any other programs
  and lists the lines refused.
- `LINUXCNC=<its source tree> cargo test --bin printhor as_linuxcnc -- --nocapture` compares the moves with
  the ones LinuxCNC expects in the tests of its interpreter.
- `node hwi-boards/printhor-hwi_wasm/js/host-session.mjs <printhor.wasm> [--check] <program>...` is a session of
  a GRBL host against the browser simulator: it streams the programs counting characters, with status queries.
