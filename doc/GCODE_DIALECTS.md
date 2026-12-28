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

## Codes of the RS274NGC dialect

- **Motion**: `G0`, `G1`, `G2`/`G3` (`with-arcs`), `G80`, and the cycles `G73`, `G81`, `G82`, `G83`,
  `G85`, `G86`, `G89` (`R`, `Q`, `P`, `L`; `G98`/`G99`).
- **Probing**: `G38.2`-`G38.5` (see below).
- **Modes**: `G17`-`G19`, `G20`/`G21`, `G90`/`G91`, `G90.1`/`G91.1`, `G93`/`G94`, `G61`/`G64`, `G40`.
- **Frames**: `G53`, `G54`-`G59.3`, `G10 L1`/`L2`/`L10`/`L20`, `G92`-`G92.3`, `G43`, `G43.1`, `G49`,
  `G28`, `G28.1`, `G30`, `G30.1`.
- **Program**: `G4`, `M0`-`M9`, `M30`, `F`, `S`, `T`, `N`, `O<number>`, `/`, `%` (in a file).

With an EEPROM, the work offsets, the stored positions, the tool table and `$21` and `$30`-`$32` are stored when
they change, as GRBL does.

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

## What to know

- `$32=1` (the default, `LASER_MODE`) drives a **laser**: off during the rapids. For a **spindle** set
  `$32=0`: it keeps turning in the rapids. There is no direction output: `M4` turns as `M3`.
- The power has a resolution of 1%.
- A target beyond the travel is refused (`error:15`) once homed, not clipped. Only the end of an arc is
  checked, and Z has no lower limit.
- Ctrl-X stops the motion and the tool and resets the modes. The position is kept, unlike GRBL. During a
  print job or a homing it halts the machine (`$X` or `M999` to go on). `0x85` cancels the jogs.
- `$21=1` (off by default) turns on the hard limits of X and Y: an end-stop pressed during a motion halts
  the machine (`ALARM:1`), except within 2 mm of where the homing finds it. Not Z: its input is the probe.
  The switches are read every millisecond.
- A print job stops at the first line it can not run.
- Not supported yet: overrides, cutter
  compensation (`G41`/`G42`), tapping (`G84`), parameters and expressions (`#1`, `[...]`), macros.
