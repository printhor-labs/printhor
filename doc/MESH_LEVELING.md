<p align="center">
  <img src="logo/printhor-logo.svg" alt="Printhor" width="400" />
</p>

# Mesh bed leveling

A bed is never perfectly flat nor perfectly square to the gantry: a tilt of a few tenths of a
millimeter across the bed, or a warp in the middle of it, is enough to ruin a first layer of 0.2 mm.
The mesh bed leveling measures the bed with the probe on a grid of points and adds its height under
the nozzle to every move, so that the first layer is at the same distance from the bed everywhere.

In printhor it is the `with-mesh-leveling` cargo feature (it brings `with-probe` and `with-z-axis`,
and needs a Cartesian or Core-XY machine), the `G29` G-code that probes the mesh and `M420` that
applies it, as Marlin's bilinear leveling (`AUTO_BED_LEVELING_BILINEAR`). It is on by default in the
FDM profiles of the boards (`<board>_fdm`) and, in Printhor Studio, on the FDM printers, the CNC
machines and the lasers of every board with a probe (not where the probe shares its pin with the
laser: the MKS Robin Nano). Until `G29` probes a mesh (or `M501` restores a stored one), the moves
are not changed. `debug-mesh-leveling` reports every measurement to the host (section 3).

## 1. Using it

```gcode
G28            ; home: Z0 is where the probe triggers at the probe point
G29            ; probe the grid, apply the mesh and report it
M500           ; keep it (EEPROM): it survives the reboot, applied or not as it was
```

Then, in the start G-code of the slicer, either probe a new mesh before every print (`G28` + `G29`,
a minute or two with a 3×3 grid) or apply the stored one (`G28` + `M420 S1`). `M420 S1` fails
(`echo:?Bed leveling needs a mesh`) when there is none: a print does not start on an unleveled bed
by mistake.

| Command | Effect |
|---|---|
| `G29` | Probes the grid (rows from the front, serpentine), each point as `G30` does (`Bed X: Y: Z:`, the travel between the points at the default travel speed), then applies it, parks the head at the start of the X/Y travel (as `G28`) and reports it as `M420 V`. Needs the machine homed. A probing that fails leaves no mesh |
| `M420 S1` / `S0` | Applies the mesh / not. The motors do not move: the logical Z (`M114`) changes instead |
| `M420 Z<h>` | The fade height (mm): the correction fades out up to it. `Z0`: it never fades |
| `M420 V` | Reports the mesh: the probed area (`echo:Mesh X:min..max Y:min..max`), the lines of the grid (`echo:Mesh columns X:<x>...`, `echo:Mesh rows Y:<y>...`), the probe point (`echo:Mesh probe point X: Y:`) and the grid (`Bilinear Leveling Grid:`, the rows from the front, the corrections with three decimals: `+0.000` at the probe point) |
| `M500` / `M501` | Store / restore the mesh (its grid, its probe point and the heights as measured), its state and the fade height |
| `M502` | No mesh (the defaults), not applied |
| `M503` | `M420 S<0/1> Z<fade>` |

The state is reported after every `M420` (`echo:Bed Leveling ON`/`OFF`, `echo:Fade Height`).
`M115` reports the capabilities `AUTOLEVEL` and `LEVELING_DATA`.

### Build-time parameters

| Parameter | Default | |
|---|---|---|
| `MESH_LEVELING_POINTS_X`, `MESH_LEVELING_POINTS_Y` | 3, 3 | The points of the grid along each axis (2 to 15). Each point takes 4 bytes of RAM and of EEPROM |
| `MESH_LEVELING_INSET_MM` | 10 | The margin of the probed area to the edges of the bed (the world size box) |
| `MESH_LEVELING_FADE_HEIGHT_MM` | 10 | The default fade height (`M420 Z`) |

### The grid

**The probe point is always a point of the grid.** The probe point is where the probe touched the
bed when the homing found Z0: the Z probe point (`DEFAULT_Z_PROBE_POINT_FU`, or the center of the
travel), or as near as the nozzle could take the probe. `G29` probes it again as one more point of
the grid, and the correction is relative to the height it reads there (section 2): exactly zero at
the probe point, as the homing left it.

**The area** is the bed within the margin where the probe can go, each side as far as it can (as
Marlin's bilinear `G29`). The bed is the world size box (`DEFAULT_WORLD_SIZE_FU`) around the world
center (`DEFAULT_WORLD_CENTER_FU`, the middle of the bed: printhor-studio sets it so); on an FDM,
from X0 Y0 when the offset to origin (`DEFAULT_WORLD_ORIGIN_WU`) puts the corner of the bed there.
With a probe offset (`M851 X Y`), the nozzle must reach the point minus the offset within the travel,
which limits the side the probe can not get to. The travel itself is not the bed: it reaches the
end-stops, which may be off the bed (an offset to origin of −18 mm puts the end-stop 18 mm before
X0). A probe point within the margin extends the area up to it.

**The points** are evenly spaced over the area, but the one nearest to the probe point, which is moved
onto it: the cells next to it are up to half a spacing longer or shorter (the grid is rectilinear:
the X of its columns and the Y of its rows, each set on its own). On an odd grid whose middle is the
probe point nothing moves.

For instance, a P3Steel (220 × 220 bed, the end-stops at X −18.2 Y −21, the probe at X +33 Y −4 of
the nozzle, the probe point at 110, 110) is probed on the columns X 14.8, 110, 210 (the probe
reaches 14.8 on the left; the middle one, 112.4, moved onto 110) and the rows Y 10, 110, 195 (it
reaches 195 at the back; 102.5 moved onto 110). A Sapphire Pro (235 × 235, the probe at X −30 Y −10,
the probe point at 82, 112) on X 10, 82, 205 and Y 10, 112, 225: centered on the world center
instead, its probe point would not be one of its points and its grid would leave 51 mm of the bed
out. Outside the probed area, the height of the nearest edge applies. A probe that can not reach the
bed, or the probe point out of its reach, leaves no grid (`?Mesh area out of reach`). A 3×3 grid is
enough for a tilted bed (a plane is exact with 2×2); a warped bed (a bowl, a twist) needs 5×5 or
more.

## 2. How it works

### The heights

Each point is probed as `G30` does: its height (`real`) is the one of the bed above the plane the
homing found (where the probe triggered at the probe point). The probe offset `M851 Z` is not part
of it: it only moves the plane, the same for every point. The mesh keeps the heights as measured.

The mesh is not applied while probing (`G29`, `G30`), as Marlin: the probe measures the bed, not
what is left after the leveling.

### The correction

Between the points of the grid, the height of the bed $h(x, y)$ is bilinear: in the cell
$[x_i, x_{i+1}] \times [y_j, y_{j+1}]$, with $u = (x - x_i)/(x_{i+1} - x_i)$ and
$v = (y - y_j)/(y_{j+1} - y_j)$,

$$
h = (1-u)(1-v)\,h_{i,j} + u(1-v)\,h_{i+1,j} + (1-u)v\,h_{i,j+1} + uv\,h_{i+1,j+1}
$$

Outside the probed area, the height of the nearest edge (Klipper's behaviour: Marlin extrapolates,
which may go far off near the corners of the bed).

The correction is the height **relative to the probe point** $P$, where the homing found Z0, as
Klipper's `zero_reference_position`: $m(x, y) = h(x, y) - h(P)$, zero at $P$ whatever the probe read
there in `G29`. The homing read 0 there; `G29` reads it again, and the difference (the repeatability
of the probe, the bed heated or the frame warmed up since the homing) would otherwise shift Z0 all
over the bed. Home after the bed is at its temperature: the mesh is the shape of the bed, the homing
its height.

It fades out with the height, as Marlin's `ENABLE_LEVELING_FADE_HEIGHT`, so that the part ends
flat however tilted the bed: with a fade height $H$,

$$
z_{motors} = z + m(x, y)\,\max\!\left(0,\ 1 - \frac{z}{H}\right)
$$

### Where it lives: the projection to the motors

A position goes from the world (the G-code coordinates) to the motors in two stages, and back in
the inverse ones (`motion_control::world_to_space`, `space_to_world`):

```
            leveling (bed_mesh::level)            kinematics (project_to_space)
logical  ───────────────────────────────▶  physical  ───────────────────────────▶  motors
 world   ◀───────────────────────────────    world   ◀───────────────────────────  (space)
            bed_mesh::unlevel                         project_to_world
```

The leveling is the first stage of the projection to the motors (the correction added to the Z of
the logical position: where the tool is in the frame) and the last one of its inverse (the position
of the motors after a homing, a probing, a stop, back to the logical one). Without
`with-mesh-leveling` it is not built: the projection is the kinematics alone, the same code as
before. A direction or a displacement is projected by the kinematics alone (the leveling is not
linear). So:

* The logical position (the G-code coordinates, `M114`) is the leveled one: `G1 Z0.2` is 0.2 mm
  above the bed wherever it is, and the relative moves, the soft end-stops and the reports see a
  flat bed.
* Applying the mesh or not (`M420 S`, `G29`, `M501`, `M502`, the fade height) does not move the
  motors: once the queued moves are done, the current and the planned positions are projected back
  from their motors with the new mesh (their logical Z follows the new correction).
* The homing keeps the state of the leveling (as Marlin's `RESTORE_LEVELING_AFTER_G28`): it starts
  from where the motors are and ends at the logical position of its end.

The inverse projection solves $z$ from $z_{motors}$: below $H$ the correction is linear in $z$, so
$z = (z_{motors} - m)/(1 - m/H)$ there; from $H$ up there is nothing to correct ($z = z_{motors}$,
both pieces meet at $H$). Without a fade, $z = z_{motors} - m$.

### Splitting the moves

A move is a straight line in the motors: its Z correction goes linearly from one end to the other.
On a tilted bed (a plane) that is exact; on a warped bed the line would leave the mesh in the
middle of a cell. The moves are split where they cross the lines of the grid, but only as much as
needed: the crossings are merged greedily while the line between two of them stays within 0.01 mm
(1/20 of a 0.2 mm layer) of the mesh at every crossing and at the middle of every cell in between.
A flat or tilted bed needs no split at all; a bowl splits the long moves in a few pieces.

The pieces are planned as one move (the extrusion shared by their length), chained by the
look-ahead as any other moves. With the mesh applied, the moves of a host are planned on the motion
core (SKR Pico), as the arcs.

### The cost

Without `with-mesh-leveling` nothing of it is built: the projection is the kinematics (an inline
function that only calls it), `G29` is accepted without effect and `M420` is not known; the
settings image has no mesh. With it, each projection of a position reads the mesh in a critical
section (a bilinear interpolation: two searches among the lines of the grid, a few products), and a
move is split only where the bed is not a plane. `debug-mesh-leveling` adds only the reports, built
in a line buffer of 160 bytes while they are written.

## 3. The report to the host: `debug-mesh-leveling`

With the `debug-mesh-leveling` feature (it brings `with-mesh-leveling`), `G29`, `G30` and `M420 V`
report the measurements to the host, the channel of `M118` (`HOST_CHANNEL`: USB on the SKR Mini E3),
in `echo:MESH` lines, the values in mm with four decimals. Every measure says what it is:

* `real:` the height of the bed as the probe measured it (above the plane of the homing; the mesh is
  never applied while probing).
* Where a correction applies, both values: `correction:` (what the mesh adds to the motors there at
  Z0, relative to the probe point) and `corrected:` (`real − correction`: what is left, the bed under
  the leveled nozzle at Z0, ideally 0).

```
echo:MESH G29 grid:3x3 probe-point:i1 j1 X:110.0000 Y:110.0000 probe-offset:X33.0000 Y-4.0000
echo:MESH probe i:0 j:0 X:14.8000 Y:10.0000 real:-0.0959
...                                      (each point as it is probed: real)
echo:MESH point i:0 j:0 X:14.8000 Y:10.0000 real:-0.0959 correction:-0.1034 corrected:+0.0075
...                                      (the mesh: every point with its correction)
echo:MESH G30 X:60.0000 Y:60.0000 real:-0.0591 correction:-0.0605 corrected:+0.0014
```

* `G29`: the grid (columns × rows), its probe point (the column `i` and the row `j`, and its X, Y:
  the one of the homing) and the probe offset; then a `probe` line per point as it is probed, with
  the X, Y where the probe was (the nozzle plus the offset: the point of the grid); then a `point`
  line per point of the mesh, with its correction. The `corrected:` of the points is the height the
  probe point read in `G29` (the same on every point): how much the bed moved since the homing.
* `G30`: where it probed and `real:`; with the mesh applied, also its `correction:` there and
  `corrected:`. A `G30` between the points of the grid checks the mesh: its `corrected:` is what the
  first layer would miss there.
* `M420 V`: the stored mesh (a header `M420 grid:...` and its `point` lines), also after `M501`.

### Feeding the unit tests

The unit tests of `bed_mesh.rs` (section 4) take the measurements of a real bed:

1. Build with `debug-mesh-leveling`, home and probe: `G28`, `G29`; then, with the mesh applied, a few
   `G30 X Y` between the points of the grid.
2. Copy the log of the host (the other lines are ignored) into the `CAPTURE` constant of the test
   `a_measured_bed_from_the_debug_report` (`parse::<3, 3>`: the columns and the rows of the grid).
3. Run it:

   ```shell
   cargo test --bin printhor --no-default-features --features native,cartessian-fdm,with-mesh-leveling bed_mesh -- --nocapture --test-threads=1
   ```

   It rebuilds the mesh from the `real` heights, checks that its corrections are the ones the
   firmware reported, that the probe point is not corrected, and prints, for every `G30`, what it
   measured, what the mesh predicts and how far it missed (within `CAPTURE_TOLERANCE_MM`, 0.05 mm).

The tests of the tilted beds (`a_bed_tilted_along_x`, `a_bed_tilted_along_x_and_y`) are tables: the
heights of the grid (`real`, as the report gives them) and, for a nozzle at `X Y Z`, the Z of the
motors. Change the heights for the ones of your bed to see where the nozzle goes.

## 4. Verification

* Unit tests (`bed_mesh.rs`): the grid (the probe point always a point of it, every point within
  the reach of the probe, the area the bed within its margin where the probe reaches, for several
  machines, end-stops and offsets); the correction zero at the probe point and relative to it
  elsewhere; a plane interpolated exactly (also on a grid whose cells differ) and held outside the
  grid; the fade and its inverse; tilted beds as tables of the motors; a capture of the debug report;
  an invalid mesh never applied; the persistence; the splitting of a warped bed.
* Integration scenario `T45` (native simulator, `with-mesh-leveling`): the simulator has a tilted bed
  under the probe; `G29` measures it (each height within 0.01 mm of the surface), the probe point is
  a point of the grid with no correction, the nozzle follows the bed at a logical `Z0.3` at the
  corners, half the correction at half the fade height and none above it, `M420 S0` leaves the
  motors where they are, `M500`/`M502`/`M501` and `G30` with the mesh applied. With
  `debug-mesh-leveling` (the Core-XY run of `run_all_tests.sh`), its report: a `probe` and a `point`
  line per point, every correction relative to the probe point.
* `T45b`: the probe beside the nozzle, on either side, over a tilted and twisted bed: with the mesh
  applied the nozzle at Z0 touches the bed alike at the probe point, the corners of the probed area
  and the tramming corners.

The settings image of the mesh changed with the grid of its own lines (the extended layout bit
`LAYOUT_EXT_MESH_GRID`): an image stored by an older firmware with the mesh is not restored (the
defaults are kept, `M500` again after `M502`).
