# Z anti-aliasing

A gentle slope printed in flat layers is a flight of steps, each as high as a layer. With Z
anti-aliasing the slicer moves the nozzle up and down *while it extrudes*, by at most half a layer, so
that the beads nobody covers lie on the surface of the part [1]. Slicerin writes such programs with
`layer_shape = antialiased`.

The program is ordinary G-code: `G1 X.. Y.. Z.. E..`, short moves whose Z changes a little. Any build
with a Z axis runs it. The `with-z-antialiasing` cargo feature (off by default; without it no code is
added) makes Z follow the surface at print speed. It requires `with-motion-chaining` and `with-z-axis`.

## 1. The velocity jump of Z: `M205 Z`

A junction is limited by the angle of the corner and by the largest jump of the velocity vector,
`M205 X` (5 units/s by default). Along a surface the path turns by a few degrees only, so nearly all of
that jump may fall on Z, usually a lead screw that starts at once at far less than X and Y: a slope of
15° that begins at 27 mm/s asks the Z motor for 7 mm/s at once, and it may lose steps.

With the feature, each junction also keeps

$$|\Delta v_z| = v \, |u_{z,2} - u_{z,1}| \le \Delta v_{z,max}$$

where $u_1$, $u_2$ are the unit vectors of both moves and $\Delta v_{z,max}$ is `M205 Z<units/s>`
(`DEFAULT_CORNER_SPEED_CHANGE_Z_PS`, 2 by default; `0`: only the limit of the corner). It never raises
the speed of a junction. In `M503`, stored by `M500` and reset by `M502`.

If Z loses steps or the slopes show marks, lower it. If the print slows down on slopes, raise it, or
raise the maximum speed and acceleration of Z (`M203 Z`, `M201 Z`), which limit the moves themselves.

## 2. Z in time with the shaped axes

[Input shaping](INPUT_SHAPING.md) delays X and Y by the time centroid of the shaper (about 10 ms with
the defaults). Without the feature Z is not delayed: it is where the head *will* be. At 50 mm/s and on
a slope of 15° that is 0.13 mm, up in one direction and down in the other, so the lines of a top layer
that go to and fro become ridges: more than what anti-aliasing removes.

With the feature Z goes through a shaper of one impulse, a pure delay by the mean of both centroids:
it keeps its motion and is not shaped. It is as step-exact as the shaped axes, and ends at the
commanded step at the stops. With different shapers for X and Y the delay is only exact between both.

The extruder is not delayed: it still leads the head by the same time, as without the feature.

## 3. Settings of the machine

* Micro-steps and leads: the changes of Z are of hundredths of a millimetre. A Z axis of 400 steps/mm
  moves by 0.0025 mm.
* Backlash of Z: it goes to and fro within a layer, unlike in a flat print. Without a preload (the
  weight of the gantry, an anti-backlash nut) the slopes down are too high. There is no compensation
  in the firmware (`M425`).
* The mesh of the bed (`M420`) is added to these moves as to any other.

## 4. Tests

`z_speed_factor` (the junctions), `z_is_in_time_with_the_shaped_axes` (with the four shapers, Z stays
within 1.25 steps of the slope under the shaped X at constant speed; without the delay it is more than
20 steps off) and `M205 Z` in the integration test. Nothing has been printed with it yet.

## References

1. H.-C. Song, N. Ray, D. Sokolov, S. Lefebvre (2017), "Anti-aliasing for fused filament deposition",
   Computer-Aided Design 89, 25-34, https://doi.org/10.1016/j.cad.2017.04.001.
