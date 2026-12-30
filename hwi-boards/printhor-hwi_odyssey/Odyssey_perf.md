<p align="center">
  <img src="../../doc/logo/printhor-logo.svg" alt="Printhor" width="400" />
</p>

# ODYSSEY-STM32MP135D — step generation performance

Measured on the board (STM32MP135D: a Cortex-A7 at 1 GHz, bare metal) on 2026-12-29, with a logic analyzer on the
STEP and DIR pins of X, Y and Z. No motor drivers, motors, heaters nor thermistors connected.

- [Recommendation](#recommendation): **the step engine at 200 kHz, sampling at 250 Hz**, the defaults of the board.
- [Step generation modes](#step-generation-modes): the step engine against the step ticker.
- [Measurements](#measurements): the CPU, the regularity of the steps, the start of the moves.

## Recommendation

For the frame of the defaults, a P3Steel (80 steps/mm on X and Y, 3000 mm/s², 40000 mm/s³):

| Profile | Step clock `STEP_PLANNER_CLOCK_FREQUENCY` | Sampling `MOTION_PLANNER_MICRO_SEGMENT_FREQUENCY` | Max feed rate¹ | Speed a move starts at² |
|---|---|---|---|---|
| **Default** | **200 kHz** | **250 Hz** | 2500 mm/s | 6.25 mm/s |
| Stiffer frame, high jerk | 200 kHz | 500 Hz | 2500 mm/s | 12.5 mm/s |
| Lowest CPU | 100 kHz | 250 Hz | 1250 mm/s | 6.25 mm/s |

¹ One step per tick and motor, at 80 steps/mm.
² `2 × sampling / steps per mm`: the speed every move starts and stops at, and the slowest it can go.

**Why 200 kHz:**

- The step engine places the steps within the tick, so a faster clock hardly makes them more regular: the steps of
  a single motor are as regular at 100 kHz. With two motors they are within 0.08-0.13 µs, against 0.17-0.21 µs at
  100 kHz.
- It reaches 200000 steps/s per motor. At 100 kHz a motor stops at 100000: the planner caps the move there.
- 250 kHz is the ceiling with pulses of 2 µs: 2 µs high and 2 µs low fill the tick, with no margin left. It
  measured no better than 200 kHz.

**Why 250 Hz:**

- A move starts at half the speed than with 500 Hz: 6.3 against 12.5 mm/s, measured. That jump is taken without a
  ramp. 6.25 mm/s is below the corner speed change of the frame (7 mm/s), 12.5 is not.
- It follows the profile as closely as 500 Hz: the acceleration and the jerk measured on the pins are the same
  within 2 % (see [Start of the moves](#start-of-the-moves)).
- The step queue lasts 16 ms, twice as long.
- The CPU does not decide: 250, 500 and 1000 Hz take the same.

500 Hz pays off with a jerk well above 50000 mm/s³: in the host tests of the
[MKS Robin Nano](../printhor-hwi_mks_robin_nano/MKS_perf.md#profile-tracking-sampling), 250 Hz follows the profile
exactly up to there, and is 1.7 % of a step period off at 500000 mm/s³. More steps per mm lower the starting speed
too.

## Step generation modes

| | Step engine (`step-engine-dma`, the default) | Step ticker |
|---|---|---|
| What writes the STEP pins | TIM8 and DMA2, into the `BSRR` of the ports D, E and F. The CPU prepares the entries ahead, in the interrupt of TIM8 | The CPU, in the interrupt of TIM5, at each tick |
| When a step happens | At its time within the tick | On the tick grid |
| Step mode | A pulse of 2 µs per step, for every driver. With `with-trinamic`, an edge per step | **An edge per step, always** |
| CPU | Per step | Per tick |

**The step ticker is only for the TMC2209 over UART** (`with-trinamic`, which sets their `dedge`). A driver that
steps on the rising edge only takes half of its steps: half of the distance. Measured: 800 pulses for a move of
1600 steps.

## Measurements

### Setup

- Firmware 0.2.0, CNC profile, `release`, `-C target-cpu=cortex-a7`, with `motion-metrics`. Loaded into the DDR.
- The motion of the P3Steel. The moves at a constant speed raise the limits, and take 400 steps/mm on X and Y:
  80 mm/s are 32000 steps/s.
- The logic analyzer samples at 24 MHz: 0.04 µs. It is the resolution of every time here.
- During each move the host sends `M105` every 20 ms, over the USB.

### Steps at a constant speed

**Every move had the exact count of steps on the pins**, in every combination, and the step engine never ran dry
(0 underruns). The peak to peak variation of the period of the X steps, over 300 steps:

| Steps/s per motor | Engine 100 kHz | **Engine 200 kHz** | Engine 250 kHz | Ticker 100 kHz | Ticker 200 kHz |
|---|---|---|---|---|---|
| X, 32000 | 0.04 µs | **0.04 µs** | 0.04 µs | 10.2 µs | 5.2 µs |
| X, 64000 | 0.04 µs | **0.04 µs** | 0.04 µs | 10.1 µs | 5.2 µs |
| X, 100000 | 0.04 µs | **0.04 µs** | 0.04 µs | 0.13 µs³ | 0.25 µs³ |
| X, 200000 | —⁴ | **0.04 µs** | 0.13 µs | —⁴ | 0.67 µs³ |
| X and Y, 50000 | 0.17 µs | **0.08-0.13 µs** | 0.08 µs | 10.1 µs | 5.2 µs |
| X and Y, 100000 | 0.21 µs | **0.08 µs** | 0.08 µs | 0.25 µs³ | 0.92 µs³ |
| X and Y, 200000 | —⁴ | **0.13 µs** | — | —⁴ | — |

³ The period is a whole number of ticks, which suits the ticker. At any other rate it varies by a tick.
⁴ Above a step per tick: the move goes at 100000 steps/s.

The pulses of the engine are 1.96-2.00 µs wide, and a DIR pin changes 2.0 µs or more away from the steps of its
axis.

### CPU of the step engine

The time in its interrupt during the move, % of the core. The planner and the stepper task are not in it:

| Steps/s per motor | 100 kHz | **200 kHz** | 250 kHz |
|---|---|---|---|
| X, 32000 | 7 | **8-10** | 10 |
| X, 64000 | 15 | **15** | 15 |
| X, 100000 | 15 | **17-31** | 30 |
| X, 200000 | — | **29-48** | 29 |
| X and Y, 50000 | 13 | **14** | 15 |
| X and Y, 100000 | 18 | **24-25** | 25 |
| X and Y, 200000 | — | **35** | — |

The ranges are repeats of the same build and builds that differ in the sampling only. Above 100000 steps/s with a
single motor the figure is not repeatable, and the cause was not looked for.

P3Steel moves stay far below: 500 mm/s are 40000 steps/s.

The host was answered in 0.3-5 ms during every move, X and Y at 200000 steps/s included.

### Start of the moves

A move of 40 mm of X at 80 steps/mm, with the acceleration and the jerk of the P3Steel. From the steps on the
pins, in windows of 4 ms:

| Step engine | Starting speed | Max acceleration | Max jerk | Duration |
|---|---|---|---|---|
| **200 kHz, 250 Hz** | **6.3 mm/s** | 2375 mm/s² | 41400 mm/s³ | 354.5 ms |
| 200 kHz, 500 Hz | 12.5 mm/s | 2328 mm/s² | 42200 mm/s³ | 348.7 ms |
| 200 kHz, 1000 Hz | 25.0 mm/s | 2238 mm/s² | 40200 mm/s³ | 335.6 ms |
| 100 kHz, 500 Hz | 12.5 mm/s | 2328 mm/s² | 47300 mm/s³ | 348.8 ms |
| 250 kHz, 500 Hz | 12.5 mm/s | 2329 mm/s² | 40700 mm/s³ | 348.7 ms |

The step ticker shows a jerk of 75000 (200 kHz) and 97000 mm/s³ (100 kHz) on the same move: the grid of its steps.

### FDM profile

The hot-end, the bed, the pressure advance and the input shaping built in, 200 kHz and 500 Hz: the same exact
counts and the same regularity (0.17 µs at 32000 steps/s, 0.04-0.08 µs in the rest), 8-39 % of CPU in the engine. The
E motor was not on the logic analyzer. For the bench only, the thermistor parameters were changed so that the open
inputs read a normal temperature.

### Size

`release`, with `motion-metrics`:

| Default profile | Firmware | Static RAM, with the heap (64 KB) and without the stack (1 MB) |
|---|---|---|
| CNC | 579 KB | 132 KB |
| FDM | 455 KB | 120 KB |

A slot of the SD card holds 1.8 MB, and the DDR 512 MB.

## Limits

- **The glitches of the probe**: with X, Y and Z moving, a capture showed 112 pulses of 0.08 µs on the wire of Y, next to
  its 104000 real ones, all of them when X and Z fell at the same instant. They look like crosstalk between the
  wires of the bench. The counts leave out what is shorter than 0.5 µs.
- **Not measured**: the edge mode of the engine, which `with-trinamic` sets and Printhor Studio takes by default (without
  the TMC2209 connected the firmware refuses the moves: `TMC drivers not ready`), the E motor on the pins, more than two motors at
  a constant speed, the load of the planner with short segments, and anything with real drivers, motors or heaters.
- The step clock must divide the 208 MHz of the timers: 100, 200 and 250 kHz do.

## Reproduce

```shell
touch hwi-boards/printhor-hwi_odyssey/src/board_stm32mp135d/mod.rs   # cargo does not track the parameters
STEP_PLANNER_CLOCK_FREQUENCY=200000 MOTION_PLANNER_MICRO_SEGMENT_FREQUENCY=250 \
cargo build --release --target armv7a-none-eabihf --bin printhor --no-default-features \
    --features odyssey_stm32mp135d_base,cartessian-cnc,motion-metrics
```

Load it as the [README](README.md#running-it-from-the-ram) says. `M803 S0` selects the RepRap dialect. For the moves
at a constant speed: `M92 X400 Y400`, `M203 X2000 Y2000`, `M201 X20000 Y20000`, `M800 J2000000`. `M800` before and after each move
gives the CPU of the engine (`engine busy`) and its underruns.
