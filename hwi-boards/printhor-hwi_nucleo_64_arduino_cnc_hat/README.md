![Minimum Rust: 1.99](https://img.shields.io/badge/Minimum%20Rust%20Version-1.99-green.svg)
[![crates.io](https://img.shields.io/crates/v/printhor-hwi_nucleo_64_arduino_cnc_hat.svg)](https://crates.io/crates/printhor-hwi_nucleo_64_arduino_cnc_hat)
[![License: MIT](https://img.shields.io/badge/License-MIT-yellow.svg)](https://opensource.org/licenses/MIT)
![Discord Shield](https://discordapp.com/api/guilds/1169965662618259456/widget.png?style=shield)

<p align="center">
  <img src="../../doc/logo/printhor-logo.svg" alt="Printhor" width="400" />
</p>

<h3>Printhor: The highly reliable but not necessarily functional 3D printer and robotics firmware</h3>

<h5><p align="center"><i>If you are using this product or like the project, please <a href="https://github.com/printhor-labs/printhor/stargazers">★</a> this repository to show your support! 🤩</i></p></h5>

# Overview

Two base boards are supported in this category.
Either of these general-purpose development boards is meant to be used with the Arduino CNC Shield v3 (hat):
![alt text](../../datasheets/NUCLEO-L476RG/Arduino-CNC-Shield-Pinout-V3.XX.jpeg "Arduino CNC Shield v3")

**Important**: Upgrade the Nucleo ST-LINK/V2 firmware to at least version V2J43M28 (build Jun 16 2023 16:43:19).

These development boards have a built-in ST-LINK (SWD) probe, so probe-rs can flash and run the firmware directly over USB:

### nucleo-f410rb
https://os.mbed.com/platforms/ST-Nucleo-F410RB/

Please note that this board is very limited in terms of flash and memory (32kB SRAM, 128kB flash): the firmware only fits
when it is optimized for size, with the `release-opt` profile. The `cartessian-cnc` profile does not fit:
its G-code dialect (`dialect-rs274ngc`, `with-gcode-params`) is over by more than 6 kB even without the motion chaining, so the command below lists the features
of the profile without it (the G-code is the RepRap one, see `doc/GCODE_DIALECTS.md`). As of 0.1.0, a CNC with the motion chaining (the command
below) takes about 103kB of flash. An FDM printer (motion, homing, X/Y/Z/E, hot-end and hot-bed; `cartessian-fdm` does not
build here: it brings the layer fan, which has no timer on this MCU) takes about 116kB, and 128kB with the motion
chaining (`with-motion-chaining`): it fits, with almost nothing to spare.

The STM32F410 has fewer timers than the L476 (no TIM2, TIM3 nor TIM15), so its outputs are on other pins of the morpho
header CN7 (logic outputs for external MOSFET modules: the CNC shield has no heater outputs):

| Output                  | Pin  | Timer      |
|-------------------------|------|------------|
| Hot-end heater          | PC10 | TIM5_CH2   |
| Hot-bed heater          | PC11 | TIM5_CH3   |
| Probe (BLTouch) servo   | PC12 | TIM11_CH1  |
| Laser / spindle         | PA11 | TIM1_CH4   |

The thermistors are on PC2 (hot-end) and PC3 (bed), 100 kΩ NTC (β 3950) with a 4.7 kΩ pull-up, as on the L476RG. The
layer fan is not available (no TIM2).

Optionally, the stack overflow protection of flip-link can be enabled in .cargo/config.toml (it is disabled by default).
It requires the flip-link tool:
```shell
cargo install flip-link
```

```shell
RUST_BACKTRACE=0 RUSTFLAGS='--cfg board="nucleo64-f410rb"' cargo run --profile release-opt --no-default-features --features nucleo64-f410rb_base,with-motion,with-motion-stepper,with-motion-cartessian-kinematics,with-homing,with-x-axis,with-y-axis,with-z-axis,with-laser-or-spindle,with-motion-chaining --target thumbv7em-none-eabihf --bin printhor
```

### nucleo-l476rg
https://os.mbed.com/platforms/ST-Nucleo-L476RG/

This one is a bit slower, but it has much more RAM and flash (128kB SRAM, 1MB flash): enough even for a firmware that is not optimized for size and has many features.

```shell
DEFMT_LOG=info RUST_BACKTRACE=0 RUSTFLAGS='--cfg board="nucleo64-l476rg"' cargo run --release --no-default-features --features nucleo64-l476rg_base,cartessian-cnc,with-defmt --target thumbv7em-none-eabihf --bin printhor
```


### Control inputs (`dialect-rs274ngc`)

The inputs of the CNC shield, switches to GND pulled up inside: `Hold` (Arduino A1: PA1) is the safety door,
`Abort` (A0: PA0) the reset and `Resume` (A2: PA4) the cycle start. `CONTROL_INPUT_<n>_ROLE` (1 to 3, in that
order) changes what each one does, and `CONTROL_INPUT_<n>_INVERTED=true` is for a switch closed at rest.
`Resume` is not available with `with-ps-on`, which uses its pin. See
[GCODE_DIALECTS.md](../../doc/GCODE_DIALECTS.md#control-inputs).

### Spindle (`with-laser-or-spindle`)

Besides its PWM (PC9 on the L476RG, PA11 on the F410RB), the outputs of the CNC shield: `SpnEn` (Arduino D12: PA6),
high while it is on, and `SpnDir` (D13: PA5, also the green LED of the Nucleo), high counter-clockwise (`M4`), only
with a spindle (`$32=0`). See [GCODE_DIALECTS.md](../../doc/GCODE_DIALECTS.md#spindle).

### Coolant (`with-coolant`)

Off by default. `M7` (mist) and `M8` (flood) turn on the coolant enable of the CNC shield (`CoolEn`, Arduino
A3: PB0 on both Nucleo-64 boards, as GRBL's), `M9` turns it off. It is a digital output (on/off), queued with
the motion and turned off by a quick stop (`M410`) or an emergency stop. Drive the pump or the valve through a
relay or a MOSFET module: the pin only gives a 3.3 V logic level.

```shell
DEFMT_LOG=info RUSTFLAGS='--cfg board="nucleo64-l476rg"' cargo run --release --no-default-features --features nucleo64-l476rg_base,cartessian-cnc,with-defmt,with-coolant --target thumbv7em-none-eabihf --bin printhor
```
