![Minimum Rust: 1.99](https://img.shields.io/badge/Minimum%20Rust%20Version-1.99-green.svg)
[![crates.io](https://img.shields.io/crates/v/printhor-hwi_wasm.svg)](https://crates.io/crates/printhor-hwi_wasm)
[![License: MIT](https://img.shields.io/badge/License-MIT-yellow.svg)](https://opensource.org/licenses/MIT)
![Discord Shield](https://discordapp.com/api/guilds/1169965662618259456/widget.png?style=shield)

<p align="center">
  <img src="../../doc/logo/printhor-logo.svg" alt="Printhor" width="400" />
</p>

<h3>Printhor: The highly reliable but not necessarily functional 3D printer and robotics firmware</h3>

# Overview

A simulated board that runs printhor in a web browser: the firmware is built for
`wasm32-unknown-unknown` with the `wasm` board feature, and the page that loads the module is its
hardware. [Printhor Studio](../../printhor-studio) runs it in a Web Worker and shows its state in the
**Simulator** tab: event flags, motion, the tools (the active one, the heaters, the laser/spindle, the
coolant, the probe and the PWM outputs), every pin, the mechanics and the serial traffic, updated
ten times a second.

It simulates the same machine as the [native simulator](../printhor-hwi_native) (its thermal model,
end-stops, probe, steppers), with the realistic heaters and motion limits of a P3Steel (the native one
is fast on purpose, for the tests):

| Part | Simulated as |
|------|--------------|
| Serial ports | USB, serial port 1 and 2: bytes to and from the page |
| Steppers | the step ticker (`do_tick`) in bursts that follow the clock of the page; the head and the motors counted in steps |
| End-stops and probe | where the simulated head is: pressed at the homing end of each axis and beyond it. X and Y have a second switch on the same pin at the other end (as GRBL wires them), pressed only beyond its bound, so that a move to the bound leaves it free. Z has none at the top: its end-stop is the bed under the probe. The probe is a BLTouch: its state (stowed, deployed, triggered, self-test, alarm: deployed against the bed) follows the servo pulses of its PWM channel |
| Hard limits | the world bounds (the travel, from the homing point): the head can pass a bound by one step (its end-stop pressed, no alarm); a step further is lost against the frame and the firmware halts, as GRBL's hard limits (`ALARM:1` with the GRBL replies, the Marlin emergency stop otherwise; `M999`/`$X` unlocks, then home again). Never in a homing (its touches stop at the end-stops), and only in this simulator. After an alarm at the far end of X or Y the head stays on that switch: a homing from there fails (its back-off does not release the switch): `$X`, `G92 X<any>` (the position is unknown) and a jog off it first |
| Heaters | the thermal model of the native simulator (heating, cooling, the lag of the thermistor) |
| Fans, laser, coolant, PS-ON | PWM channels and pins, shown in the panel |
| EEPROM | 4 KB in memory, handed to the page on every write (Printhor Studio keeps it in the browser) |
| Watchdog | counts its pets |

Not simulated (`compile_error!` with the reason): SD card and print jobs, SPI, I2C, Trinamic drivers,
the motion core, the motion broadcast, the delta and anthropomorphic kinematics.

# Build

```shell
rustup target add wasm32-unknown-unknown
cd printhor
cargo build --profile release-opt --target wasm32-unknown-unknown --no-default-features \
  --features wasm_fdm --bin printhor
# → target/wasm32-unknown-unknown/release-opt/printhor.wasm
```

`wasm_fdm` is a cartesian FDM printer, `wasm_cnc` a CNC mill or laser; `wasm_base` the board with
its usual options, `wasm` the board alone. Printhor Studio builds it through its local helper as any
other board (the card *Browser simulator*).

# Run it

**In Printhor Studio**: pick the *Browser simulator* board, build it (Review & build), and *Run in the
simulator* on the Flash step. The board console talks to its USB port.

**In Node** (no browser), to check a module or as a headless machine:

```shell
node js/run-node.mjs printhor.wasm                     # the USB port on the standard input/output
node js/run-node.mjs printhor.wasm --tcp 8899          # ... and on 127.0.0.1:8899 (Pronterface)
node js/run-node.mjs printhor.wasm --send M115 --send G28 --send "G1 X50 F3000" --timeout 60
```

**In another page**: [`js/printhor-sim.js`](js/printhor-sim.js) is the host (`startSimulator`), for
a page, a Web Worker or Node.

# The host programs (Pronterface, Universal G-code Sender)

A page cannot listen on a socket: the local helper of Printhor Studio relays the USB port of the
simulator running in the studio (`studio-helper`, `--sim-port`, 8899 by default):

| Program | Connect to |
|---------|------------|
| Pronterface | port `127.0.0.1:8899` |
| Universal G-code Sender | `tcp://127.0.0.1:8899`, or `ws://127.0.0.1:8899` |
| Any serial program (Linux, macOS) | the serial device of a pseudo-terminal (`/dev/ttys…`, `/dev/pts/…`), linked from `~/.printhor-studio/printhor-sim-serial` — no socat needed |

They share the port with the console of the studio: one host at a time.

# The interface with the page

A plain WebAssembly interface, no wasm-bindgen (see [`src/host.rs`](src/host.rs)):

- **imports** (module `printhor`): `now_us() -> f64` (the clock), `pend()` (poll the executor soon),
  `set_alarm(at_us: f64)` (call `printhor_alarm` then; negative: none), `serial_out(port, ptr, len)`,
  `log(level, ptr, len)`, `telemetry(ptr, len)`, `eeprom_store(ptr, len)`, `reset(stop)`
- **exports**: `printhor_start()`, `printhor_poll()`, `printhor_alarm()`, `printhor_alloc(len)` and
  `printhor_free(ptr, len)`, `printhor_serial_in(port, ptr, len)`, `printhor_eeprom_load(ptr, len)`
  (before the start), `printhor_telemetry()`, `printhor_set_log_level(level)`

The executor is Embassy's raw executor, polled by the page when it pends; the time driver keeps a
queue of timers and asks the page for one alarm, the earliest. The ports are `0` (USB), `1` and `2`.

The telemetry (a JSON object, see [`src/telemetry.rs`](src/telemetry.rs)) has the state of the board
and, in `firmware`, what the firmware's own telemetry task publishes (`task_sim_telemetry.rs` of
printhor): its event flags, positions, queue, heaters and tools (the active one, the laser/spindle
and the coolant as the motion applies them).

# Tests

```shell
cargo test   # on the host: the browser replaced by stubs
```
