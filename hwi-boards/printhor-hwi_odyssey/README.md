# Printhor on the Seeed ODYSSEY-STM32MP135D

Hardware interface of the [ODYSSEY-STM32MP135D](https://wiki.seeedstudio.com/ODYSSEY-STM32MP135D/):
STM32MP135D (Cortex-A7 at 1 GHz, NEON and VFPv4), 512 MB of DDR3L. **Bare metal**: no Linux, no
TF-A, no OP-TEE and no U-Boot. Everything the processor runs after its boot ROM is in two repositories:

| Where | What it is |
|-------|------------|
| `.` | The board crate, `printhor-hwi_odyssey`: the pinout and printhor's hardware contract |
| [`embassy-stm32mp13`](https://github.com/printhor-labs/embassy-stm32mp13) | What is of use without printhor too: the Embassy HAL of the STM32MP13, a family embassy-stm32 does not include yet, the first stage boot loader, and the host tool `odyssey.py` |

Status: **Incubation**.

## Running it from the RAM

Nothing is written to the board. With the USB-C connected to the computer and no bootable SD card, the boot ROM
waits as a USB DFU device.

The HAL comes from crates.io. The boot loader and `odyssey.py` need a checkout of `embassy-stm32mp13`: `MP13` is its
directory here. The commands run from the root of this repository:

```shell
MP13=../Personal/embassy-stm32mp13
rustup target add armv7a-none-eabihf thumbv7a-none-eabihf   # the firmware, the boot loader
(cd $MP13/printhor-labs-stm32mp13-fsbl && cargo build --release)

cargo build --release --target armv7a-none-eabihf \
    --bin printhor --no-default-features --features odyssey_stm32mp135d_base,cartessian-cnc
$MP13/odyssey.py run target/armv7a-none-eabihf/release/printhor
```

The console of printhor is then the USB-C serial port. To load again: the reset button (or `M79`), and
`run`.

## Installing and updating the firmware

The board has no internal flash: its **micro SD card** takes that place, always in the slot. The firmware is
installed in the gap before the first partition; the files of the card, G-code included, are apart.

The firmware is a single file, the package `PRINTHOR.IMG`, with the boot loader and the firmware built for it
(both built as above):

```shell
$MP13/odyssey.py firmware target/armv7a-none-eabihf/release/printhor PRINTHOR.IMG
```

| Update | How |
|--------|-----|
| With printhor running | The card is a USB disk of the computer, next to the serial port. Copy `PRINTHOR.IMG` to it and eject it: the board restarts and installs it. Unplugged without ejecting, it is installed at the next start if the copy was complete |
| By USB, as a Raspberry Pi Pico (also without a firmware that works) | Connect the USB-C with the **USER** button pressed, and release it after 3 s. Copy the package to the disk `PRINTHOR` that appears: the board installs it and restarts, and the disk is gone (the computer may complain that it was not ejected) |
| By the SD card, as the other boards | Copy `PRINTHOR.IMG` to the card. At the next start it is installed, and renamed to `PRINTHOR.CUR` |
| By a command | With the USER button, as above: `$MP13/odyssey.py flash PRINTHOR.IMG` |

### The card as a USB disk

`with-sd-card-usb`, on by default. G-code files are copied the same way, and `M20`/`M23` see them without ejecting.

- **Never two writers**: once the computer writes to the card, printhor only reads it, until the disk is ejected or
  the USB connected again. Meanwhile `M28` fails with `UsedByTheUsbHost`. While printhor writes a file, the
  computer sees no card, and reads it anew after.
- **The motion first**: with a job or in motion, the disk goes at a fifth of its speed.
- The update waits for the end of a job. A file selected (`M23`) and not started, or a job paused, counts as
  one: `M524` aborts it.
- **The restart waits**: only with a `PRINTHOR.IMG` in the card, and after 3 s without a job nor motion. The position
  is lost, as with any restart, and the heaters and the spindle go off.
- After ejecting it without a new firmware, the disk comes back when the USB is connected again.
- The sectors before the first partition, with the firmware installed, are write protected: the card cannot be
  partitioned through this disk.
- Do not change nor delete the file of a job while it runs.

### How it is installed

An incomplete copy is not installed (CRC). If a package cannot be installed, the USB disk goes and comes back with
the reason in its `INFO.TXT`. There are two slots: an update writes the one not in use, reads it
back and only then uses it, so a power cut leaves the former firmware or the new one. If the firmware
installed is damaged, the boot loader runs the former one when both share the boot loader.

**A card for the first time**: any with an MBR partition table and a first FAT partition that starts at the
sector 8192 (4 MB) or later, as the SD Association's formatter leaves the cards of 4 to 32 GB.
On macOS, this **erases** the card (`diskutil list external physical` says its number):

```shell
diskutil partitionDisk /dev/diskN 2 MBR "Free Space" none 8M "MS-DOS FAT32" PRINT R
```

Without a bootable card the boot ROM waits on the USB: `$MP13/odyssey.py boot $MP13/printhor-labs-stm32mp13-fsbl/target/thumbv7a-none-eabihf/release/fsbl`,
insert the card, and copy the package to the disk `PRINTHOR`. Formatting the card again may erase the firmware.

| Sectors | In the gap |
|---------|------------|
| 128, 640 | The boot loader and its copy: the boot ROM takes the first one that is sound |
| 1152, 4672 | The two slots |

With less room, nothing is installed: the boot loader runs `PRINTHOR.IMG` from the files.

With the USER button pressed, or without a firmware that works, the board stays in the boot loader:
`$MP13/odyssey.py cmd id card` says why, and what is installed.

The header J2 selects where the boot ROM looks (read at the reset): without jumpers, the SD card; with 1-2 and
5-6, only the USB. The model with an eMMC is not supported.

## Pinout

The board has no motor drivers nor power outputs: they go on the 40-pin header (J10), at 3.3 V.

| Pin | GPIO | Function | | Pin | GPIO | Function |
|----:|------|----------|-|----:|------|----------|
| 3 | PE8 | I2C1 SDA (EEPROM) | | 24 | PH11 | Enable of every driver (active low) |
| 5 | PB8 | I2C1 SCL (EEPROM) | | 26 | PE10 | X direction |
| 7 | PB1 | Hot-end heater (TIM3 CH4) | | 29 | PB10 | Layer fan (TIM2 CH3) |
| 8 | PF13 | Serial port 2 TX (USART2), or the TMC2209 | | 31 | PA7 | Coolant |
| 10 | PD15 | Serial port 2 RX (USART2) | | 32 | PA3 | Extra fan (TIM2 CH4) |
| 11 | PD4 | X step | | 33 | PA6 | Bed heater (TIM3 CH1) |
| 12 | PC0 | **Hot-end thermistor, 1.8 V** | | 35 | PE11 | Laser or spindle (TIM1 CH2) |
| 13 | PD13 | Probe servo (TIM4 CH2) | | 36 | PD3 | E step |
| 15 | PF10 | Y step | | 37 | PD11 | E direction |
| 16 | PE14 | Y direction | | 38 | PA5 | **Bed thermistor, 1.8 V** |
| 18 | PD5 | Z step | | 40 | PA0 | Y end-stop |
| 19 | PH12 | PS_ON | | 21 | PE4 | Z end-stop (and probe) |
| 22 | PF9 | Z direction | | 23 | PG10 | X end-stop |

Serial port 1 is the debug header (J11: UART4, 1 RX, 2 TX, 3 GND). The end-stops have a pull-down and
trigger at a high level (`X_ENDSTOP_INVERTED`, `Y_ENDSTOP_INVERTED` and `Z_ENDSTOP_INVERTED` invert them).

### TMC2209 drivers (`with-trinamic`)

One wire, pin 8, to the `PDN_UART` of every driver: the USART2 in single wire mode, open drain with its
pull-up (add 4.7 kΩ to 3.3 V with long wires). It takes the place of the serial port 2. Addresses by the MS1
and MS2 straps: X 0, Y 1, Z 2, E 3.

Printhor Studio switches it on by default, `odyssey_stm32mp135d_base` does not. With it, the drivers take a step per edge,
and no move starts until they answer (`TMC drivers not ready`). For any other driver, switch it off.

### Thermistors: the ADC measures up to 1.8 V

VDDA is 1.8 V on this board (LDO1 of the PMIC), and the header has no 1.8 V supply. The usual pull-up to
3.3 V would read as the full scale until the thermistor is hot: a **wrong temperature**. Per input:

```
3.3 V ──[ 8.2 kΩ ]──┬──[ 10 kΩ ]── GND
                    ├── ADC pin
                    └──[ thermistor ]── GND
```

It is equivalent to a pull-up of 4505 Ω to 1.81 V, the default of `HOT_END_THERM_PULL_UP_RESISTANCE` and
`HOT_BED_THERM_PULL_UP_RESISTANCE`.

The heater outputs need a pull-down at the gate of their MOSFETs: the pins float from the reset until
the firmware runs.

## DMA and motion

| Stream | Use |
|--------|-----|
| DMA1 0, 1 | USART2: serial port 2, or the TMC2209 |
| DMA1 2, 3 | I2C1: EEPROM |
| DMA1 4, 5 | UART4: serial port 1 |
| DMA2 1-4 | The step engine: TIM8, and the ports D, F and E |

The buffers of the DMA are in the SRAM1-3 (32 KB, `dma_buffer!`), without cache. The DMA is out of the
secure world in which the firmware runs: what it touches is opened to it (ETZPC, GPIO `SECCFGR`), and it
does not reach the DDR. The HAL has a DMA mode for the SD card too, not used: its driver waits for each
transfer, and reading through the FIFO is as fast.

* `step-engine-dma` (default in `odyssey_stm32mp135d_base`): TIM8 and the DMA play the step pulses, one per step, for
  every driver. **Without it, the step ticker makes a step per edge**: only for the TMC2209 over UART (`with-trinamic`),
  any other driver would travel half.
* The step clock (200 kHz) and the sampling (250 Hz) are the best measured on the board: [Odyssey_perf.md](Odyssey_perf.md),
  with the CPU they take and the regularity of the steps. The other motion defaults are those of a P3Steel (80 steps/mm on
  X and Y, 400 on Z), as [the firmware of the SKR Mini E3](../../firmwares/P3Steel-skr_mini_e3_v3.conf).
* `with-motion-core` (default in `odyssey_stm32mp135d_base`): the MCU has a **single core**, so the motion
  runs in an executor of a higher priority instead of a core of its own. The planning interrupts the I/O, the
  SD card and the G-code parsing. It adds no computing power.

The USB does not use DMA: its driver, `embassy-usb-synopsys-otg`, moves the packets through the FIFO of the
controller with the CPU.

## 1 GHz

Above 650 MHz the CPU runs in its overdrive mode: the boot loader raises VDDCPU to 1.35 V. ST rates it for a
junction of up to 105 °C, and its life at that voltage is shorter than at 650 MHz (DS13874, table 13; AN5438).
Measured on the bench, without a heatsink: about 47 °C after testing the DDR.

## Not implemented

The I2C motion broadcast (servos), defmt logs (the SWD is on test pads), Ethernet, the display and the
eMMC of the model that has one. The HAL has an SPI driver (SPI5), which nothing of printhor uses here.
