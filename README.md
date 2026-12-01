# APPS-BSPD

Firmware for AER's accelerator pedal position sensor (APPS) board. It reads two pedal sensors on an STM32F446RCT6, checks their calibrated travel and mismatch, and drives the PA7 inhibit request. USB commands report sensor state and save calibration limits.

## Board and signals

| Signal | MCU pin | Use |
| --- | --- | --- |
| APPS1 | PC4 | ADC1 input, channel 14; Nucleo CN10 pin 34 |
| APPS2 | PC5 | ADC1 input, channel 15; Nucleo CN10 pin 6 |
| Analog brake reference | PA3 | ADC1 input, channel 3; brake divider is configured as 72% on the custom board |
| APPS/brake inhibit | PA7 | Active-high means OK/enabled; LOW asserts inhibit. Board has a pull-down so Hi-Z inhibits. |
| Console | USART2 PA2/PA3 on Nucleo VCP; USB FS CDC on custom board | Nucleo: 115200 8N1 |

APPS1, APPS2, and brake are polled as one three-channel ADC scan on PA3/PC4/PC5. APPS divider compensation is configured as 51/100; the brake divider is 72/100. Check the schematic and measure the board before relying on these values.

On the custom board, the firmware uses PA3 for brake ADC. On a Nucleo-F446RE, PA3 is also USART2 RX for the ST-LINK virtual COM port, so do not use the default Nucleo UART console and brake input on PA3 simultaneously without changing the pin/console configuration. The custom board uses USB FS CDC. See [the bench guide](docs/nucleo-bench-test.md) and verify the actual board schematic before connecting sources.

The clock configuration uses the 16 MHz HSI, PLLM=16, PLLN=192, PLLP=2, PLLQ=4, SYSCLK=96 MHz, AHB /2 (HCLK=48 MHz), and USB 48 MHz. APB1 is HCLK /2 and APB2 is HCLK /1.

## Build and flash

You need CMake 3.20 or newer, Ninja, and the GNU Arm Embedded toolchain. To build from the repository folder:

```sh
cmake -S . -B build -G Ninja \
  -DCMAKE_TOOLCHAIN_FILE=cmake/toolchain-arm-none-eabi.cmake \
  -DCMAKE_BUILD_TYPE=Debug
cmake --build build
```

This creates `build/APPS-BSPD.elf`, `build/APPS-BSPD.hex`, and `build/APPS-BSPD.bin`.

To flash with an ST-Link, install OpenOCD, connect the board, and run:

```sh
cmake --build build --target flash
```

You can also open the project in STM32CubeIDE and use `APPS_BSPD Firmware Debug.launch`.

## Console commands

Open the Nucleo's ST-LINK virtual COM port at 115200 8N1, or the custom board's USB CDC port, then send a command followed by Enter. Only one program can use a serial port at a time.

| Command | Result |
| --- | --- |
| `HELP` | Lists the commands. |
| `PING` | Replies `PONG`. |
| `READ` | Prints raw ADC counts for both sensors. |
| `STATUS` | Prints ADC readings, calibrated travel estimates, mismatch state, brake state, latch, and PA7 level. |
| `GETSAVED` | Prints calibration values saved in flash. |
| `SAVE LOWER` | Saves the current readings as the lower limits. |
| `SAVE UPPER` | Saves the current readings as the upper limits. |
| `HEARTBEAT ON` | Prints status once per second. |
| `HEARTBEAT OFF` | Stops periodic status messages. |

For calibration, put the pedal at its released position and send `SAVE LOWER`. Move it to full travel and send `SAVE UPPER`. Use `GETSAVED` to check the stored values. A save erases a 128 KiB flash sector and can pause the firmware briefly.

## TODO

### Firmware

- [x] Set the APPS travel mismatch threshold and response delay to the 2027 rule values (>10 percentage points for >100 ms); still validate the complete vehicle response.
- [x] Add sensor-to-sensor mismatch detection and latch the bench shutdown when disagreement is greater than 10% for more than 100 ms.
- [ ] Confirm how open, shorted, stuck, invalid, and lost sensor signals should be detected. Add any missing checks and define the fault response.
- [ ] Review the calibration storage approach and flash wear. The code comment notes that saving currently erases a flash sector; determine whether EEPROM emulation is suitable for expected calibration writes.

### Bench and vehicle checks

- [ ] Compare ADC counts and reported voltages with measured APPS voltages, including the input divider.
- [ ] Measure PA7 under the intended load and verify the external controller interprets the inhibit polarity correctly.
- [ ] Record each sensor's readings at released pedal (0%) and full travel (100%); confirm the pedal returns to zero and the mechanical stop prevents overtravel.
- [ ] Test unplugged, shorted, stuck, out-of-range, and mismatched sensor inputs. Record whether torque is removed and how long each fault takes to respond.
- [ ] Confirm the two sensors are electrically separate and have different transfer functions.
- [x] Implement the bench rule thresholds: brake plus more than 25% APPS latches shutdown; valid APPS below 5% clears it, regardless of brake state.
- [ ] Verify the physical torque/shutdown response; USB messages alone do not prove that the outputs or shutdown circuit work.
- [ ] Confirm the custom PCB schematic's MCU pin assignment, divider ratios, pull resistors, and inhibit output polarity against the firmware.

### Vehicle-level ownership

- [ ] Keep BOTS and BSPD shutdown functions independent of programmable firmware. This repository must not delay or bypass them.
- [ ] Confirm this board's signals and behavior are represented in the system wiring documentation and any CAN/DAQ handoff that applies.
- [ ] Track the other system requirements—BMS, precharge, indicators, shutdown circuit, charging, and Ready to Drive—in their owning repositories and system documents. They are not implemented by this APPS firmware.

## Code locations

- `Core/Src/main.c` — ADC acquisition, sensor checks, brake/throttle latch, calibration, and serial console commands.
- `docs/nucleo-bench-test.md` — Nucleo-F446RE wiring and APPS/brake-latch bench procedure.
- `Core/Src/ee.c` and `Core/Src/ee_config.h` — calibration storage in flash.
- `USB_DEVICE/` and `Middlewares/` — USB CDC support for the custom APPS board; the Nucleo bench console uses USART2 through ST-LINK VCP.
- `CMakeLists.txt` and `cmake/` — build and flash setup.
- `APPS_BSPD Firmware.ioc` — STM32CubeMX project configuration.
