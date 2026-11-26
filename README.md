# Cordless vacuum cleaner — replacement firmware

Bare-metal firmware for the two boards of a cordless stick vacuum cleaner, written from scratch after the original firmware was lost. The board was reverse-engineered pin by pin and the code was developed with an AI assistant in about two days.

- **`main-board/`** — STM32F030K6 (LQFP32): power latch, switch, suction motor, charging, battery and temperature estimates, LEDs, brush power and link master.
- **`brush-board/`** — STM32F030F4 (TSSOP20): brush motor and LEDs, supply/current measurements, link slave.

Plain C on CMSIS registers, no HAL, internal 8 MHz oscillator, 1 ms SysTick.

## Features

### Main board

- **Power latch:** the enable pin is driven high as the very first instruction. Power-off releases it (Hi-Z).
- **One ADC input for the switch and the charger:** off / position 1 / position 2 / charger connected, with 50 ms debounce.
- **Suction motor:**
  - 10 kHz PWM;
  - 60 % in position 1, 100 % in position 2;
  - ramp up 1 % every 20 ms, ramp down immediate;
  - switching back to "off" powers the board down.
- **Charging:**
  - enables the charger and blinks the red LED;
  - the red LED goes steady below 50 mA of charge current and blinks again above 70 mA;
  - the motor stays locked at 0 % until reboot;
  - unplugging the charger powers the board down.
- **Battery:**
  - voltage from a linear fit of the divider;
  - charge **estimate** on 5 LEDs: generic Li-ion OCV curve, 5S, 2-point hysteresis.
- **Temperature (estimate):**
  - NTC reading with an assumed 10 kΩ / B3950 model;
  - motor derating: 100 % up to 40 °C, linear down to 10 % at 50 °C and above.
- **Brush:**
  - power switched on 3 s after start-up, off while charging;
  - brush motor follows the **applied** suction-motor duty, ramping from 0 whenever the brush is (re)detected;
  - brush LEDs ramp to 100 % in 2 s, 0 % while charging.
- **Terminal:** SEGGER RTT status screen and commands over the SWD cable. It includes an I2C bus scan and a read-only EEPROM dump.

### Brush board

- **Motor:** 5 kHz PWM. **LEDs:** 10 kHz PWM.
- **Measurements:** supply voltage, motor low-side voltage and motor current, refreshed every 50 ms (mean of 16 samples).
- **Safety timeout:** no valid request for 500 ms → motor and LEDs at 0 %.

## Link protocol (v1)

- **Wire:** a single wire with a pull-up on the main board, 19200 baud, 8N1. Each board pulls the line low when its TX pin is low, so **TX is not inverted**. Every board reads back its own bytes, so the receiver is disabled while transmitting.
- **Roles:** the main board is the master and sends a request every 100 ms. The brush answers within a few ms; the master waits at most 30 ms.
- **Detection:** the brush is "detected" at the first valid answer and "lost" after 3 missed answers.
- **CRC:** CRC-8/SMBUS (polynomial 0x07, init 0x00), computed over all bytes after the start byte. Multi-byte fields are little-endian.

| Frame | Bytes |
|---|---|
| `SET` | `A5 01 motor% led% CRC` (0–100; above 100 → rejected, outputs unchanged) |
| `GET` | `A5 02 0E` |
| Answer (14 bytes) | `5A`, cmd\|0x80, flags (bit0 timeout occurred, bit1 rejected), motor %, LED %, supply mV (u16), motor low-side mV (u16), motor current mA (u16), valid-request counter (u16), CRC |

Measurements read `0xFFFF` when the MCU's VREFINT calibration value is not plausible.

## ADC conversions

All readings are ratiometric to VDDA, which is measured with VREFINT (factory value at `0x1FFFF7BA`, 3.3 V).

| Board | Quantity | Conversion |
|---|---|---|
| Main | Battery voltage | `Vbat = 11.025 × V_pin − 16 mV` |
| Main | Charge current | `I = (mV − 1) × 520 / 787 mA` (2-point line) |
| Main | Switch / charger | off ≥ 2524 mV > pos. 1 ≥ 1480 mV > pos. 2 ≥ 608 mV > charger |
| Main | NTC | `R = 10 k × V / (VDDA − V)`, then a B3950 table (estimate) |
| Brush | Supply / motor low-side | `V = 10.96582 × mV + 100.3 mV` |
| Brush | Motor current | `I = mV / 0.110 Ω` (valid up to 5 kHz PWM) |

## Limitations

- **Brush supply = battery voltage.** The brush power stage is used as an on/off switch: PWM regulation was tried at 20–100 kHz and gave no proportional output.
- **3 s start-up delay.** The brush power pin stays Hi-Z for 3 s after start-up: driving it earlier prevented power-on from the switch, and the cause was not found.
- **Charging:** the firmware enables the charger and shows its status; it does **not** implement charge termination.
- **Estimates only:** the battery percentage and the temperature use generic models, not the datasheets of the real cells and NTC.
- **No suction-motor current measurement.**
- **Brush current:** the reading is only valid with the motor PWM at 5 kHz or below.
- **Bench code:** both firmwares keep their bench and diagnostic commands (manual pin control, link polarity/echo tests). Any manual command suspends the related automatic logic until reboot.

## Build

Needs `arm-none-eabi-gcc` and the CMSIS folder of STM32CubeF0.

```sh
export CMSIS_DIR=/path/to/STM32CubeF0/Drivers/CMSIS
export ARM_GCC_BIN=/path/to/gcc/bin    # only if arm-none-eabi-gcc is not on PATH
bash main-board/build.sh               # -> main-board/build/main.hex
bash brush-board/build.sh              # -> brush-board/build/brush.hex
```

## Flash and use

Flash over SWD, for example with a J-Link:

```
JLink.exe -device STM32F030K6 -if SWD -speed 1000 -autoconnect 1
```

then `loadfile main-board/build/main.hex`, `r`, `g`. Use `STM32F030F4` for the brush.

- Flash the main board **with the charger connected**: reset releases the power latch.
- The brush board is powered by the main board. While charging, type `brush on` in the terminal to power it.

**Terminal:**
- Open J-Link Commander or RTT Viewer.
- Connect a raw TCP client (PuTTY "Raw") to `127.0.0.1:19021`.
- The screen refreshes every 500 ms; commands end with Enter.
- Main-board commands:
  - `<pin> on|off|z`, `all off|z`, `pwm 0..100`;
  - `scan`, `dump`;
  - `brush on|off`;
  - `link echo`, `link led N|off`, `link tx|rx inv|norm`.
- Brush-board command: `echotest`.

## License

MIT for the application code (`main.c`, `build.sh`, linker scripts), see `LICENSE`.
`startup_stm32f030x6.s` and `system_stm32f0xx.c` are STMicroelectronics files from STM32CubeF0, under Apache-2.0.
