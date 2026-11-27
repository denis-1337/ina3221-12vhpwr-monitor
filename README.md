# INA3221 12VHPWR / 12V-2x6 Phase Monitor

An Arduino Nano based monitor for the six current-carrying phases of a 12VHPWR
(12V-2x6) GPU power connector. Two INA3221 sensor boards measure all six phases;
a 128x64 SSD1306 OLED shows the live values. If the load is distributed unevenly,
a buzzer warns and a digital output can trigger a controlled PC shutdown before
an overloaded contact in the connector can overheat.

> **Safety notice:** This is a DIY monitoring project, not a certified safety
> device. It must not be the only protection against a faulty connector or cable.
> Use a suitable power supply, inspect the connector, and test the complete setup
> with a current-limited load before connecting an expensive GPU. The authors
> accept no liability for damage caused by the use of this firmware or hardware.

## Features

- Measures all six phases with two INA3221 boards (3 channels each).
- Randomized, quasi-simultaneous reading of all channels every sampling pass so
  that a common load change (e.g. the GPU changing power draw) cancels out and
  does not look like an imbalance.
- IIR low-pass filtering (tau = 4 s) for stable displayed/alarm values; a thin
  live bar shows the unfiltered instantaneous reading.
- Display: per-phase current bars and text (A), total power (W) and the
  max-minus-min difference as a percentage.
- Two-stage, percentage-based alarm with a 5 s hold time to ignore short spikes:
  short warning beeps, then long alarm beeps, then a shutdown output.
- Non-blocking buzzer and display code: a beep never blocks the 200 ms tick.

## How the protection works

All limits are based on `diffPct = (max(phase currents) - min(phase currents)) / max(phase currents) * 100`.

| Condition | Action |
| --- | --- |
| `max - min > 1500 mA` | The difference is shown on the display and the bar of the highest-current phase is filled completely. |
| `diffPct > 25 %` for 5 s without interruption | Warning: 100 ms beep every 3 s. |
| `diffPct > 30 %` | The 10 s alarm timer starts immediately (output shutdown timer). |
| `diffPct > 30 %` for 5 s without interruption | Alarm: 500 ms beep every 3 s. |
| `diffPct > 30 %` for 10 s without interruption | `OUTPUT_PIN` (D3) goes HIGH for 200 ms, then pulses every 5 s until the board is reset. Connect this to your PC shutdown circuit. |
| Value drops below the active limit | The corresponding timer is reset to zero; a short spike does not trigger an alarm. |

The percentage display shows `--` when the maximum current is below 1 mA, where
the ratio would only be noise. A negative minimum-channel reading (current flowing
in the reverse direction) can produce a percentage above 100 %.

## Hardware

| Component | Configuration used by the firmware |
| --- | --- |
| Arduino Nano (ATmega328P) | 5 V logic, I2C on A4 (SDA) / A5 (SCL) |
| 2x INA3221 breakout | I2C addresses `0x40` (phases 1-3) and `0x41` (phases 4-6) |
| Shunt resistors | `0.005 ohm` per channel in `src/main.cpp` - must match your hardware |
| SSD1306 OLED | 128x64 px, I2C address `0x3C` |
| Buzzer | D4, active HIGH |
| Shutdown output | D3, active HIGH (200 ms pulse) |
| A0 | left floating to provide random-seed noise |

Connect each INA3221 input pair across the shunt of one connector phase and wire
the bus-voltage input to the 12 V rail. Observe the INA3221 input voltage ratings
and use isolated/properly rated wiring.

## Build and flash

The project uses PlatformIO with the `nanoatmega328` environment.

```bash
pip install platformio          # or: uv tool install platformio
pio run -e nano                         # build
pio run -e nano -t upload --upload-port /dev/ttyUSB0
pio device monitor -e nano              # 115200 baud
```

In VS Code, install the **PlatformIO IDE** extension, open this folder and use
the buttons in the PlatformIO toolbar. On startup the serial monitor should print:

```
Found INA1: 	64
Found INA2: 	65
Setup completed successfully
```

## Tuning

Change the defines at the top of `src/main.cpp` and re-flash:

| Define | Default | Meaning |
| --- | --- | --- |
| `MIN_DIFFERENCE_MA` | `1500.0f` | mA difference from which the difference is shown on the display. |
| `WARN_DIFFERENCE_PCT` | `25` | Warning threshold in percent. |
| `ALARM_DIFFERENCE_PCT` | `30` | Alarm/shutdown threshold in percent. |
| `ALARM_HOLD_MS` | `10000UL` | How long the alarm must persist before the output triggers. |
| `BEEP_DELAY_MS` | `5000UL` | How long any limit must be exceeded continuously before beeping starts. |
| `DISPLAY_TICK_MS` | `200UL` | Update interval for filtering, alarm evaluation and display. |
| `TAU_S` | `4.0f` | IIR low-pass time constant in seconds. |
| `DIFFERENCE_THRESHOLD_MA` | `1000.0f` | Difference to the average above which a negative minimum value is displayed. |

## Project layout

- `src/main.cpp` - complete firmware.
- `INA3221_RT/` - vendored copy of Rob Tillaart's INA3221 library (MIT), used via `lib_deps`.
- `platformio.ini` - board, library and RAM-saving build flags.

## License

The project code and documentation are licensed under the **Apache License 2.0**
(see `LICENSE`). Third-party components keep their own licenses; see `NOTICE`.
