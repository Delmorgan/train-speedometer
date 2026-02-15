# CLAUDE.md

This file provides guidance to Claude Code (claude.ai/code) when working with code in this repository.

## Project Overview

Arduino-based model train speedometer with JMRI/C/MRI integration. Measures scale speed of locomotives using two IR sensors with edge detection, displays results on an I2C LCD, and reports data to JMRI via the C/MRI protocol for speed matching.

## Build & Upload

This is an Arduino project. Use the Arduino CLI:

```bash
# Compile (example for Uno)
arduino-cli compile --fqbn arduino:avr:uno src/speed_matcher.ino

# Upload
arduino-cli upload -p /dev/ttyUSB0 --fqbn arduino:avr:uno src/speed_matcher.ino
```

Required libraries (install via `arduino-cli lib install`):
- `LiquidCrystal I2C`
- `CMRI` (Michael Adams' Arduino CMRI library)

## Architecture

Single-file Arduino sketch (`src/speed_matcher.ino`) using a state machine:

**States:** `ST_READY` -> `ST_DETECT_LB` or `ST_DETECT_RB` -> `ST_CALC` -> `ST_WAITING` -> `ST_READY`

- **ST_READY**: Waits for either IR sensor rising edge to start timing
- **ST_DETECT_LB / ST_DETECT_RB**: Waits for the second sensor (direction-dependent), with 90s timeout
- **ST_CALC**: Computes scale speed from elapsed time, stores for averaging, sends via C/MRI
- **ST_WAITING**: Shows result during review delay, waits for sensors to clear

**Key hardware:**
- IR sensors on analog pins A0 (left) and A1 (right), threshold at analogRead < 500
- 16x2 I2C LCD at address 0x27
- Serial at 9600 baud, 8N2 format (C/MRI standard)

**C/MRI bit mapping:**
- Input bits 0-3: sensor states, measuring flag, timeout flag (Arduino -> JMRI)
- Output bits 0-15: current speed x100; bits 16-31: average speed x100; bits 32-33: status flags

## Configuration

All user-configurable values are in the `Customization` block at the top of the sketch (lines 16-47): scale, speed units (MPH/KPH), sensor distance, C/MRI address, averaging sample count.

## Key Formula

`speed = (distance * scale / 12 / 5280 * speedUnits) / (elapsedTime / 1000 / 3600)`

Converts measured time between sensors into scale miles/kilometers per hour.
