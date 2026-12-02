# CLAUDE.md

This file provides guidance to Claude Code (claude.ai/code) when working with code in this repository.

## Project

Firmware for a PID flow controller of a peristaltic pump (university control-systems project). Arduino Nano (ATmega328P), PlatformIO + Arduino framework. All firmware lives in a single file, `src/main.cpp`; `include/`, `lib/` and `test/` are empty PlatformIO stubs. Code, comments, identifiers and serial messages are in Spanish — keep that convention. Serial output strings avoid accents (ASCII only).

`README.md` (Spanish) is the user-facing setup guide: wiring, first bring-up, commands, parameters, troubleshooting — update it when changing pins, commands, messages or `#define` parameters. KiCad 9 projects are in `hardware/` (copied from the parent folder, which still has the working originals). Schematic quirks: the MCU symbol says "Nano Every" but the hardware/firmware is a classic Nano ATmega328P; connector J4 "Encoder" is not wired to the MCU (encoder goes to header J7: D4/D5/D6); J3 (AS5600) and J6 (LCD) have +5V/GND in opposite order. The AS5600 datasheet is in the parent folder (`../Magnetic Rotary Position Sensor AS5600 Datasheet.md`) — useful for register details.

## Commands

```
pio run                      # build
pio run -t upload            # build and flash the Nano
pio device monitor           # serial monitor, 250000 baud; output is also saved to logs/*.log (log2file filter)
```

There are no unit tests or linter. Verification is done on hardware via the serial monitor; `logs/` contains captured sessions.

`platformio.ini` sets `-D SERIAL_TX_BUFFER_SIZE=256` — the fast-view lines don't fit in the default 64-byte buffer, so don't remove it.

## Hardware

- D9: PWM to the motor MOSFET (`analogWrite`, ~490 Hz).
- I2C at 100 kHz (the PCF8574 LCD backpack can't go faster): AS5600 magnetic angle sensor at 0x36 measures pump-shaft angle; 16x2 LCD via PCF8574 at 0x27 or 0x3F (auto-detected). `Wire.setWireTimeout` guards against bus hangs from motor noise.
- D4/D5: rotary encoder A/B via pin-change interrupt (PCINT2, quadrature table); D6: encoder push button (debounced in software, toggles the PID).

## Architecture: hard real-time cooperative loop

The central design constraint: **the AS5600 must be read every 2 ms on a fixed schedule (`tProx`), and nothing may block.** No `delay()` (except in `setup()`), no `printf`/`dtostrf`/`Serial.print` of floats, no blocking LCD library.

- `loop()` first checks whether the next sensor read is due (`lecturaSensor()`). Otherwise it runs short tasks, then **at most one long task per pass** (`tareaLinea` → `tareaMensaje` → `tareaLCD`, in priority order).
- Every background task is gated by `hayTiempo(us)`: it only starts if its worst-case duration (`T_*_US` constants, measured values in comments) fits before the next read. If you add work or change a task, update/respect its time budget; long work must be split into resumable steps.
- 5 reads (2 ms each) form a 10 ms **window** (`cerrarVentana()`); speed in RPM is total counts / total measured time. The window is the PID sample period (`TS = 0.01`). A window with no valid reads is "invalid": PID holds PWM and doesn't integrate; 5 consecutive invalid windows → PID stops with a sensor alarm. Late reads are counted (`ventanasAtrasadas`).
- Text formatting is hand-rolled (`agregarNum`, `agregarFloat`, `agregarP` with PROGMEM strings) for speed and RAM. Use `PSTR()` for literals.
- Serial output has two paths:
  - **Data lines** (`fila` + `lineaBuf`): one per window (fast view) or per second (slow view) or per test window; formatted one field at a time (`formatearCampo`) across loop passes. If the previous line hasn't gone out or doesn't fit in the TX buffer, the new one is **dropped** and counted (`lineasDescartadas`).
  - **Messages** (`encolarMsg` → ring queue of `COLA_MAX` ids, built line-by-line by `armarMsg(id, arg, n, buf)`): never dropped, they wait for buffer space. Data lines have priority to keep ordering. To add a message: add an enum `MSG_*` and a `case` in `armarMsg` returning 0 when `n` passes the last line.
  - `esperaEncabezado` suppresses data lines until the column header message has been sent.
- LCD is driven by a minimal PCF8574 driver: `lcdComponer()` builds both lines, then `lcdPasoEnvio()` sends one byte (one I2C transaction) per step, 34 steps total. Refreshed every 250 ms with a 1 s moving average (4 × 250 ms buckets).

## Control modes

- **PID mode** (default): setpoint in ml/min (`SP_MIN`–`SP_MAX`), converted to RPM ref via `ML_POR_VUELTA` (Q = RPM × 8.1). Gains `KP/KI/KD` from lambda tuning. Derivative on measurement, conditional-integration anti-windup, output clamped 0–100 %. `iniciarPID()` pre-loads the integral with a feedforward `u0` derived from the open-loop test (50 % PWM ≈ 130.4 RPM, ~3.33 RPM per %) for bumpless start. Stall protection: PWM ≥ 95 % and < 20 RPM for 1 s → stop.
- **Test mode** (`E`, open loop): fixed PWM step (50/65/70/80 %), `U` starts → 5 s settle (`ESPERA_VENTANAS`) → measure → `U` stops → 1 s braking still measured → summary (avg RPM, revolutions, I2C errors). Used to identify the plant model.

Serial commands are documented in the header comment of `main.cpp` and in `MSG_AYUDA` (`?`); keep both in sync when changing commands.

## PC control panel (`panel/`)

Two equivalent dark-mode GUIs that drive the firmware over serial and plot live data: `panel_bomba.html` (Web Serial, Chrome/Edge, no install) and `panel_bomba.py` (tkinter + pyserial; parsing lives in `protocolo.py`, testable without a GUI: `python protocolo.py ../logs/<file>.log`). Both infer the firmware state by **matching the exact text of `armarMsg()` messages and the column count of data lines** (12 = PID view, 5 = test row), so changing firmware message wording or columns requires updating `protocolo.py` and `procesarLinea` in the HTML. The system has no Python installed; PlatformIO's `~/.platformio/penv/Scripts/python.exe` has pyserial but not tkinter (fine for testing `protocolo.py`).
