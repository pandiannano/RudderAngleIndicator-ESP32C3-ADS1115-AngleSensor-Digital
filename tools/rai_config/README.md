# RAI Config 2.0: configuration and calibration tool

A Windows desktop application for setting up and calibrating the Rudder Angle & Hydraulic Oil Level
Indicator over USB. Every button and field sends the documented serial command. The device's replies
are read back, so the screen always shows what is actually stored in the device.

**`dist/RAI-Config.exe`** is a single file: no installation and no Python needed. It runs on Windows 10 and 11.

> The first time you run it, Windows SmartScreen may show *"Windows protected your PC"*, because the
> file is not code-signed. Click **More info → Run anyway**.

## Window layout

| Area | Contents |
|---|---|
| **Toolbar** | COM port (the ESP32 is found and pre-selected), Refresh, Baud, Connect/Disconnect, connection state, firmware version, *Auto-reconnect*, *Read all settings* |
| **Live readings** | Rudder gauge (−55…+55° with normal / warning / alarm zones), 13-segment oil level bar, plus rudder angle, sensor voltage, HMI pointer value (z0/n0), oil level, float voltage and resistance, supply voltage, HMI state, mode, and active alarms with an **ACK** button |
| **Rudder calibration** | 3-step capture (CENTRE / MAX / MIN) with a confirmation and a ✔ after each step. Table of stored voltages vs defaults, with typed-in values and *Use sensor now*. Wire-fault thresholds. A calibration check showing the slope of each side and the asymmetry. Read / restore defaults |
| **Float sensor (13 levels)** | One row per level: default, on-device value, ≈ ohm, new value, *Record*, *Write*. The current level is highlighted. Live float reading. **Guided calibration** (*Record ▶ next* walks through levels 1→13). Wire-fault thresholds. Write all / read / restore defaults. Locked automatically on Option 1 firmware |
| **HMI meter & test** | Pointer centre / scale / limit / direction, and a **mapping preview** table showing the pointer value sent for each rudder angle. Display test: slider, quick buttons −45…+45, sweep, HMI re-sync (HOME), AUTO, and the current mode |
| **Alarms & buzzer** | Buzzer ON/OFF times with presets and a **pattern timeline**, enable/disable, test beep. Rudder over-limit and low-oil thresholds. Active-alarm list (new / acknowledged / since) and an **alarm history** for the session |
| **Device** | Firmware, build option, uptime, HMI and ADC state. Diagnostics with a **raw ADC table** (AIN0–AIN3). Supply correction ON/OFF. **Backup / restore / calibration report**. Save, reload, factory defaults |
| **Serial console** | Colour-coded log (sent / errors / OK / alarms / live lines), command box with **history (↑/↓)**, show live lines, timestamps, clear, save log, live-update interval |
| **Status bar** | Last action / error, TX and RX counters |

## Features beyond the previous tool

- Matches the **current HMI firmware**. The previous tool was written for the stepper-needle firmware and could not read its replies.
- **Backup & restore.** Saves the whole configuration (rudder and float calibration, thresholds, meter, buzzer, supply correction) to a `.json` file. You can write it back to the same board or clone it to another board. After a restore the tool reads the settings back and **verifies** every value.
- **Calibration report.** A dated text report of every calibration value, with a signature line, for service records.
- **Auto-reconnect.** If the board resets or the cable is unplugged, the tool reconnects and reads all settings again by itself.
- **Safe by default:**
  - Every value is range-checked with the firmware's own limits before sending. Comma or point is accepted as the decimal separator.
  - Calibration captures and every *restore defaults* ask for confirmation first.
  - Live updates (`MON`) are only re-sent when the interval actually changes, to save flash writes.
- **Remembers** the window size, last port, baud rate and console options between sessions.
- Unexpected errors are written to `%APPDATA%\RAI-Config\error.log` instead of disappearing.

## Using it

1. Plug in the controller with USB. Close the Arduino Serial Monitor or any other terminal.
2. Start `RAI-Config.exe`, check the port and click **Connect**. All fields fill in within a second.
3. Leave **Live updates every 500 ms** ticked (bottom right) to keep the gauge and readings moving.
4. Rudder: go to *Rudder calibration* and run steps 1-3 with the rudder at 0°, +45° and −45°.
5. Oil level: go to *Float sensor* and use *Guided calibration*: move the float to level 1, click *Record ▶ next*, and repeat up to level 13.
6. Go to *Device* → *Backup settings to file…* to keep a copy of the calibration.

Command line options: `RAI-Config.exe --port COM5` connects at start-up.

## Building the .exe

**Automatically:** every push that changes this folder runs `.github/workflows/build-rai-config.yml`
on a Windows machine at GitHub. It:
1. Runs the tests.
2. Builds the `.exe` with PyInstaller.
3. Starts the `.exe` in self-test mode, which feeds real device output through every view, and takes a screenshot.
4. Publishes everything as a build artifact, and on `claude/*` branches commits it to `dist/`.

**By hand on Windows:** install Python 3.12 from python.org (tick *Add to PATH*), then double-click
`build_windows.bat`. The result is `dist\RAI-Config.exe`.

**Run from source** (any OS): `pip install pyserial`, then `python rai_config.py`.

## Files

| File | Purpose |
|---|---|
| `rai_config.py` | The GUI (tkinter / ttk) |
| `rai_protocol.py` | Firmware protocol: reply parsers, validated command builders, backup/restore, report. No GUI code, unit-tested |
| `rai_icon.ico` | Application icon |
| `version_info.txt` | Windows file version resource |
| `requirements.txt` | Pinned build dependencies |
| `build_windows.bat` | Local Windows build |
| `../../test/test_rai_protocol.py` | Tests. Also fails if a firmware console message changes, so the tool and the firmware cannot drift apart |
