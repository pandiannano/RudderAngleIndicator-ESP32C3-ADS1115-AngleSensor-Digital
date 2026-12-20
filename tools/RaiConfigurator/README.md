# RAI Configurator (Windows)

A Windows program for configuring and calibrating the Rudder Angle Indicator from your PC, instead of
typing commands in a serial terminal.

**`RaiConfigurator.exe`** is one standalone file: no installation, no .NET, no Python, no DLLs to copy.
Windows 10 / 11, 64-bit. Copy it anywhere and double-click it.

> Windows SmartScreen may say *"Windows protected your PC"* the first time, because the file
> is not code-signed. Click **More info → Run anyway**.

## Connecting

1. Plug the controller into the PC with USB.
2. Close the Arduino Serial Monitor or any other terminal. Only one program can use a COM port at a time.
3. Choose the port in **COM port** (the ESP32-C3 usually shows as *USB Serial Device* or
   *USB JTAG/serial debug unit*; it is pre-selected when found) → **Connect**.
4. The program sends `STATUS` and fills in every field with the values stored in the device.

The **Live readings** panel at the top shows the rudder angle, oil level and number of alarms.
To keep it updating, go to **General → Live monitor line → Start** (sends `MON <ms>`).

## Tabs

| Tab | What it does | Commands sent |
|---|---|---|
| **Rudder calibration** | *Record CENTRE / MAX / MIN* buttons (each asks you to confirm the rudder position first), typed-in voltages, wire-fault thresholds, restore defaults | `CENTRE`, `MAX`, `MIN`, `ANGLE CENTRE/MAX/MIN/SHORTV/OPENV <V>`, `DEFAULTS ANGLE` |
| **Oil level (float)** | 13 rows: *Record* takes the current float voltage, *Set* sends the typed voltage. Wire-fault thresholds, read table, restore defaults. Disabled automatically when the device runs Option 1 firmware | `LEVEL <n>`, `LEVEL <n> <V>`, `LEVELS`, `SHORTV`, `OPENV`, `DEFAULTS LEVEL` |
| **HMI meter / test** | Pointer mapping (centre, scale, direction, limit). A slider to show any test angle on the HMI, plus Sweep, AUTO and HMI re-sync (HOME) | `METER …`, `DEFAULTS METER`, `TEST GUI <deg>`, `SWEEP`, `AUTO`, `HOME` |
| **Alarms / buzzer** | Buzzer ON/OFF times, enable/disable, test beep, rudder over-limit and low-oil thresholds, list of active alarms, acknowledge | `BUZZER <on> <off>`, `BUZZER ENABLE/DISABLE/TEST`, `ALARM RUDDER <deg>`, `ALARM LOWLEVEL <n>`, `ALARMS`, `ACK` |
| **General** | Firmware info, full status, raw ADC, command list, live monitor, ratiometric correction, save / reload / factory defaults | `STATUS`, `RAW`, `HELP`, `MON`, `RATIO ON/OFF`, `SAVE`, `LOAD`, `DEFAULTS ALL` |

The **Device console** at the bottom shows everything the device answers, and has a **Command** box
for typing any command by hand (press Enter to send). **Save log…** writes the console to a text file,
which is useful when reporting a problem.

Safety features:
- Values are range-checked before sending, using the same limits as the firmware. Comma or point is accepted as the decimal separator.
- Calibration captures and every *restore defaults* ask for confirmation.
- Fields refresh from the device's answers, so they always show what is really stored.
- If the USB cable is pulled, the program reports *connection lost*.

## Building from source

On Linux (Debian/Ubuntu) with MinGW-w64:

```bash
sudo apt install g++-mingw-w64-x86-64
./build.sh
```

`build.sh` statically links everything, which is why the `.exe` runs on its own. The parser patterns
in `parse_patterns.h` are unit-tested against the firmware's output formats by `test/run_tests.sh`.
That test fails if a firmware message changes, so the two programs cannot silently drift apart.
