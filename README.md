# Digital Rudder Angle Indicator + Hydraulic Oil Level Indicator

Firmware for an **ESP32-C3** that reads a **Hall effect angle sensor** (0–360°, 0–3.3 V) and a
**0–190 Ω float sensor** through an **ADS1115** 16-bit ADC, and drives a **TJC X2 4.3" 800×480 HMI**
(TJC8048X243_011N_I) over UART.

```
RudderAngleIndicator/          <- Arduino sketch folder (also the PlatformIO src_dir)
  RudderAngleIndicator.ino     entry point (setup/loop only)
  config.h                     ALL build-time settings: product option, pins, defaults
  rai_logic.h                  angle / pointer / float-level maths (no Arduino deps)
  app.cpp / app.h              sampling, filtering, alarms, buzzer, display
  hmi.cpp / hmi.h              TJC HMI protocol + start-up synchronisation
  console.cpp / console.h      serial calibration / configuration commands
  settings.cpp / settings.h    calibration storage in flash (NVS)
  ads1115.cpp / ads1115.h      non-blocking ADS1115 driver (no external library)
tools/rai_config/              RAI Config: Windows GUI for configuration + calibration (RAI-Config.exe)
test/                          PC unit tests (firmware maths, configurator parser)
platformio.ini
```

No third-party libraries are needed.

---

## 1. Selecting the product (build option)

Open `RudderAngleIndicator/config.h` and change **one line**:

```cpp
#define BUILD_OPTION  BUILD_OPTION_RAI_AND_OIL   // Option 2: rudder angle + oil level
// #define BUILD_OPTION  BUILD_OPTION_RAI_ONLY   // Option 1: rudder angle only
```

| | Option 1 – `BUILD_OPTION_RAI_ONLY` | Option 2 – `BUILD_OPTION_RAI_AND_OIL` |
|---|---|---|
| Rudder angle (AIN0, z0, z1, n0) | ✅ | ✅ |
| Oil level (AIN1, n1, j0) | compiled out; AIN1 not sampled; n1/j0 hidden on the HMI (`vis n1,0`) | ✅ |
| Oil alarms (open/short/low) | never raised | ✅ |
| `LEVEL…`, `SHORTV`, `OPENV` commands | refused with a message | ✅ |

The option is fixed at compile time; there is no serial command to change it. The start-up banner
and `STATUS` print which option the firmware was built with.

(PlatformIO only: `pio run -e rai_only` / `pio run -e rai_and_oil` build either option without
editing the file. `pio run -e default` uses whatever `config.h` says.)

## 2. Building

**Arduino IDE** (ESP32 core 2.0.x or 3.x): open `RudderAngleIndicator/RudderAngleIndicator.ino`,
board **ESP32C3 Dev Module**, **Tools → USB CDC On Boot → Enabled** (required: the build stops with
an `#error` if it is off, because otherwise the console would use GPIO20/21, which belong to the HMI).

**PlatformIO**: `pio run -e default -t upload`, then `pio device monitor`.

Service console: the USB port, **115200 baud**, type `HELP`.

## 3. Hardware

| Signal | Connection |
|---|---|
| HMI | UART1, ESP TX **GPIO21** → HMI RX, ESP RX **GPIO20** ← HMI TX, 9600 baud |
| ADS1115 | I2C address 0x48, **SDA GPIO8, SCL GPIO9** ← *assumed, change in `config.h` if your PCB differs* |
| AIN0 | Hall angle sensor output, PGA ±4.096 V |
| AIN1 | float divider: 3.3 V — 510 Ω — **AIN1** — float sensor — GND, PGA ±2.048 V |
| AIN2 | GND (reference check) |
| AIN3 | 3.3 V (supply check + ratiometric correction) |

Recommended: a **100 kΩ pull-up from AIN0 to 3.3 V**, so a broken angle-sensor signal wire reads
~3.3 V and is reported as *RUDDER SENSOR OPEN* instead of floating at a random angle.

Float divider: V = 3.3 × R / (R + 510) → 0 Ω = 0.000 V, 190 Ω = 0.896 V (within the ±2.048 V range).
An open float wire pulls AIN1 to 3.3 V, which saturates the ADC at 2.048 V → *OPEN CIRCUIT*.

## 4. HMI page (TJC USART HMI editor)

| Control | Type | Driven with | Range |
|---|---|---|---|
| `z0` | pointer | `z0.val=<0..360>` | rudder meter |
| `z1` | pointer | `z1.val=<0..360>` | rudder on the boat graphic (own mapping, see §5) |
| `n0` | number | `n0.val=<-45..45>` | rudder angle in degrees |
| `n1` | number | `n1.val=<0..100>` | oil level % (set `N1_SHOWS_PERCENT 0` for level 1..13) |
| `j0` | progress bar | `j0.val=<0..100>` | oil tank level % |
| `t0` | text | `t0.txt="…"`, `t0.pco=<colour>` | status / alarm message (make `txt_maxl` ≥ 40) |
| buzzer | – | `beep <ms>` | alarm pattern |

Every instruction ends with `0xFF 0xFF 0xFF`. Updates are only sent when a value changes, and
everything is re-sent every 2 s anyway, which keeps traffic within what 9600 baud can carry.

**Optional (recommended):** in the main page's **Postinitialize Event** add

```
printh 52 44 59 FF FF FF
```

This sends `RDY` when the page has finished loading. See §6 for why.

## 5. Rudder angle → HMI pointer mapping

The sensor reading is converted to a rudder angle using the three calibration points
(each side has its own slope, so the result is exact at all three points):

| Sensor | Default voltage | Rudder |
|---|---|---|
| 135° | 1.2375 V | −45° |
| 180° | 1.6500 V | 0° |
| 225° | 2.0625 V | +45° |

The rudder angle is then mapped to the pointer value with two functions
(`mapPointerLeft()` / `mapPointerRight()` in `rai_logic.h`):

| Left side (negative) | | Right side (positive) | |
|---|---|---|---|
| −45° → **270** | 0° → **360** | 0° → **0** | +45° → **90** |

End to end: sensor 135° → z0 = 270, sensor 180° → z0 = 0, sensor 225° → z0 = 90. The mapping
comes from four parameters, all changeable at run time: `METER CENTRE 0`, `METER SCALE 2.0`
(pointer degrees per rudder degree), `METER DIR 1`, `METER LIMIT 45`.

**Pointer 2 (`z1`, boat graphic) has its own mapping** (`mapPointer2Left()` / `mapPointer2Right()`):

| Left side (negative) | | Right side (positive) | |
|---|---|---|---|
| −45° → **45** | 0° → **360** (= 0) | 0° → **0** | +45° → **315** |

It turns opposite to pointer 1, 1° per rudder degree, taking the short way across 0/360
(−1° → 1, +1° → 359). End to end: sensor 135° → z1 = 45, 180° → z1 = 0, 225° → z1 = 315.
The defaults are `P2_*` in `config.h`. They can be changed at run time with `METER2 LEFT|ZERO|RIGHT`
(or in RAI Config: *HMI meter & test → Pointer 2*), and are stored in flash under their own key.

## 6. Start-up synchronisation with the HMI

Controller and HMI power up together, but the HMI needs ~8 s before the meters exist. The firmware:

1. **Boot-sync phase (8 s):** every 250 ms it re-sends the defaults (pointers at centre, n0 = 0,
   n1/j0 = 0, t0 = `INITIALIZING...`). Each burst starts with `FF FF FF` to flush any partial
   instruction (the ESP32-C3 ROM prints boot text on GPIO21 at reset; this cleans up after it).
2. **Live phase:** real sensor values are sent. Alarms and the buzzer only start in this phase.

On top of the 8 s timer, as you asked for a more reliable method:

* **Ready handshake.** With the `printh 52 44 59 FF FF FF` line from §4 the HMI reports when its
  page is loaded, and the controller goes live 300 ms later instead of always waiting 8 s.
  Without that line the 8 s timer still works on its own.
* **Periodic full refresh.** Every value is re-sent every 2 s, so the screen recovers from any
  lost byte or glitch.
* **HMI reset detection.** If the HMI reboots on its own (brown-out, ESD), it sends its power-up
  message (`00 00 00 FF FF FF` / `88 FF FF FF`); the controller then restarts the boot-sync phase.
  A `RDY` received while live (page reloaded) triggers an immediate full refresh.
* `HOME` restarts the sync by hand.

## 7. Calibration procedure (USB console)

**Rudder** – centre first, then the two ends:

1. Put the rudder amidships (sensor 180°) → `CENTRE`. The HMI pointer moves to the centre (0°).
2. Put the rudder at +45° (sensor 225°) → `MAX`. The pointer moves to +45°.
3. Put the rudder at −45° (sensor 135°) → `MIN`. The pointer moves to −45°.

Each capture averages the last 32 readings (~0.6 s), is checked (not in the wire-fault zone, MAX/MIN
at least 50 mV from CENTRE), saved to flash, and pushed to the HMI immediately. Values can also be
typed in: `ANGLE CENTRE 1.652`. `DEFAULTS ANGLE` restores the ideal voltages.

**Float** – 13 levels, level 1 = empty, level 13 = full. Move the float to each step and type
`LEVEL 1` … `LEVEL 13` (or type a voltage: `LEVEL 5 0.312`). `LEVELS` prints the table.
Default table (ideal 0–190 Ω in 15.83 Ω steps, `FLOAT_LOW_OHMS_IS_EMPTY 1`):

| Level | 1 | 2 | 3 | 4 | 5 | 6 | 7 | 8 | 9 | 10 | 11 | 12 | 13 |
|---|---|---|---|---|---|---|---|---|---|---|---|---|---|
| Ω | 0 | 15.8 | 31.7 | 47.5 | 63.3 | 79.2 | 95.0 | 110.8 | 126.7 | 142.5 | 158.3 | 174.2 | 190 |
| V | 0.000 | 0.099 | 0.193 | 0.281 | 0.365 | 0.443 | 0.518 | 0.589 | 0.657 | 0.721 | 0.782 | 0.840 | 0.896 |

The level is the nearest calibrated voltage, with hysteresis (25 % of a step) and 1.5 s filtering,
so sloshing oil does not make the display flicker.

> ⚠️ **0 Ω vs short circuit.** If your sensor really reads 0 Ω at one end of its travel, that level
> is electrically identical to a shorted wire (0 V). The default `SHORTV` is 0.010 V (~1.5 Ω). Most
> real sensors plus wiring read a few ohms; calibrate level 1 and check it sits above `SHORTV`.
> If your sensor is 190 Ω when empty, set `FLOAT_LOW_OHMS_IS_EMPTY 0`.

**Ratiometric correction** (`RATIO ON`, default): the sensor voltages are scaled by
3.300 V / measured AIN3 (using AIN2 as zero), so a supply that is slightly off does not shift the
angle or the level. Calibration voltages are stored in this corrected scale; re-check the calibration
if you change `RATIO`.

## 8. Alarms and buzzer

| Alarm (t0 text) | Condition |
|---|---|
| ADC (ADS1115) NOT RESPONDING | I2C failures; retried every second |
| SUPPLY VOLTAGE LOW / HIGH | AIN3 outside 3.10–3.50 V |
| ADC GND REFERENCE FAULT | \|AIN2\| > 50 mV |
| RUDDER SENSOR OPEN / SHORT CIRCUIT | AIN0 > `ANGLE OPENV` (3.2 V) / < `ANGLE SHORTV` (0.1 V); the display holds the last good angle |
| RUDDER ANGLE OVER LIMIT | \|rudder\| > `ALARM RUDDER` (48°) |
| OIL SENSOR OPEN / SHORT CIRCUIT | AIN1 > `OPENV` (1.5 V) / < `SHORTV` (0.010 V); n1/j0 show 0 |
| LOW HYDRAULIC OIL LEVEL | level ≤ `ALARM LOWLEVEL` (2); 0 turns it off |

Alarms need 0.5 s to set and 1.5 s to clear (no chatter). Several alarms take turns in `t0` every 2 s
(red); with no alarm `t0` shows `SYSTEM OK` (green).

While any alarm is active the controller sends `beep <ON>` every ON+OFF ms, so the pattern repeats
until the alarm clears. Default ON 1000 ms / OFF 2000 ms (`config.h`). Change it at run time:
`BUZZER 1000 2000`, `BUZZER ON 500`, `BUZZER OFF 1500`. The new timing applies at once and is saved.
`ACK` silences the alarms active now (a new alarm sounds again); `BUZZER DISABLE` mutes the buzzer.

## 9. Serial commands

```
========================= COMMANDS =========================
RUDDER CALIBRATION (put the sensor in position first)
  CENTRE | CENTER | SET 0   record current position as 0   (sensor 180 deg)
  MAX | SET +45             record current position as +45 (sensor 225 deg)
  MIN | SET -45             record current position as -45 (sensor 135 deg)
  ANGLE CENTRE|MAX|MIN <V>  type in a calibration voltage
  ANGLE SHORTV|OPENV <V>    rudder sensor wire-fault thresholds
  DEFAULTS ANGLE            restore default rudder calibration
FLOAT SENSOR CALIBRATION (13 levels, 1 = empty, 13 = full)
  LEVEL <n>                 record current float voltage as level n (1..13)
  LEVEL <n> <V>             type in the voltage for level n
  LEVELS                    list all level voltages
  SHORTV <V> / OPENV <V>    wire fault thresholds
  DEFAULTS LEVEL            restore default level table
METER / GUI  (HMI pointers z0 + z1)
  METER                     show the pointer mapping
  METER CENTRE <deg>        pointer value for rudder 0 (default 0 = 360)
  METER SCALE <x>           pointer deg per rudder deg (default 2.0)
  METER DIR <1|-1>          reverse pointer direction
  METER LIMIT <deg>         clamp displayed rudder angle (default 45)
  DEFAULTS METER            restore default pointer mapping
  METER2                    show the pointer 2 (z1, boat graphic) mapping
  METER2 LEFT <val>         z1 value at -45 deg (default 45)
  METER2 ZERO <val>         z1 value at 0 deg (default 0 = 360)
  METER2 RIGHT <val>        z1 value at +45 deg (default 315)
  DEFAULTS METER2           restore default pointer 2 mapping
  HOME                      re-synchronise the HMI (re-send everything)
  TEST GUI <deg>            show a fixed rudder angle -45..+45 (manual test)
  SWEEP                     continuous full-scale sweep test
  AUTO                      back to normal rudder tracking
ALARMS / BUZZER (HMI built-in buzzer)
  BUZZER                    show buzzer settings
  BUZZER <on_ms> <off_ms>   set ON and OFF time, e.g. BUZZER 1000 2000
  BUZZER ON <ms>            set ON time
  BUZZER OFF <ms>           set OFF time
  BUZZER ENABLE | DISABLE   switch the alarm buzzer on / off
  BUZZER TEST               one beep with the current ON time
  ACK                       silence the buzzer for the alarms active now
  ALARM RUDDER <deg>        rudder over-limit alarm threshold (default 48)
  ALARM LOWLEVEL <n>        low oil alarm at level <= n (0 = off, default 2)
  ALARMS                    list active alarms
GENERAL
  STATUS | S                detailed status
  RAW                       raw ADC pin voltages
  MON ON|OFF|<ms>           periodic status line
  RATIO ON|OFF              VDD (AIN3) ratiometric correction
  SAVE | LOAD               store / reload settings (changes auto-save)
  DEFAULTS ALL              factory defaults for everything
  HELP | ?                  this list
============================================================
```

The meter commands were adapted from the analogue-needle version for the HMI pointers: the
defaults are now centre 0 / scale 2.0, which gives the 270–360 / 0–90 mapping above, and `HOME`
re-synchronises the HMI because there is no needle stop to home against. Every setting change is
saved to flash straight away; `SAVE` exists for completeness.

## 10. Windows configuration tool (RAI Config)

`tools/rai_config/dist/RAI-Config.exe` gives every command above a button or field. It has a live
rudder gauge and oil level bar, guided calibration, backup/restore, a calibration report and a
colour-coded console. See [tools/rai_config/README.md](tools/rai_config/README.md).

## 11. Tests

```bash
sh test/run_tests.sh
```
