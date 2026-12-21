// =============================================================================
//  config.h  -  BUILD-TIME CONFIGURATION
//  Digital Rudder Angle Indicator + Hydraulic Oil Level Indicator
//  ESP32-C3  +  ADS1115 (16-bit, I2C)  +  TJC X2 HMI (TJC8048X243_011N_I, 800x480)
//
//  Everything a user is expected to change before compiling lives in this file.
//  Values marked "(runtime)" are only the FACTORY DEFAULTS: they can be changed
//  later over the USB serial console and are stored in flash (NVS).
// =============================================================================
#pragma once

// -----------------------------------------------------------------------------
//  1. PRODUCT BUILD OPTION   <<< CHANGE THIS LINE TO SELECT THE PRODUCT >>>
// -----------------------------------------------------------------------------
//  BUILD_OPTION_RAI_ONLY     Option 1: Rudder Angle Indicator only.
//                            The hydraulic oil level function is compiled OUT:
//                            AIN1 is not sampled, n1/j0 are not driven, oil
//                            alarms never fire, LEVEL commands are refused.
//  BUILD_OPTION_RAI_AND_OIL  Option 2: Rudder Angle Indicator + Hydraulic Oil
//                            Level Indicator, both fully operational.
//
//  This is deliberately NOT changeable over the serial port.
// -----------------------------------------------------------------------------
#define BUILD_OPTION_RAI_ONLY     1
#define BUILD_OPTION_RAI_AND_OIL  2

#ifndef BUILD_OPTION                      // (PlatformIO envs may pass -DBUILD_OPTION=x)
#define BUILD_OPTION  BUILD_OPTION_RAI_AND_OIL
#endif

#if   BUILD_OPTION == BUILD_OPTION_RAI_ONLY
  #define FEATURE_OIL_LEVEL   0
  #define BUILD_OPTION_NAME   "OPTION 1 - RUDDER ANGLE INDICATOR ONLY"
#elif BUILD_OPTION == BUILD_OPTION_RAI_AND_OIL
  #define FEATURE_OIL_LEVEL   1
  #define BUILD_OPTION_NAME   "OPTION 2 - RUDDER ANGLE + HYDRAULIC OIL LEVEL"
#else
  #error "BUILD_OPTION must be BUILD_OPTION_RAI_ONLY or BUILD_OPTION_RAI_AND_OIL"
#endif

// In Option 1 the oil widgets (n1, j0) still exist on the HMI page. When this is
// 1 the controller hides them with "vis n1,0" / "vis j0,0".
#define HIDE_OIL_WIDGETS_IN_RAI_ONLY   1

#define FIRMWARE_VERSION  "1.0.0"

// -----------------------------------------------------------------------------
//  2. PINS
// -----------------------------------------------------------------------------
// HMI on UART1 (fixed by the hardware design)
#define HMI_UART_NUM     1
#define HMI_TX_PIN       21
#define HMI_RX_PIN       20
#define HMI_BAUD         9600

// I2C to the ADS1115.  >>> Confirm these against your PCB. <<<
// (GPIO8/GPIO9 are the usual I2C pins on ESP32-C3 boards.)
#define I2C_SDA_PIN      8
#define I2C_SCL_PIN      9
#define I2C_CLOCK_HZ     400000

// Service console = native USB-CDC "Serial" (115200 baud)
#define CONSOLE_BAUD     115200

// -----------------------------------------------------------------------------
//  3. ADS1115
// -----------------------------------------------------------------------------
#define ADS1115_I2C_ADDR   0x48          // ADDR pin to GND

// Channel use (fixed by the hardware design)
#define CH_ANGLE   0   // AIN0  Hall angle sensor          PGA +/-4.096 V
#define CH_FLOAT   1   // AIN1  float sensor divider       PGA +/-2.048 V
#define CH_GND     2   // AIN2  tied to GND   (reference check)
#define CH_VDD     3   // AIN3  tied to 3.3 V (reference check / ratiometric)

// Data rate used for every conversion: 250 SPS (~4 ms per conversion).
// A full AIN0..AIN3 scan takes ~20 ms -> each channel updated at ~50 Hz.
#define ADS_DATA_RATE_SPS  250

// -----------------------------------------------------------------------------
//  4. SUPPLY / REFERENCE CHECKS
// -----------------------------------------------------------------------------
#define VDD_NOMINAL_V       3.300f
#define VDD_MIN_OK_V        3.10f        // below -> "SUPPLY LOW" alarm
#define VDD_MAX_OK_V        3.50f        // above -> "SUPPLY HIGH" alarm
#define GND_REF_MAX_V       0.050f       // |AIN2| above -> "ADC REF FAULT" alarm
#define DEFAULT_RATIO_ON    true         // (runtime) ratiometric correction via AIN3

// -----------------------------------------------------------------------------
//  5. RUDDER ANGLE SENSOR  (Hall, 0..360 deg  ->  0..3.3 V)
// -----------------------------------------------------------------------------
//  Sensor 180 deg = rudder   0 deg (centre)
//  Sensor 225 deg = rudder +45 deg
//  Sensor 135 deg = rudder -45 deg
//  Default calibration voltages = ideal sensor (V = deg / 360 * 3.3 V)  (runtime)
#define SENSOR_FULL_SCALE_DEG   360.0f
#define DEFAULT_ANGLE_CENTRE_V  (180.0f / SENSOR_FULL_SCALE_DEG * VDD_NOMINAL_V)  // 1.6500 V
#define DEFAULT_ANGLE_MAX_V     (225.0f / SENSOR_FULL_SCALE_DEG * VDD_NOMINAL_V)  // 2.0625 V (+45)
#define DEFAULT_ANGLE_MIN_V     (135.0f / SENSOR_FULL_SCALE_DEG * VDD_NOMINAL_V)  // 1.2375 V (-45)
#define CAL_RUDDER_DEG          45.0f    // the MAX / MIN calibration points are +/-45 deg

// Wire-fault window for the Hall sensor (runtime). The working range is only
// ~1.24..2.06 V, so a reading pinned to a rail means a wiring fault.
// Fit a 100 k pull-up (AIN0 -> 3.3 V) so a broken signal wire reads ~3.3 V.
#define DEFAULT_ANGLE_SHORT_V   0.100f   // below -> "RUDDER SENSOR SHORT"
#define DEFAULT_ANGLE_OPEN_V    3.200f   // above -> "RUDDER SENSOR OPEN"

// Filtering of the rudder angle (exponential moving average time constant)
#define ANGLE_FILTER_TAU_MS     120

// Rudder over-limit alarm (runtime): |rudder| greater than this -> alarm
#define DEFAULT_RUDDER_ALARM_DEG  48.0f

// -----------------------------------------------------------------------------
//  6. HMI POINTER MAPPING (z0 = rudder meter, z1 = rudder on the boat image)
// -----------------------------------------------------------------------------
//  Left side  (negative rudder):  -45 deg -> 270 ,  0 deg -> 360
//  Right side (positive rudder):    0 deg ->   0 , +45 deg ->  90
//  These follow from: pointer = CENTRE + DIR * SCALE * rudder (wrapped 0..360)
//  with CENTRE = 0 (=360), SCALE = 2.0, DIR = +1, LIMIT = 45.   (runtime)
#define DEFAULT_METER_CENTRE    0.0f     // pointer value at rudder 0
#define DEFAULT_METER_SCALE     2.0f     // pointer degrees per rudder degree
#define DEFAULT_METER_DIR       1        // +1 normal, -1 reversed
#define DEFAULT_METER_LIMIT     45.0f    // displayed rudder angle is clamped to +/-LIMIT

// Pointer 2 (z1, rudder on the boat graphic) has its OWN mapping:
//  Left side  (negative rudder):  -45 deg ->  45 ,  0 deg -> 360 (= 0)
//  Right side (positive rudder):    0 deg ->   0 , +45 deg -> 315
//  i.e. it turns opposite to pointer 1, 1 pointer degree per rudder degree,
//  taking the short way across 0/360 (-1 deg -> 1, +1 deg -> 359).
// Set POINTER2_SAME_AS_POINTER1 to 1 to make z1 copy z0 again.
#define POINTER2_SAME_AS_POINTER1  0
#define P2_RUDDER_SPAN_DEG   45.0f   // rudder angle of the end points below
#define P2_LEFT_END_OUT      45.0f   // pointer 2 value at -45 deg
#define P2_RIGHT_END_OUT    315.0f   // pointer 2 value at +45 deg
#define P2_ZERO_OUT           0.0f   // pointer 2 value at 0 deg (0 = 360)

// -----------------------------------------------------------------------------
//  7. HYDRAULIC OIL FLOAT SENSOR  (0..190 ohm, 13 levels)
// -----------------------------------------------------------------------------
//  Circuit:  3.3 V --[510 R]--+-- AIN1          V = VDD * R / (R + 510)
//                             |
//                        float sensor           0 R -> 0.000 V, 190 R -> 0.896 V
//                             |
//                            GND
#define FLOAT_LEVELS            13
#define FLOAT_PULLUP_OHMS       510.0f
#define FLOAT_SENSOR_MAX_OHMS   190.0f

// Level 1 = EMPTY (0 %), level 13 = FULL (100 %).
// 1: sensor is 0 ohm when EMPTY and 190 ohm when FULL (EU style)
// 0: sensor is 190 ohm when EMPTY and 0 ohm when FULL
#define FLOAT_LOW_OHMS_IS_EMPTY  1

// Wire-fault thresholds (runtime).
//  Open : AIN1 is pulled to 3.3 V, which saturates the +/-2.048 V range (reads 2.048 V)
//  Short: AIN1 reads ~0 V
//  NOTE: if your sensor truly reads 0 ohm at one end of its travel, that level
//  is electrically identical to a shorted wire. Calibrate level 1 and check it
//  sits above SHORTV, or lower SHORTV.
#define DEFAULT_FLOAT_SHORT_V   0.010f   // below -> "OIL SENSOR SHORT CIRCUIT"
#define DEFAULT_FLOAT_OPEN_V    1.500f   // above -> "OIL SENSOR OPEN CIRCUIT"

// Low oil alarm (runtime): level at or below this -> "LOW OIL LEVEL". 0 = off.
#define DEFAULT_LOW_LEVEL_ALARM  2

// Oil sloshes: heavy filtering + hysteresis between levels
#define FLOAT_FILTER_TAU_MS      1500
#define FLOAT_LEVEL_HYSTERESIS   0.25f   // fraction of one level step

// What n1 shows: 0 = level number (1..13), 1 = percent (0..100)
#define N1_SHOWS_PERCENT         1

// -----------------------------------------------------------------------------
//  8. ALARMS / BUZZER (the HMI's built-in buzzer, "beep <ms>")
// -----------------------------------------------------------------------------
#define DEFAULT_BUZZER_ON_MS     1000    // (runtime)  BUZZER ON <ms>
#define DEFAULT_BUZZER_OFF_MS    2000    // (runtime)  BUZZER OFF <ms>
#define DEFAULT_BUZZER_ENABLED   true    // (runtime)  BUZZER ENABLE|DISABLE
#define BUZZER_MIN_MS            50
#define BUZZER_MAX_MS            60000

// A fault must be present this long before it is raised, and absent this long
// before it is cleared (stops flicker / chatter).
#define ALARM_SET_DELAY_MS       500
#define ALARM_CLEAR_DELAY_MS     1500

// t0 behaviour
#define T0_OK_TEXT               "SYSTEM OK"
#define T0_ROTATE_MS             2000    // several alarms -> rotate the messages
#define T0_USE_COLOURS           1       // set t0.pco red/green with the message
#define T0_COLOUR_ALARM          63488   // RGB565 red
#define T0_COLOUR_OK             2016    // RGB565 green
#define T0_COLOUR_INFO           65504   // RGB565 yellow

// -----------------------------------------------------------------------------
//  9. HMI START-UP SYNCHRONISATION
// -----------------------------------------------------------------------------
//  The HMI needs ~8 s to boot. During that window the controller keeps
//  re-sending the default values; after it, live data is sent.
//  Extra robustness (see README):
//   - If the HMI reports it has (re)booted (0x00 0x00 0x00 FF FF FF or 0x88 FF FF FF),
//     the controller restarts the sync window.
//   - Optional handshake: put   printh 52 44 59 FF FF FF   ("RDY") in the HMI
//     page's "Postinitialize Event". When received, the controller goes live at
//     once instead of waiting the full 8 s.
//   - After going live, every value is re-sent every HMI_REFRESH_ALL_MS, so the
//     display self-heals after any glitch even without the handshake.
#define HMI_BOOT_TIME_MS         8000
#define HMI_BOOT_RESEND_MS       250
#define HMI_READY_SETTLE_MS      300     // after "RDY"/0x88, wait this before going live
#define HMI_RESYNC_ON_HMI_RESET  1

#define HMI_ANGLE_UPDATE_MS      100     // max rate of z0/z1/n0 updates
#define HMI_OIL_UPDATE_MS        500     // max rate of n1/j0 updates
#define HMI_REFRESH_ALL_MS       2000    // re-send everything (self-healing)

// Default values shown while the HMI is booting
#define BOOT_DEFAULT_RUDDER_DEG  0
#define BOOT_DEFAULT_OIL_VALUE   0
#define BOOT_TEXT                "INITIALIZING..."

// -----------------------------------------------------------------------------
//  10. CONSOLE
// -----------------------------------------------------------------------------
#define DEFAULT_MON_MS           0       // periodic status line, 0 = off (runtime)
#define CAPTURE_AVG_SAMPLES      32      // samples averaged by CENTRE/MAX/MIN/LEVEL n
