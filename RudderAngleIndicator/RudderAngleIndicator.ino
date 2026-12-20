// =============================================================================
//  Digital Rudder Angle Indicator + Hydraulic Oil Level Indicator
//  ESP32-C3 + ADS1115 + TJC X2 4.3" HMI (TJC8048X243_011N_I, 800x480)
//
//  >>> Select the product (Option 1 / Option 2) in config.h -> BUILD_OPTION <<<
//
//  Service / calibration console: USB serial, 115200 baud, type HELP.
//
//  Files:
//    config.h      all build-time settings (product option, pins, defaults)
//    rai_logic.h   angle / pointer / float-level maths (unit-tested on a PC)
//    app.cpp       sampling, filtering, alarms, buzzer, display
//    hmi.cpp       TJC HMI protocol + start-up synchronisation
//    console.cpp   serial calibration / configuration commands
//    settings.cpp  calibration storage in flash (NVS)
//    ads1115.cpp   non-blocking ADS1115 driver
// =============================================================================
#include "app.h"

void setup() { appSetup(); }

void loop() { appLoop(); }
