// =============================================================================
//  parse_patterns.h  -  sscanf patterns for the firmware console output
//  Each pattern matches one line printed by RudderAngleIndicator/console.cpp.
//  Shared with test/test_configurator_parse.cpp so they are unit-tested.
//  (A space in a pattern matches any amount of white space.)
// =============================================================================
#pragma once

#define PAT_UPTIME         "Uptime %lu s HMI %31s"
#define PAT_SUPPLY         "Supply AIN3 %f V GND AIN2 %f V ratio %31s"
#define PAT_SENSOR         "Sensor %f V (~%f deg sensor) rudder %f deg"
#define PAT_FLOAT          "Float %f V (~%f ohm) level %d/%d %d"
#define PAT_RUDDER_CAL     "Rudder cal: CENTRE %f V | MAX(+%*f) %f V | MIN(-%*f) %f V"
#define PAT_RUDDER_WIRE    "Rudder wire fault: SHORT < %f V, OPEN > %f V over-limit alarm > %f deg"
#define PAT_METER          "Meter: centre %f scale %f dir %d limit %f"
#define PAT_LEVEL_ROW      "%d %f %f %d %%"
#define PAT_LEVEL_SET      "LEVEL %d %31s = %f V"
#define PAT_FLOAT_WIRE     "Wire fault: SHORT < %f V, OPEN > %f V low-level alarm at level <= %d"
#define PAT_BUZZER_STATUS  "BUZZER %31s ON %lu ms / OFF %lu ms"
#define PAT_BUZZER_SHOW    "Buzzer %31[A-Z]: ON %lu ms, OFF %lu ms"
#define PAT_RATIO_QUERY    "Ratio correction is %31s"
#define PAT_RATIO_SET      "Ratiometric correction %31s"
#define PAT_MON_EVERY      "Monitor every %lu ms"
