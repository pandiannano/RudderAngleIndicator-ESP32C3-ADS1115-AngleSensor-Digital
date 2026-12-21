"""Tests for tools/rai_config/rai_protocol.py.

Sample device lines are produced with the firmware's own printf format strings,
copied from RudderAngleIndicator/console.cpp and app.cpp. test_formats_still_in_firmware
fails if any of them changes, so the configuration tool cannot silently drift
away from the firmware.

Run:  python -m pytest test/
"""
import json
import os
import sys

import pytest

HERE = os.path.dirname(os.path.abspath(__file__))
ROOT = os.path.dirname(HERE)
sys.path.insert(0, os.path.join(ROOT, "tools", "rai_config"))
import rai_protocol as rp  # noqa: E402

# (file, printf format) exactly as in the firmware sources
FW = {
    "cal": ("console.cpp", "  Rudder cal: CENTRE %.4f V | MAX(+%.0f) %.4f V | MIN(-%.0f) %.4f V\n"),
    "ang_wire": ("console.cpp", "  Rudder wire fault: SHORT < %.3f V, OPEN > %.3f V   over-limit alarm > %.1f deg\n"),
    "meter": ("console.cpp", "  Meter: centre %.1f  scale %.2f  dir %+d  limit %.1f deg\n"),
    "meter2": ("console.cpp", "  Meter2: left %.1f  zero %.1f  right %.1f  span %.0f deg\n"),
    "level_row": ("console.cpp", "  %3d   %.4f  %7.1f   %3d %%%s\n"),
    "float_wire": ("console.cpp", "  Wire fault: SHORT < %.3f V, OPEN > %.3f V   low-level alarm at level <= %u%s\n"),
    "firmware": ("console.cpp", "Firmware %s   %s\n"),
    "uptime": ("console.cpp", "Uptime %lu s   HMI %s (%lu ms)   last HMI event: %s\n"),
    "supply": ("console.cpp", "Supply AIN3 %.4f V   GND AIN2 %.4f V   ratio %s   ADC %s\n"),
    "sensor": ("console.cpp", "  Sensor %.4f V (~%.1f deg sensor)   rudder %+.2f deg   shown %+.1f deg   mode %s\n"),
    "hmi_vals": ("console.cpp", "  HMI  z0=%d  z1=%d  n0=%d\n"),
    "float": ("console.cpp", "  Float %.4f V (~%.1f ohm)   level %d/%d   %d %%%s\n"),
    "buz_status": ("console.cpp", "BUZZER  %s   ON %lu ms / OFF %lu ms\n"),
    "buz_show": ("console.cpp", "Buzzer %s: ON %lu ms, OFF %lu ms (repeats while an alarm is active)\n"),
    "alarm_item": ("console.cpp", "  ALARM: %s%s\n"),
    "mon1": ("console.cpp", "[MON] V0=%.4f rud=%+6.2f z0=%3d n0=%+3d"),
    "mon2": ("console.cpp", " | V1=%.4f R=%.1f L=%d %d%%"),
    "mon3": ("console.cpp", " | VDD=%.3f | HMI %s | alarms %d\n"),
    "raw_head": ("console.cpp", "ADS1115 %s, %lu errors, ratio %s\n"),
    "raw_ch": ("console.cpp", "  %s : raw %6d cnt  %.4f V   corrected %.4f V   filtered %.4f V   avg %.4f V\n"),
    "test": ("console.cpp", "TEST: rudder %+.1f deg -> z0=%d z1=%d n0=%d  (AUTO to exit)\n"),
    "level_set": ("console.cpp", "LEVEL %d %s = %.4f V (~%.1f ohm)\n"),
    "ratio_q": ("console.cpp", "Ratio correction is %s\n"),
    "ratio_set": ("console.cpp", "Ratiometric correction %s (re-check calibration after changing this)\n"),
    "alarm_raised": ("app.cpp", "ALARM  : %s\n"),
    "alarm_cleared": ("app.cpp", "CLEARED: %s\n"),
}


def fw(key, *args):
    """Format like the firmware's printf (C %lu/%u -> Python %d)."""
    f = FW[key][1].replace("%lu", "%d").replace("%u", "%d")
    return f % args


def test_formats_still_in_firmware():
    src = {}
    for name in ("console.cpp", "app.cpp"):
        with open(os.path.join(ROOT, "RudderAngleIndicator", name), encoding="utf-8") as f:
            src[name] = f.read()
    missing = []
    for key, (fname, fmt) in FW.items():
        literal = fmt.replace("\n", "\\n")
        if literal not in src[fname]:
            missing.append(f"{key}: {fmt!r} not found in {fname}")
    assert not missing, "Firmware output changed - update rai_protocol.py:\n" + "\n".join(missing)


def feed(st, *lines):
    ev = set()
    for line in lines:
        for part in line.split("\n"):
            ev |= rp.parse_line(part, st)
    return ev


# ---------------------------------------------------------------- live line
def test_mon_line_option2():
    st = rp.DeviceState()
    line = fw("mon1", 1.72, 8.73, 17, 9) + fw("mon2", 0.518, 95.0, 7, 50) + fw("mon3", 3.301, "live", 1)
    assert feed(st, line) == {"live"}
    assert st.sensor_v == pytest.approx(1.72) and st.rudder == pytest.approx(8.73)
    assert (st.z0, st.n0) == (17, 9)
    assert (st.level, st.percent) == (7, 50) and st.float_v == pytest.approx(0.518)
    assert st.vdd == pytest.approx(3.301) and st.hmi == "LIVE" and st.alarm_count == 1
    assert st.option == 2 and not st.oil_fault


def test_mon_line_option1_negative_and_fault():
    st = rp.DeviceState()
    feed(st, fw("mon1", 1.30, -38.18, 284, -38) + fw("mon3", 3.299, "sync", 0))
    assert st.rudder == pytest.approx(-38.18) and st.n0 == -38 and st.hmi == "SYNC"
    assert st.option == 1 and st.level is None
    st2 = rp.DeviceState()
    feed(st2, fw("mon1", 1.65, 0, 0, 0) + fw("mon2", 2.048, float("inf"), 0, 0) + fw("mon3", 3.3, "live", 2))
    assert st2.level == 0 and st2.oil_fault and st2.float_ohm == float("inf")


# ---------------------------------------------------------------- STATUS block
def test_status_block():
    st = rp.DeviceState()
    st.alarms["OLD"] = False
    feed(st,
         "------------------------------ STATUS ------------------------------",
         fw("firmware", "1.0.0", "OPTION 2 - RUDDER ANGLE + HYDRAULIC OIL LEVEL"),
         fw("uptime", 42, "LIVE", 34000, "live: boot timer"),
         fw("supply", 3.3012, 0.0004, "ON", "OK"),
         fw("sensor", 1.72, 187.6, 7.63, 7.6, "AUTO"),
         fw("hmi_vals", 15, 15, 8),
         fw("cal", 1.6512, 45.0, 2.0633, 45.0, 1.2371),
         fw("ang_wire", 0.1, 3.2, 48.0),
         fw("meter", 0.0, 2.0, -1, 45.0),
         fw("float", 0.518, 95.0, 7, 13, 50, ""),
         fw("level_row", 1, 0.0, 0.0, 0, ""),
         fw("level_row", 7, 0.518, 95.0, 50, "   <== now"),
         fw("level_row", 13, 0.8957, 190.0, 100, ""),
         fw("float_wire", 0.010, 1.5, 2, ""),
         fw("buz_status", "enabled", 1000, 2000),
         fw("alarm_item", "LOW HYDRAULIC OIL LEVEL", " (acknowledged)"))
    assert st.firmware == "1.0.0" and st.option == 2
    assert st.uptime_s == 42 and st.hmi == "LIVE"
    assert st.vdd == pytest.approx(3.3012) and st.ratio is True and st.adc_ok is True
    assert st.rudder == pytest.approx(7.63) and st.mode == "AUTO" and st.sensor_deg == pytest.approx(187.6)
    assert (st.z0, st.z1, st.n0) == (15, 15, 8)
    assert (st.cal_centre, st.cal_max, st.cal_min) == pytest.approx((1.6512, 2.0633, 1.2371))
    assert (st.ang_short, st.ang_open, st.rudder_alarm) == pytest.approx((0.1, 3.2, 48.0))
    assert (st.meter_centre, st.meter_scale, st.meter_dir, st.meter_limit) == (0.0, 2.0, -1, 45.0)
    assert st.levels[0] == 0.0 and st.levels[6] == pytest.approx(0.518) and st.levels[12] == pytest.approx(0.8957)
    assert st.level == 7
    assert (st.float_short, st.float_open, st.low_level) == pytest.approx((0.010, 1.5, 2))
    assert (st.buz_enabled, st.buz_on, st.buz_off) == (True, 1000, 2000)
    assert st.alarms == {"LOW HYDRAULIC OIL LEVEL": True}   # "OLD" cleared by the header


def test_status_mode_with_space_and_oil_disabled():
    st = rp.DeviceState()
    feed(st, fw("sensor", 1.30, 141.8, -38.18, -38.2, "TEST GUI"), "HYDRAULIC OIL: disabled in this build (Option 1)")
    assert st.mode == "TEST GUI" and st.option == 1 and not st.oil_enabled


def test_float_wire_fault_and_low_level_off():
    st = rp.DeviceState()
    feed(st, fw("float", 2.048, float("inf"), 0, 13, 0, "   WIRE FAULT"), fw("float_wire", 0.01, 1.5, 0, " (off)"))
    assert st.oil_fault and st.level == 0 and st.low_level == 0


def test_header_and_mon_are_not_level_rows():
    st = rp.DeviceState()
    assert "levels" not in feed(st, "  Level  Volts    ~Ohms   Percent")
    assert all(v is None for v in st.levels)


# ---------------------------------------------------------------- other replies
def test_buzzer_show_and_alarm_events():
    st = rp.DeviceState()
    feed(st, fw("buz_show", "DISABLED", 500, 1500))
    assert (st.buz_enabled, st.buz_on, st.buz_off) == (False, 500, 1500)
    assert "alarm_raised" in feed(st, fw("alarm_raised", "RUDDER ANGLE OVER LIMIT"))
    assert st.alarms == {"RUDDER ANGLE OVER LIMIT": False} and st.alarm_count == 1
    feed(st, "Alarms acknowledged - buzzer silenced until a new alarm occurs.")
    assert st.alarms["RUDDER ANGLE OVER LIMIT"] is True
    feed(st, fw("alarm_cleared", "RUDDER ANGLE OVER LIMIT"))
    assert st.alarms == {} and st.alarm_count == 0
    st.alarms["X"] = False
    feed(st, "  No active alarms.")
    assert st.alarms == {}


def test_raw_test_ratio_monitor_level_set():
    st = rp.DeviceState()
    feed(st, fw("raw_head", "OK", 3, "OFF"),
         fw("raw_ch", "AIN0 angle", 13762, 1.7203, 1.7203, 1.7201, 1.7200),
         "  AIN1 float : (not used in this build)")
    assert st.adc_ok and st.adc_errors == 3 and st.ratio is False
    assert st.raw[0]["raw"] == 13762 and st.raw[0]["avg"] == pytest.approx(1.72) and st.raw[1] is None
    feed(st, fw("test", -20.0, 320, 320, -20))
    assert st.mode == "TEST GUI" and st.z0 == 320 and st.n0 == -20
    feed(st, "SWEEP running: 0 -> +limit -> -limit -> 0 every 8 s (AUTO to exit)")
    assert st.mode == "SWEEP"
    feed(st, "AUTO: normal rudder tracking.")
    assert st.mode == "AUTO"
    feed(st, fw("ratio_set", "ON"))
    assert st.ratio is True
    feed(st, fw("ratio_q", "OFF"))
    assert st.ratio is False
    feed(st, "Monitor every 500 ms")
    assert st.mon_ms == 500
    feed(st, "Monitor OFF")
    assert st.mon_ms == 0
    feed(st, fw("level_set", 5, "recorded", 0.365, 63.3))   # informational; table comes via LEVELS
    assert rp.classify(fw("level_set", 5, "recorded", 0.365, 63.3)) == "ok"


def test_banner_marks_reboot():
    st = rp.DeviceState()
    ev = feed(st, " Digital Rudder Angle Indicator  fw 1.0.0", " OPTION 1 - RUDDER ANGLE INDICATOR ONLY")
    assert "reboot" in ev and st.firmware == "1.0.0" and st.option == 1


def test_classify():
    assert rp.classify("ERROR: voltage must be 0..4.0 V") == "err"
    assert rp.classify("Unknown command 'X' - type HELP") == "err"
    assert rp.classify("Saved to flash.") == "ok"
    assert rp.classify("ALARM  : X") == "alarm"
    assert rp.classify("> STATUS") == "echo"
    assert rp.classify("[MON] V0=1") == "live"


# ---------------------------------------------------------------- commands
def test_command_builders():
    assert rp.cmd_angle("CENTRE", "1,6512") == "ANGLE CENTRE 1.6512"
    assert rp.cmd_angle("OPENV", "3.2") == "ANGLE OPENV 3.200"
    assert rp.cmd_level(5, " 0.365 ") == "LEVEL 5 0.3650"
    assert rp.cmd_float_thresh("SHORTV", "0.01") == "SHORTV 0.010"
    assert rp.cmd_meter("SCALE", "2") == "METER SCALE 2.00"
    assert rp.cmd_meter("LIMIT", "45") == "METER LIMIT 45"
    assert rp.cmd_buzzer("1000", "2000") == "BUZZER 1000 2000"
    assert rp.cmd_rudder_alarm("48") == "ALARM RUDDER 48.0"
    assert rp.cmd_low_level(0) == "ALARM LOWLEVEL 0"
    assert rp.cmd_test(60, 45) == "TEST GUI 45.0"
    assert rp.cmd_mon("500") == "MON 500"
    for bad in (lambda: rp.cmd_angle("MAX", "abc"), lambda: rp.cmd_angle("MAX", "4.5"),
                lambda: rp.cmd_level(1, "2.5"), lambda: rp.cmd_meter("SCALE", "9"),
                lambda: rp.cmd_buzzer("10", "2000"), lambda: rp.cmd_low_level(14), lambda: rp.cmd_mon("50")):
        with pytest.raises(ValueError):
            bad()


def test_pointer_preview_matches_firmware_mapping():
    p = lambda r, c=0.0, s=2.0, d=1, lim=45.0: rp.pointer_value(r, c, s, d, lim)
    assert (p(-45), p(-1), p(0), p(1), p(45)) == (270, 358, 0, 2, 90)
    assert (p(45, d=-1), p(-45, d=-1)) == (270, 90)
    assert (p(0, c=180, s=1), p(45, c=180, s=1), p(-45, c=180, s=1)) == (180, 225, 135)


def test_pointer2_parse_command_and_preview():
    st = rp.DeviceState()
    assert feed(st, fw("meter2", 45.0, 0.0, 315.0, 45.0)) == {"settings"}
    assert (st.p2_left, st.p2_zero, st.p2_right) == (45.0, 0.0, 315.0)
    assert rp.cmd_meter2("LEFT", "45") == "METER2 LEFT 45.0"
    assert rp.cmd_meter2("RIGHT", "315,5") == "METER2 RIGHT 315.5"
    with pytest.raises(ValueError):
        rp.cmd_meter2("ZERO", "400")
    p = lambda r, lim=45.0: rp.pointer2_value(r, 45, 0, 315, lim)
    assert (p(-45), p(-20), p(-1), p(0), p(1), p(20), p(45)) == (45, 20, 1, 0, 359, 340, 315)
    assert (p(60), p(-60), p(40, lim=30)) == (315, 45, 330)


def test_default_levels():
    assert rp.default_level_volts(1) == 0.0
    assert rp.default_level_volts(13) == pytest.approx(0.8957, abs=1e-4)
    assert rp.default_level_volts(1, low_ohms_is_empty=False) == pytest.approx(0.8957, abs=1e-4)
    assert rp.level_percent(7) == 50


# ---------------------------------------------------------------- backup / restore
def full_state(option=2):
    st = rp.DeviceState(option=option, firmware="1.0.0")
    for k, v in rp.DEFAULTS.items():
        setattr(st, k, v)
    st.levels = [rp.default_level_volts(n) for n in range(1, 14)]
    return st


def test_backup_roundtrip_and_restore_order(tmp_path):
    st = full_state()
    path = tmp_path / "b.json"
    rp.save_backup(str(path), st)
    d = rp.load_backup(str(path))
    assert d["settings"]["levels"][12] == pytest.approx(0.8957, abs=1e-4)
    cmds = rp.restore_commands(d["settings"], oil_enabled=True)
    # thresholds before points, centre before max/min, float thresholds before levels
    assert cmds.index("ANGLE SHORTV 0.100") < cmds.index("ANGLE CENTRE 1.6500") < cmds.index("ANGLE MAX 2.0625")
    assert cmds.index("SHORTV 0.010") < cmds.index("LEVEL 1 0.0000")
    assert "BUZZER 1000 2000" in cmds and "BUZZER ENABLE" in cmds and "RATIO ON" in cmds
    assert len([c for c in cmds if c.startswith("LEVEL ")]) == 13
    assert rp.compare_with_backup(d["settings"], st, True) == []
    st.cal_max = 2.1
    st.levels[3] = 0.5
    diffs = rp.compare_with_backup(d["settings"], st, True)
    assert any("Rudder MAX" in x for x in diffs) and any("Level 4" in x for x in diffs)


def test_restore_option1_skips_oil():
    cmds = rp.restore_commands(rp.backup_dict(full_state())["settings"], oil_enabled=False)
    assert not any(c.startswith(("LEVEL", "SHORTV", "OPENV", "ALARM LOWLEVEL")) for c in cmds)


def test_backup_refuses_incomplete_state(tmp_path):
    st = full_state()
    st.cal_max = None
    with pytest.raises(ValueError):
        rp.backup_dict(st)
    bad = tmp_path / "x.json"
    bad.write_text(json.dumps({"format": "something else"}))
    with pytest.raises(ValueError):
        rp.load_backup(str(bad))


def test_report_contains_values():
    txt = rp.report_text(full_state(), "COM5")
    assert "CENTRE (0 deg)   : 1.6500 V" in txt and "COM5" in txt and "HYDRAULIC OIL" in txt
    assert "HYDRAULIC OIL" not in rp.report_text(full_state(option=1))
