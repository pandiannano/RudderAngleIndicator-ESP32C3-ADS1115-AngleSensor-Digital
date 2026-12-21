"""
rai_protocol.py - Serial protocol of the Rudder Angle Indicator firmware.

Pure Python (no GUI): parses the text the firmware prints on its USB console
(RudderAngleIndicator/console.cpp) into a DeviceState, and builds validated
command strings. Unit-tested in tests/test_rai_protocol.py.
"""
from __future__ import annotations

import json
import re
from dataclasses import dataclass, field
from datetime import datetime
from typing import Optional

NUM_LEVELS = 13

# Value ranges - identical to the checks in the firmware (console.cpp)
LIMITS = {
    "angle_v": (0.0, 4.0),
    "level_v": (0.0, 2.1),
    "float_thresh_v": (0.0, 2.1),
    "meter_centre": (0.0, 359.0),
    "meter_scale": (0.1, 4.0),
    "meter_limit": (5.0, 90.0),
    "rudder_alarm": (1.0, 90.0),
    "low_level": (0, NUM_LEVELS),
    "buzzer_ms": (50, 60000),
    "mon_ms": (100, 600000),
}

DEFAULTS = {
    "cal_centre": 1.6500, "cal_max": 2.0625, "cal_min": 1.2375,
    "ang_short": 0.100, "ang_open": 3.200, "rudder_alarm": 48.0,
    "meter_centre": 0.0, "meter_scale": 2.0, "meter_dir": 1, "meter_limit": 45.0,
    "float_short": 0.010, "float_open": 1.500, "low_level": 2,
    "buz_on": 1000, "buz_off": 2000, "buz_enabled": True, "ratio": True,
}


def default_level_volts(n: int, low_ohms_is_empty: bool = True) -> float:
    """Ideal divider voltage of level n (1..13): 0..190 ohm sensor, 510 ohm pull-up, 3.3 V."""
    step = 190.0 / (NUM_LEVELS - 1)
    ohms = (n - 1) * step if low_ohms_is_empty else (NUM_LEVELS - n) * step
    return 3.3 * ohms / (ohms + 510.0)


def volts_to_ohms(v: float) -> float:
    if v >= 3.3:
        return float("inf")
    return max(0.0, 510.0 * v / (3.3 - v))


def level_percent(n: int) -> int:
    return round((n - 1) * 100 / (NUM_LEVELS - 1)) if n >= 1 else 0


# ---------------------------------------------------------------------------
#  Rudder -> HMI pointer mapping (same maths as rai_logic.h, for the preview)
# ---------------------------------------------------------------------------
def pointer_value(rudder: float, centre: float, scale: float, direction: int, limit: float) -> int:
    rudder = max(-limit, min(limit, rudder))
    if rudder < 0:
        zero, end = centre + 360.0, centre + 360.0 - direction * scale * limit
        p = end + (rudder + limit) * (zero - end) / limit
    else:
        zero, end = centre, centre + direction * scale * limit
        p = zero + rudder * (end - zero) / limit
    while p < 0:
        p += 360.0
    while p > 360.0:
        p -= 360.0
    return max(0, min(360, round(p)))


P2_SPAN = 45.0
P2_DEFAULTS = {"p2_left": 45.0, "p2_zero": 0.0, "p2_right": 315.0}


def pointer2_value(rudder: float, left: float, zero: float, right: float, limit: float = 45.0,
                   span: float = P2_SPAN) -> int:
    """Pointer 2 (z1) value - same maths as rai_logic.h rudderToPointer2 (short way across 0/360)."""
    def short(a, b):
        d = b - a
        while d > 180.0:
            d -= 360.0
        while d < -180.0:
            d += 360.0
        return d
    rudder = max(-limit, min(limit, rudder))          # displayed angle is clamped by METER LIMIT
    rudder = max(-span, min(span, rudder))
    if rudder < 0:
        p = left + (rudder + span) / span * short(left, zero)
    else:
        p = zero + rudder / span * short(zero, right)
    while p < 0:
        p += 360.0
    while p >= 360.0:
        p -= 360.0
    return max(0, min(360, round(p)))


# ---------------------------------------------------------------------------
#  Device state
# ---------------------------------------------------------------------------
@dataclass
class DeviceState:
    # identity
    firmware: Optional[str] = None
    option: Optional[int] = None            # 1 = rudder only, 2 = rudder + oil
    option_text: str = ""
    uptime_s: Optional[int] = None
    hmi: Optional[str] = None               # LIVE / SYNC
    hmi_event: str = ""
    # live values
    sensor_v: Optional[float] = None
    sensor_deg: Optional[float] = None
    rudder: Optional[float] = None
    shown: Optional[float] = None
    z0: Optional[int] = None
    z1: Optional[int] = None
    n0: Optional[int] = None
    mode: Optional[str] = None              # AUTO / TEST GUI / SWEEP
    float_v: Optional[float] = None
    float_ohm: Optional[float] = None
    level: Optional[int] = None             # 0 = fault / unknown
    percent: Optional[int] = None
    oil_fault: bool = False
    vdd: Optional[float] = None
    gnd: Optional[float] = None
    adc_ok: Optional[bool] = None
    adc_errors: Optional[int] = None
    alarm_count: Optional[int] = None
    # stored settings
    cal_centre: Optional[float] = None
    cal_max: Optional[float] = None
    cal_min: Optional[float] = None
    cal_warning: bool = False
    ang_short: Optional[float] = None
    ang_open: Optional[float] = None
    rudder_alarm: Optional[float] = None
    meter_centre: Optional[float] = None
    meter_scale: Optional[float] = None
    meter_dir: Optional[int] = None
    meter_limit: Optional[float] = None
    p2_left: Optional[float] = None         # pointer 2 (z1) value at -45
    p2_zero: Optional[float] = None         # pointer 2 value at 0
    p2_right: Optional[float] = None        # pointer 2 value at +45
    levels: list = field(default_factory=lambda: [None] * NUM_LEVELS)
    levels_warning: bool = False
    float_short: Optional[float] = None
    float_open: Optional[float] = None
    low_level: Optional[int] = None
    ratio: Optional[bool] = None
    buz_on: Optional[int] = None
    buz_off: Optional[int] = None
    buz_enabled: Optional[bool] = None
    mon_ms: Optional[int] = None
    # alarms: text -> acknowledged
    alarms: dict = field(default_factory=dict)
    # RAW: channel -> dict(raw, v, corr, filt, avg) or None
    raw: dict = field(default_factory=dict)

    @property
    def oil_enabled(self) -> bool:
        return self.option != 1


# ---------------------------------------------------------------------------
#  Line patterns (match console.cpp output; leading spaces are stripped first)
# ---------------------------------------------------------------------------
F = r"([+-]?\d+(?:\.\d+)?|[+-]?inf|nan)"       # a printed float

RE = {
    "mon": re.compile(
        r"^\[MON\] V0=" + F + r" rud=\s*" + F + r" z0=\s*(\d+) n0=\s*([+-]?\d+)"
        r"(?: \| V1=" + F + r" R=" + F + r" L=(\d+) (\d+)%)?"
        r" \| VDD=" + F + r" \| HMI (\w+) \| alarms (\d+)"),
    "firmware": re.compile(r"^Firmware (\S+)\s+OPTION (\d) - (.*)$"),
    "banner_fw": re.compile(r"^Digital Rudder Angle Indicator\s+fw (\S+)"),
    "banner_opt": re.compile(r"^OPTION (\d) - (.*)$"),
    "uptime": re.compile(r"^Uptime (\d+) s\s+HMI (LIVE|BOOT-SYNC)[^)]*\)\s+last HMI event: (.*)$"),
    "supply": re.compile(r"^Supply AIN3 " + F + r" V\s+GND AIN2 " + F + r" V\s+ratio (ON|OFF)\s+ADC (\w+)"),
    "sensor": re.compile(r"^Sensor " + F + r" V \(~" + F + r" deg sensor\)\s+rudder " + F +
                         r" deg\s+shown " + F + r" deg\s+mode (.+)$"),
    "hmi_vals": re.compile(r"^HMI\s+z0=(\d+)\s+z1=(\d+)\s+n0=([+-]?\d+)"),
    "cal": re.compile(r"^Rudder cal: CENTRE " + F + r" V \| MAX\(\+[\d.]+\) " + F +
                      r" V \| MIN\(-[\d.]+\) " + F + r" V"),
    "ang_wire": re.compile(r"^Rudder wire fault: SHORT < " + F + r" V, OPEN > " + F +
                           r" V\s+over-limit alarm > " + F + r" deg"),
    "cal_warn": re.compile(r"^WARNING: MAX and MIN are on the same side"),
    "meter": re.compile(r"^Meter: centre " + F + r"\s+scale " + F + r"\s+dir ([+-]?\d+)\s+limit " + F),
    "meter2": re.compile(r"^Meter2: left " + F + r"\s+zero " + F + r"\s+right " + F),
    "float": re.compile(r"^Float " + F + r" V \(~" + F + r" ohm\)\s+level (\d+)/(\d+)\s+(\d+) %(\s+WIRE FAULT)?"),
    "level_row": re.compile(r"^(\d{1,2})\s+" + F + r"\s+" + F + r"\s+(\d+) %(\s+<== now)?$"),
    "float_wire": re.compile(r"^Wire fault: SHORT < " + F + r" V, OPEN > " + F +
                             r" V\s+low-level alarm at level <= (\d+)"),
    "levels_warn": re.compile(r"^WARNING: level voltages are not in order"),
    "oil_disabled": re.compile(r"^(HYDRAULIC OIL: disabled|Oil level function is disabled)"),
    "buz_status": re.compile(r"^BUZZER\s+(enabled|DISABLED)\s+ON (\d+) ms / OFF (\d+) ms"),
    "buz_show": re.compile(r"^Buzzer (ENABLED|DISABLED): ON (\d+) ms, OFF (\d+) ms"),
    "alarm_raised": re.compile(r"^ALARM\s+: (.+)$"),
    "alarm_cleared": re.compile(r"^CLEARED: (.+)$"),
    "alarm_item": re.compile(r"^ALARM: (.+?)( \(acknowledged\))?$"),
    "no_alarms": re.compile(r"^No active alarms\."),
    "acked": re.compile(r"^Alarms acknowledged"),
    "raw_head": re.compile(r"^ADS1115 (OK|NOT RESPONDING), (\d+) errors, ratio (ON|OFF)"),
    "raw_ch": re.compile(r"^AIN(\d) \w+\s*: raw\s+(-?\d+) cnt\s+" + F + r" V\s+corrected " + F +
                         r" V\s+filtered " + F + r" V\s+avg " + F + r" V"),
    "raw_none": re.compile(r"^AIN(\d) \w+\s*: (no data|\(not used in this build\))"),
    "mon_every": re.compile(r"^Monitor every (\d+) ms"),
    "mon_off": re.compile(r"^Monitor OFF"),
    "ratio": re.compile(r"^(?:Ratio correction is|Ratiometric correction) (ON|OFF)"),
    "test": re.compile(r"^TEST: rudder " + F + r" deg -> z0=(\d+) z1=(\d+) n0=([+-]?\d+)"),
    "sweep": re.compile(r"^SWEEP running"),
    "auto": re.compile(r"^AUTO: normal rudder tracking"),
    "resync": re.compile(r"^HMI re-sync started"),
    "status_head": re.compile(r"^-+ STATUS -+$"),
    "boot": re.compile(r"^Settings : (.*)$"),
}


def _f(s: str) -> float:
    return float(s)


def parse_line(line: str, st: DeviceState) -> set:
    """Update `st` from one console line. Returns a set of event names:
    'live', 'settings', 'levels', 'alarms', 'raw', 'identity', 'reboot', 'mode'."""
    s = line.strip()
    ev: set = set()
    if not s:
        return ev

    m = RE["mon"].match(s)
    if m:
        g = m.groups()
        st.sensor_v, st.rudder = _f(g[0]), _f(g[1])
        st.z0, st.n0 = int(g[2]), int(g[3])
        if g[4] is not None:
            st.float_v, st.float_ohm = _f(g[4]), _f(g[5])
            st.level, st.percent = int(g[6]), int(g[7])
            st.oil_fault = st.level == 0
            if st.option is None:
                st.option = 2
        elif st.option is None:
            st.option = 1
        st.vdd = _f(g[8])
        st.hmi = "LIVE" if g[9].lower() == "live" else "SYNC"
        st.alarm_count = int(g[10])
        return {"live"}

    if RE["status_head"].match(s):
        st.alarms.clear()          # the STATUS block lists the current alarms again
        return {"alarms"}

    m = RE["firmware"].match(s)
    if m:
        st.firmware, st.option, st.option_text = m.group(1), int(m.group(2)), m.group(3)
        return {"identity"}
    m = RE["banner_fw"].match(s)
    if m:
        st.firmware = m.group(1)
        return {"identity", "reboot"}
    m = RE["banner_opt"].match(s)
    if m:
        st.option, st.option_text = int(m.group(1)), m.group(2)
        return {"identity"}
    m = RE["uptime"].match(s)
    if m:
        st.uptime_s = int(m.group(1))
        st.hmi = "LIVE" if m.group(2) == "LIVE" else "SYNC"
        st.hmi_event = m.group(3)
        return {"live", "identity"}
    m = RE["supply"].match(s)
    if m:
        st.vdd, st.gnd = _f(m.group(1)), _f(m.group(2))
        st.ratio = m.group(3) == "ON"
        st.adc_ok = m.group(4) == "OK"
        return {"live", "settings"}
    m = RE["sensor"].match(s)
    if m:
        st.sensor_v, st.sensor_deg, st.rudder, st.shown = (_f(m.group(i)) for i in range(1, 5))
        st.mode = m.group(5).strip()
        return {"live", "mode"}
    m = RE["hmi_vals"].match(s)
    if m:
        st.z0, st.z1, st.n0 = int(m.group(1)), int(m.group(2)), int(m.group(3))
        return {"live"}
    m = RE["cal"].match(s)
    if m:
        st.cal_centre, st.cal_max, st.cal_min = _f(m.group(1)), _f(m.group(2)), _f(m.group(3))
        st.cal_warning = False
        return {"settings"}
    if RE["cal_warn"].match(s):
        st.cal_warning = True
        return {"settings"}
    m = RE["ang_wire"].match(s)
    if m:
        st.ang_short, st.ang_open, st.rudder_alarm = _f(m.group(1)), _f(m.group(2)), _f(m.group(3))
        return {"settings"}
    m = RE["meter"].match(s)
    if m:
        st.meter_centre, st.meter_scale = _f(m.group(1)), _f(m.group(2))
        st.meter_dir, st.meter_limit = (1 if int(m.group(3)) >= 0 else -1), _f(m.group(4))
        return {"settings"}
    m = RE["meter2"].match(s)
    if m:
        st.p2_left, st.p2_zero, st.p2_right = _f(m.group(1)), _f(m.group(2)), _f(m.group(3))
        return {"settings"}
    m = RE["float"].match(s)
    if m:
        st.float_v, st.float_ohm = _f(m.group(1)), _f(m.group(2))
        st.level, st.percent = int(m.group(3)), int(m.group(5))
        st.oil_fault = bool(m.group(6))
        st.option = st.option or 2
        return {"live"}
    m = RE["level_row"].match(s)
    if m and 1 <= int(m.group(1)) <= NUM_LEVELS:
        n = int(m.group(1))
        st.levels[n - 1] = _f(m.group(2))
        st.levels_warning = False
        if m.group(5):
            st.level = n
        return {"levels"}
    m = RE["float_wire"].match(s)
    if m:
        st.float_short, st.float_open, st.low_level = _f(m.group(1)), _f(m.group(2)), int(m.group(3))
        return {"levels", "settings"}
    if RE["levels_warn"].match(s):
        st.levels_warning = True
        return {"levels"}
    if RE["oil_disabled"].match(s):
        st.option = 1
        return {"identity"}
    m = RE["buz_status"].match(s) or RE["buz_show"].match(s)
    if m:
        st.buz_enabled = m.group(1).lower() == "enabled"
        st.buz_on, st.buz_off = int(m.group(2)), int(m.group(3))
        return {"settings"}
    m = RE["alarm_raised"].match(s)
    if m:
        st.alarms[m.group(1).strip()] = False
        st.alarm_count = len(st.alarms)
        return {"alarms", "alarm_raised"}
    m = RE["alarm_cleared"].match(s)
    if m:
        st.alarms.pop(m.group(1).strip(), None)
        st.alarm_count = len(st.alarms)
        return {"alarms"}
    m = RE["alarm_item"].match(s)
    if m:
        st.alarms[m.group(1).strip()] = bool(m.group(2))
        st.alarm_count = len(st.alarms)
        return {"alarms"}
    if RE["no_alarms"].match(s):
        st.alarms.clear()
        st.alarm_count = 0
        return {"alarms"}
    if RE["acked"].match(s):
        for k in st.alarms:
            st.alarms[k] = True
        return {"alarms"}
    m = RE["raw_head"].match(s)
    if m:
        st.adc_ok = m.group(1) == "OK"
        st.adc_errors = int(m.group(2))
        st.ratio = m.group(3) == "ON"
        return {"raw", "settings"}
    m = RE["raw_ch"].match(s)
    if m:
        st.raw[int(m.group(1))] = dict(raw=int(m.group(2)), v=_f(m.group(3)), corr=_f(m.group(4)),
                                       filt=_f(m.group(5)), avg=_f(m.group(6)))
        return {"raw"}
    m = RE["raw_none"].match(s)
    if m:
        st.raw[int(m.group(1))] = None
        return {"raw"}
    m = RE["mon_every"].match(s)
    if m:
        st.mon_ms = int(m.group(1))
        return {"settings"}
    if RE["mon_off"].match(s):
        st.mon_ms = 0
        return {"settings"}
    m = RE["ratio"].match(s)
    if m:
        st.ratio = m.group(1) == "ON"
        return {"settings"}
    m = RE["test"].match(s)
    if m:
        st.mode, st.shown = "TEST GUI", _f(m.group(1))
        st.z0, st.z1, st.n0 = int(m.group(2)), int(m.group(3)), int(m.group(4))
        return {"mode", "live"}
    if RE["sweep"].match(s):
        st.mode = "SWEEP"
        return {"mode"}
    if RE["auto"].match(s):
        st.mode = "AUTO"
        return {"mode"}
    if RE["resync"].match(s):
        st.hmi = "SYNC"
        return {"live"}
    if RE["boot"].match(s):
        return {"reboot"}
    return ev


def classify(line: str) -> str:
    """Console colour class for a line: tx / err / ok / warn / alarm / live / muted / ''."""
    s = line.strip()
    if s.startswith("> "):
        return "echo"
    if s.startswith("[MON]"):
        return "live"
    if s.startswith(("ERROR", "Unknown command")):
        return "err"
    if s.startswith(("ALARM", "WARNING")):
        return "alarm"
    if s.startswith("CLEARED"):
        return "ok"
    if s.startswith(("Saved to flash", "OK", "Settings reloaded", "Alarms acknowledged")) or " recorded = " in s:
        return "ok"
    if s.startswith(("NOTE", "TEST", "SWEEP", "AUTO", "HMI re-sync")):
        return "warn"
    return ""


# ---------------------------------------------------------------------------
#  Command builders (raise ValueError with a user-friendly message)
# ---------------------------------------------------------------------------
def parse_number(text: str, what: str, lo: float, hi: float) -> float:
    t = str(text).strip().replace(",", ".")
    try:
        v = float(t)
    except ValueError:
        raise ValueError(f"Enter a number for {what}.") from None
    if not (lo <= v <= hi):
        raise ValueError(f"{what[0].upper() + what[1:]} must be between {lo:g} and {hi:g}.")
    return v


def cmd_angle(point: str, text: str) -> str:
    names = {"CENTRE": "the CENTRE voltage", "MAX": "the MAX (+45°) voltage", "MIN": "the MIN (-45°) voltage",
             "SHORTV": "the short-circuit threshold", "OPENV": "the open-circuit threshold"}
    v = parse_number(text, names[point], *LIMITS["angle_v"])
    return f"ANGLE {point} {v:.4f}" if point in ("CENTRE", "MAX", "MIN") else f"ANGLE {point} {v:.3f}"


def cmd_level(n: int, text: str) -> str:
    v = parse_number(text, f"the level {n} voltage", *LIMITS["level_v"])
    return f"LEVEL {n} {v:.4f}"


def cmd_float_thresh(which: str, text: str) -> str:
    what = "the short-circuit threshold" if which == "SHORTV" else "the open-circuit threshold"
    v = parse_number(text, what, *LIMITS["float_thresh_v"])
    return f"{which} {v:.3f}"


def cmd_meter(which: str, text: str) -> str:
    key = {"CENTRE": ("meter_centre", "the pointer centre", "{:.1f}"),
           "SCALE": ("meter_scale", "the pointer scale", "{:.2f}"),
           "LIMIT": ("meter_limit", "the rudder limit", "{:.0f}")}[which]
    v = parse_number(text, key[1], *LIMITS[key[0]])
    return f"METER {which} " + key[2].format(v)


def cmd_meter2(which: str, text: str) -> str:
    what = {"LEFT": "the z1 value at -45\u00b0", "ZERO": "the z1 value at 0\u00b0",
            "RIGHT": "the z1 value at +45\u00b0"}[which]
    v = parse_number(text, what, 0.0, 360.0)
    return f"METER2 {which} {v:.1f}"


def cmd_buzzer(on_text: str, off_text: str) -> str:
    on = parse_number(on_text, "the buzzer ON time", *LIMITS["buzzer_ms"])
    off = parse_number(off_text, "the buzzer OFF time", *LIMITS["buzzer_ms"])
    return f"BUZZER {int(on)} {int(off)}"


def cmd_rudder_alarm(text: str) -> str:
    v = parse_number(text, "the rudder alarm angle", *LIMITS["rudder_alarm"])
    return f"ALARM RUDDER {v:.1f}"


def cmd_low_level(n: int) -> str:
    if not (0 <= int(n) <= NUM_LEVELS):
        raise ValueError("Low level alarm must be 0 (off) to 13.")
    return f"ALARM LOWLEVEL {int(n)}"


def cmd_test(deg: float, limit: float) -> str:
    deg = max(-limit, min(limit, float(deg)))
    return f"TEST GUI {deg:.1f}"


def cmd_mon(text: str) -> str:
    v = parse_number(text, "the live update interval", *LIMITS["mon_ms"])
    return f"MON {int(v)}"


# ---------------------------------------------------------------------------
#  Backup / restore
# ---------------------------------------------------------------------------
BACKUP_KEYS = ["cal_centre", "cal_max", "cal_min", "ang_short", "ang_open", "rudder_alarm",
               "meter_centre", "meter_scale", "meter_dir", "meter_limit",
               "levels", "float_short", "float_open", "low_level",
               "ratio", "buz_on", "buz_off", "buz_enabled"]


def backup_dict(st: DeviceState) -> dict:
    missing = [k for k in BACKUP_KEYS if k != "levels" and getattr(st, k) is None]
    if st.oil_enabled and any(v is None for v in st.levels):
        missing.append("levels")
    if missing:
        raise ValueError("Not all settings have been read from the device yet "
                         f"(missing: {', '.join(missing)}). Click 'Read all settings' first.")
    return {
        "format": "RAI-Config backup", "format_version": 1,
        "saved": datetime.now().isoformat(timespec="seconds"),
        "firmware": st.firmware, "option": st.option,
        "settings": {k: (list(st.levels) if k == "levels" else getattr(st, k)) for k in BACKUP_KEYS},
    }


def save_backup(path: str, st: DeviceState) -> None:
    with open(path, "w", encoding="utf-8") as f:
        json.dump(backup_dict(st), f, indent=2)


def load_backup(path: str) -> dict:
    with open(path, "r", encoding="utf-8") as f:
        d = json.load(f)
    if d.get("format") != "RAI-Config backup":
        raise ValueError("This file is not a RAI-Config settings backup.")
    s = d.get("settings", {})
    missing = [k for k in BACKUP_KEYS if k not in s]
    if missing:
        raise ValueError("The backup file is incomplete (missing: " + ", ".join(missing) + ").")
    if len(s["levels"]) != NUM_LEVELS:
        raise ValueError("The backup file must contain 13 level voltages.")
    return d


def restore_commands(settings: dict, oil_enabled: bool) -> list:
    """Commands that write a backup to the device, in an order the firmware accepts:
    wire-fault thresholds before calibration points (the firmware rejects points
    inside the fault zone) and CENTRE before MAX/MIN (they must differ from CENTRE)."""
    s = settings
    c = [
        f"ANGLE SHORTV {s['ang_short']:.3f}",
        f"ANGLE OPENV {s['ang_open']:.3f}",
        f"ANGLE CENTRE {s['cal_centre']:.4f}",
        f"ANGLE MAX {s['cal_max']:.4f}",
        f"ANGLE MIN {s['cal_min']:.4f}",
        f"ALARM RUDDER {s['rudder_alarm']:.1f}",
        f"METER CENTRE {s['meter_centre']:.1f}",
        f"METER SCALE {s['meter_scale']:.2f}",
        f"METER DIR {1 if int(s['meter_dir']) >= 0 else -1}",
        f"METER LIMIT {s['meter_limit']:.0f}",
    ]
    if oil_enabled:
        c += [f"SHORTV {s['float_short']:.3f}", f"OPENV {s['float_open']:.3f}"]
        c += [f"LEVEL {i + 1} {v:.4f}" for i, v in enumerate(s["levels"]) if v is not None]
        c += [f"ALARM LOWLEVEL {int(s['low_level'])}"]
    c += [
        f"RATIO {'ON' if s['ratio'] else 'OFF'}",
        f"BUZZER {int(s['buz_on'])} {int(s['buz_off'])}",
        "BUZZER ENABLE" if s["buz_enabled"] else "BUZZER DISABLE",
    ]
    return c


def compare_with_backup(settings: dict, st: DeviceState, oil_enabled: bool) -> list:
    """List of human-readable differences between a backup and the device state."""
    diffs = []

    def chk(key, tol, label):
        want, have = settings.get(key), getattr(st, key)
        if have is None:
            diffs.append(f"{label}: not read back")
        elif isinstance(want, bool) or isinstance(have, bool):
            if bool(want) != bool(have):
                diffs.append(f"{label}: file {want}, device {have}")
        elif abs(float(want) - float(have)) > tol:
            diffs.append(f"{label}: file {want}, device {have}")

    for key, tol, label in [("cal_centre", 6e-4, "Rudder CENTRE"), ("cal_max", 6e-4, "Rudder MAX"),
                            ("cal_min", 6e-4, "Rudder MIN"), ("ang_short", 6e-4, "Rudder short threshold"),
                            ("ang_open", 6e-4, "Rudder open threshold"), ("rudder_alarm", 0.06, "Rudder alarm"),
                            ("meter_centre", 0.06, "Meter centre"), ("meter_scale", 0.006, "Meter scale"),
                            ("meter_dir", 0, "Meter direction"), ("meter_limit", 0.6, "Meter limit"),
                            ("ratio", 0, "Ratio correction"), ("buz_on", 0, "Buzzer ON"),
                            ("buz_off", 0, "Buzzer OFF"), ("buz_enabled", 0, "Buzzer enabled")]:
        chk(key, tol, label)
    if oil_enabled:
        for key, tol, label in [("float_short", 6e-4, "Float short threshold"),
                                ("float_open", 6e-4, "Float open threshold"), ("low_level", 0, "Low level alarm")]:
            chk(key, tol, label)
        for i, want in enumerate(settings["levels"]):
            have = st.levels[i]
            if want is not None and (have is None or abs(want - have) > 6e-4):
                diffs.append(f"Level {i + 1}: file {want}, device {have}")
    return diffs


# ---------------------------------------------------------------------------
#  Calibration report
# ---------------------------------------------------------------------------
def _fmt(v, f="{:.4f}", unit=" V"):
    return "--" if v is None else f.format(v) + unit


def report_text(st: DeviceState, port: str = "") -> str:
    L = []
    L.append("RUDDER ANGLE INDICATOR - CALIBRATION REPORT")
    L.append("=" * 60)
    L.append(f"Date / time      : {datetime.now():%Y-%m-%d %H:%M:%S}")
    L.append(f"Serial port      : {port or '--'}")
    L.append(f"Firmware         : {st.firmware or '--'}")
    L.append(f"Build option     : {st.option or '--'}  {st.option_text}")
    L.append("")
    L.append("RUDDER ANGLE SENSOR")
    L.append(f"  CENTRE (0 deg)   : {_fmt(st.cal_centre)}")
    L.append(f"  MAX (+45 deg)    : {_fmt(st.cal_max)}")
    L.append(f"  MIN (-45 deg)    : {_fmt(st.cal_min)}")
    if None not in (st.cal_centre, st.cal_max, st.cal_min):
        L.append(f"  Slope + side     : {45.0 / (st.cal_max - st.cal_centre) if st.cal_max != st.cal_centre else 0:.2f} deg/V")
        L.append(f"  Slope - side     : {45.0 / (st.cal_centre - st.cal_min) if st.cal_min != st.cal_centre else 0:.2f} deg/V")
    L.append(f"  Short / open     : {_fmt(st.ang_short, '{:.3f}')} / {_fmt(st.ang_open, '{:.3f}')}")
    L.append(f"  Over-limit alarm : {_fmt(st.rudder_alarm, '{:.1f}', ' deg')}")
    L.append("")
    L.append("HMI POINTER MAPPING")
    L.append(f"  Centre {_fmt(st.meter_centre, '{:.1f}', '')}, scale {_fmt(st.meter_scale, '{:.2f}', '')}, "
             f"dir {st.meter_dir if st.meter_dir is not None else '--'}, limit {_fmt(st.meter_limit, '{:.0f}', ' deg')}")
    if st.oil_enabled:
        L.append("")
        L.append("HYDRAULIC OIL FLOAT SENSOR")
        L.append("  Level   Percent   Voltage     ~Ohm")
        for i, v in enumerate(st.levels):
            L.append(f"  {i + 1:>5}   {level_percent(i + 1):>5} %   {_fmt(v):>9}   "
                     f"{'--' if v is None else f'{volts_to_ohms(v):7.1f}'}")
        L.append(f"  Short / open     : {_fmt(st.float_short, '{:.3f}')} / {_fmt(st.float_open, '{:.3f}')}")
        L.append(f"  Low level alarm  : {'off' if st.low_level == 0 else st.low_level if st.low_level is not None else '--'}")
    L.append("")
    L.append("ALARMS / BUZZER / SUPPLY")
    L.append(f"  Buzzer           : {'enabled' if st.buz_enabled else 'disabled' if st.buz_enabled is not None else '--'}, "
             f"ON {st.buz_on if st.buz_on is not None else '--'} ms / OFF {st.buz_off if st.buz_off is not None else '--'} ms")
    L.append(f"  Ratiometric corr.: {'ON' if st.ratio else 'OFF' if st.ratio is not None else '--'}")
    L.append(f"  Supply (AIN3)    : {_fmt(st.vdd, '{:.3f}')}")
    L.append(f"  Active alarms    : {', '.join(st.alarms) if st.alarms else 'none'}")
    L.append("")
    L.append("Checked by: ____________________     Signature: ____________________")
    return "\n".join(L) + "\n"
