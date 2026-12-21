"""
RAI Config - Rudder Angle & Hydraulic Oil Level Indicator configuration tool
===========================================================================

Desktop GUI (Windows / Linux) for the ESP32-C3 + ADS1115 + TJC HMI firmware.
Every control sends the matching serial command (the same text you would type
in a serial terminal); the device's replies are parsed (rai_protocol.py) to
show live values and the calibration actually stored in the device.

Requires: Python 3.8+, tkinter, pyserial
Run:      python rai_config.py            [--port COM5] [--baud 115200]
Build:    see build_windows.bat / README.md (PyInstaller, single .exe)
"""
from __future__ import annotations

import json
import math
import os
import queue
import sys
import threading
import time
import tkinter as tk
from datetime import datetime
from tkinter import filedialog, messagebox, ttk

import serial
import serial.tools.list_ports

import rai_protocol as rp

APP_NAME = "RAI Config"
APP_TITLE = "RAI Config - Rudder Angle & Oil Level Indicator"
APP_VERSION = "2.0.0"
BAUD_RATES = ("115200", "57600", "38400", "19200", "9600")
NUM_LEVELS = rp.NUM_LEVELS
GAUGE_SPAN = 55.0          # gauge shows -55..+55 deg (over-limit zone visible)
MAX_CONSOLE_LINES = 5000

C_OK = "#1b7f3b"
C_WARN = "#b36b00"
C_ERR = "#c0262d"
C_MUTED = "#666666"
C_ACCENT = "#1f5fa8"
C_TEXT = "#222222"
C_BG_ROW = "#eef5ee"

ESPRESSIF_VID = 0x303A
UI = 1.0      # set from the screen DPI at start-up; scales the hand-drawn canvases


def S(v):
    return int(round(v * UI))
PORT_HINTS = ("USB", "JTAG", "CH340", "CP210", "ESP")

BUZZER_PRESETS = {
    "Default  (1000 / 2000 ms)": (1000, 2000),
    "Short chirp  (200 / 1800 ms)": (200, 1800),
    "Urgent  (300 / 300 ms)": (300, 300),
    "Fast  (500 / 500 ms)": (500, 500),
    "Slow  (1000 / 5000 ms)": (1000, 5000),
}


# =============================================================================
#  Preferences (window size, last port, ...)
# =============================================================================
def prefs_path() -> str:
    base = os.environ.get("APPDATA") or os.path.join(os.path.expanduser("~"), ".config")
    return os.path.join(base, "RAI-Config", "settings.json")


def load_prefs() -> dict:
    try:
        with open(prefs_path(), "r", encoding="utf-8") as f:
            return json.load(f)
    except (OSError, ValueError):
        return {}


def save_prefs(p: dict) -> None:
    try:
        os.makedirs(os.path.dirname(prefs_path()), exist_ok=True)
        with open(prefs_path(), "w", encoding="utf-8") as f:
            json.dump(p, f, indent=2)
    except OSError:
        pass


def resource_path(name: str) -> str:
    """Path to a bundled file (works from source and from a PyInstaller .exe)."""
    base = getattr(sys, "_MEIPASS", os.path.dirname(os.path.abspath(__file__)))
    return os.path.join(base, name)


# =============================================================================
#  Serial link: background reader thread -> queue
# =============================================================================
class SerialLink:
    def __init__(self, q: queue.Queue):
        self.q = q
        self.ser = None
        self._stop = threading.Event()
        self._thread = None
        self.port = ""
        self.baud = 115200

    @property
    def is_open(self) -> bool:
        return self.ser is not None and self.ser.is_open

    def open(self, port: str, baud: int) -> None:
        s = serial.Serial()
        s.port = port
        s.baudrate = baud
        s.timeout = 0.1
        s.write_timeout = 1.0
        s.dtr = False            # DTR/RTS low: never resets the ESP32-C3
        s.rts = False
        s.open()
        self.ser, self.port, self.baud = s, port, baud
        self._stop.clear()
        self._thread = threading.Thread(target=self._reader, daemon=True)
        self._thread.start()

    def close(self) -> None:
        self._stop.set()
        if self._thread:
            self._thread.join(timeout=1.0)
            self._thread = None
        try:
            if self.ser:
                self.ser.close()
        except Exception:
            pass
        self.ser = None

    def send(self, text: str) -> None:
        if not self.is_open:
            raise IOError("Not connected")
        self.ser.write((text + "\n").encode("ascii", "replace"))

    def _reader(self) -> None:
        buf = b""
        while not self._stop.is_set():
            try:
                chunk = self.ser.read(256)
            except Exception as e:           # unplugged / device reset
                if not self._stop.is_set():
                    self.q.put(("error", str(e)))
                return
            if not chunk:
                continue
            buf += chunk
            while b"\n" in buf:
                line, buf = buf.split(b"\n", 1)
                self.q.put(("line", line.decode("utf-8", "replace").rstrip("\r")))
            if len(buf) > 4096:
                self.q.put(("line", buf.decode("utf-8", "replace")))
                buf = b""


# =============================================================================
#  Custom widgets
# =============================================================================
class RudderGauge(tk.Canvas):
    """Semicircular rudder dial -55..+55 deg with normal / warning / alarm zones."""

    def __init__(self, master, **kw):
        self.W, self.H = S(320), S(200)
        super().__init__(master, width=self.W, height=self.H, bg="white", highlightthickness=1,
                         highlightbackground="#cccccc", **kw)
        self.cx, self.cy, self.r = self.W // 2, S(136), S(124)
        self.limit, self.alarm = 45.0, 48.0
        self._value = None
        self._stale = False
        self.redraw()

    def _pt(self, deg: float, rad: float):
        a = math.radians(deg * 90.0 / GAUGE_SPAN)          # +-SPAN -> +-90 deg on screen
        return self.cx + rad * math.sin(a), self.cy - rad * math.cos(a)

    def _arc(self, d0: float, d1: float, colour: str, width: int):
        # canvas arcs: 0 = east, counter-clockwise; our 0 is north, +deg clockwise
        start = 90 - d1 * 90.0 / GAUGE_SPAN
        extent = (d1 - d0) * 90.0 / GAUGE_SPAN
        rr = self.r - S(4)
        self.create_arc(self.cx - rr, self.cy - rr, self.cx + rr, self.cy + rr, start=start, extent=extent,
                        style=tk.ARC, width=width, outline=colour)

    def set_zones(self, limit, alarm):
        limit = float(limit or 45.0)
        alarm = float(alarm or limit + 3)
        if (limit, alarm) != (self.limit, self.alarm):
            self.limit, self.alarm = limit, alarm
            self.redraw()

    def redraw(self):
        self.delete("all")
        lim, al = min(self.limit, GAUGE_SPAN), min(self.alarm, GAUGE_SPAN)
        self._arc(-lim, lim, "#5aa469", S(8))
        if al > lim:
            self._arc(lim, al, "#e0a030", S(8))
            self._arc(-al, -lim, "#e0a030", S(8))
        self._arc(al, GAUGE_SPAN, "#d9534f", S(8))
        self._arc(-GAUGE_SPAN, -al, "#d9534f", S(8))
        for d in range(-55, 56, 5):
            major = d % 15 == 0
            x1, y1 = self._pt(d, self.r - S(12))
            x2, y2 = self._pt(d, self.r - S(26 if major else 19))
            self.create_line(x1, y1, x2, y2, width=S(2) if major else max(1, S(1)), fill="#444")
            if major:
                xt, yt = self._pt(d, self.r - S(40))
                self.create_text(xt, yt, text=f"{d:+d}" if d else "0", font=("Segoe UI", 9), fill="#333")
        self.create_text(S(14), self.cy + S(14), text="\u2212", anchor="w", font=("Segoe UI", 12, "bold"), fill="#666")
        self.create_text(self.W - S(14), self.cy + S(14), text="+", anchor="e", font=("Segoe UI", 12, "bold"),
                         fill="#666")
        self.needle = self.create_line(self.cx, self.cy, self.cx, self.cy - self.r + S(30), width=S(4), fill=C_ERR,
                                       capstyle=tk.ROUND)
        self.create_oval(self.cx - S(9), self.cy - S(9), self.cx + S(9), self.cy + S(9), fill="#333", outline="")
        self.value_text = self.create_text(self.cx, self.cy + S(34), text="--", font=("Segoe UI", 20, "bold"), fill=C_TEXT)
        self.sub_text = self.create_text(self.cx, self.cy + S(57), text="", font=("Segoe UI", 8), fill=C_MUTED)
        self.set_angle(self._value, self._stale)

    def set_angle(self, deg, stale=False, sub=""):
        self._value, self._stale = deg, stale
        if deg is None:
            self.itemconfigure(self.value_text, text="--", fill=C_MUTED)
            self.itemconfigure(self.needle, state=tk.HIDDEN)
            self.itemconfigure(self.sub_text, text=sub)
            return
        colour = C_MUTED if stale else (C_ERR if abs(deg) > self.alarm else C_TEXT)
        self.itemconfigure(self.value_text, text=f"{deg:+.1f}\u00b0", fill=colour)
        self.itemconfigure(self.sub_text, text=sub)
        d = max(-GAUGE_SPAN, min(GAUGE_SPAN, deg))
        x, y = self._pt(d, self.r - S(30))
        self.coords(self.needle, self.cx, self.cy, x, y)
        self.itemconfigure(self.needle, state=tk.NORMAL, fill="#999999" if stale else C_ERR)


class LevelBar(tk.Canvas):
    """13-segment vertical oil level bar."""

    def __init__(self, master, **kw):
        super().__init__(master, width=S(86), height=S(200), bg="white", highlightthickness=1,
                         highlightbackground="#cccccc", **kw)
        self.rects = []
        h = S(166) / NUM_LEVELS
        for i in range(NUM_LEVELS):
            y2 = S(174) - i * h
            self.rects.append(self.create_rectangle(S(12), y2 - h + S(2), S(44), y2, fill="#eeeeee", outline="#bbbbbb"))
            self.create_text(S(62), y2 - h / 2 + 1, text=str(i + 1), font=("Segoe UI", 7), fill="#555")
        self.pct = self.create_text(S(43), S(189), text="--", font=("Segoe UI", 9, "bold"), fill=C_TEXT)
        self.low = 2

    def set_level(self, level, percent=None, fault=False, low=None, disabled=False):
        if low is not None:
            self.low = low
        for i, r in enumerate(self.rects):
            if disabled:
                col = "#f4f4f4"
            elif fault:
                col = "#f3c7c9"
            elif level and i < level:
                col = "#d08a00" if level <= self.low else "#2e8b57"
            else:
                col = "#eeeeee"
            self.itemconfigure(r, fill=col)
        if disabled:
            txt, col = "n/a", C_MUTED
        elif fault:
            txt, col = "FAULT", C_ERR
        elif level:
            txt, col = f"{percent}%", (C_WARN if level <= self.low else C_TEXT)
        else:
            txt, col = "--", C_MUTED
        self.itemconfigure(self.pct, text=txt, fill=col)


class BuzzerPreview(tk.Canvas):
    """Timeline of the ON/OFF buzzer pattern."""

    def __init__(self, master, **kw):
        super().__init__(master, width=S(330), height=S(54), bg="white", highlightthickness=1,
                         highlightbackground="#cccccc", **kw)

    def show(self, on_ms, off_ms):
        self.delete("all")
        try:
            on, off = max(1, int(on_ms)), max(1, int(off_ms))
        except (TypeError, ValueError):
            return
        total = 10000.0
        x0, w = S(10), S(310)
        self.create_line(x0, S(38), x0 + w, S(38), fill="#999")
        t = 0.0
        while t < total:
            a = x0 + w * t / total
            b = x0 + w * min(t + on, total) / total
            self.create_rectangle(a, S(14), max(a + 1, b), S(38), fill=C_ACCENT, outline="")
            t += on + off
        for s in range(0, 11, 2):
            x = x0 + w * s / 10
            self.create_line(x, S(38), x, S(42), fill="#999")
            self.create_text(x, S(49), text=f"{s}s", font=("Segoe UI", 7), fill="#666")
        self.create_text(x0 + w, S(6), anchor="ne", font=("Segoe UI", 7), fill="#666",
                         text=f"period {(on + off) / 1000:.1f} s, beeping {100 * on / (on + off):.0f}% of the time")


def labeled_entry(parent, row, text, width=10, hint="", col=0):
    ttk.Label(parent, text=text).grid(row=row, column=col, sticky="w", pady=3)
    var = tk.StringVar()
    ent = ttk.Entry(parent, textvariable=var, width=width)
    ent.grid(row=row, column=col + 1, sticky="w", padx=6, pady=3)
    if hint:
        ttk.Label(parent, text=hint, foreground=C_MUTED).grid(row=row, column=col + 3, sticky="w", padx=4)
    return var, ent


# =============================================================================
#  Main window
# =============================================================================
class App(tk.Tk):
    def __init__(self, args):
        super().__init__()
        global UI
        if args.tk_scaling:
            self.tk.call("tk", "scaling", args.tk_scaling)
        UI = max(1.0, self.winfo_fpixels("1i") / 96.0)      # 1.25 / 1.5 on scaled Windows displays
        self.args = args
        self.prefs = load_prefs()
        self.title(f"{APP_TITLE}   v{APP_VERSION}")

        self.st = rp.DeviceState()
        self.rxq: queue.Queue = queue.Queue()
        self.link = SerialLink(self.rxq)
        self.last_monitor = 0.0
        self.reconnect_at = 0.0
        self.user_disconnected = True
        self.cmd_history: list = []
        self.hist_pos = 0
        self.tx_count = self.rx_count = 0
        self.alarm_first_seen: dict = {}
        self.restore_job = None
        self.cal_done = {}
        self.errors = 0
        self.report_callback_exception = self._on_error

        self._style()
        self._build_toolbar()
        self._build_statusbar()
        body = ttk.Panedwindow(self, orient=tk.VERTICAL)
        body.pack(fill=tk.BOTH, expand=True, padx=8, pady=(0, 4))
        top = ttk.Frame(body)
        body.add(top, weight=4)
        self._build_live(top)
        self._build_tabs(top)
        self._build_console(body)
        self.refresh_ports()
        self.refresh_all_views()

        self._initial_geometry()
        self.protocol("WM_DELETE_WINDOW", self.on_close)
        self.after(50, self._poll_rx)
        self.after(1000, self._watchdog)
        if args.port:
            self.port_var.set(args.port)
            self.after(300, self.connect)

    def _initial_geometry(self):
        """Size the window to what its contents need; maximise if the screen is smaller."""
        self.update_idletasks()
        sw, sh = self.winfo_screenwidth(), self.winfo_screenheight()
        need_w, need_h = self.winfo_reqwidth() + 16, self.winfo_reqheight() + 8
        w, h = min(need_w, sw - 20), min(need_h, sh - 70)
        self.minsize(min(need_w, sw - 20, S(1000)), min(h, S(600)))
        geo = self.prefs.get("geometry")
        if geo and not self.args.selftest:
            self.geometry(geo)
        else:
            self.geometry(f"{w}x{h}+{max(0, (sw - w) // 2)}+{max(0, (sh - h) // 3)}")
        if (need_w > sw - 20 or need_h > sh - 70) and sys.platform.startswith("win"):
            self.state("zoomed")

    # ------------------------------------------------------------------ style
    def _style(self):
        s = ttk.Style(self)
        if sys.platform.startswith("win") and "vista" in s.theme_names():
            s.theme_use("vista")
        else:
            s.theme_use("clam")
        s.configure("Big.TLabel", font=("Segoe UI", 12, "bold"))
        s.configure("Head.TLabel", font=("Segoe UI", 10, "bold"))
        s.configure("Value.TLabel", font=("Segoe UI", 10, "bold"))
        s.configure("Cal.TButton", font=("Segoe UI", 10, "bold"), padding=(10, 6))
        s.configure("Accent.TButton", font=("Segoe UI", 9, "bold"))
        s.configure("Danger.TButton", foreground=C_ERR)
        s.configure("Small.TButton", padding=(4, 1))
        s.configure("SmallDanger.TButton", padding=(4, 1), foreground=C_ERR)
        s.configure("TNotebook.Tab", padding=(14, 5), font=("Segoe UI", 9, "bold"))
        s.configure("Treeview", rowheight=22)

    # ------------------------------------------------------------------ toolbar
    def _build_toolbar(self):
        bar = ttk.Frame(self, padding=(8, 8, 8, 6))
        bar.pack(fill=tk.X)
        ttk.Label(bar, text="Port:").pack(side=tk.LEFT)
        self.port_var = tk.StringVar()
        self.port_cb = ttk.Combobox(bar, textvariable=self.port_var, width=34)
        self.port_cb.pack(side=tk.LEFT, padx=(4, 4))
        ttk.Button(bar, text="Refresh", command=self.refresh_ports).pack(side=tk.LEFT)
        ttk.Label(bar, text="Baud:").pack(side=tk.LEFT, padx=(12, 4))
        self.baud_var = tk.StringVar(value=self.prefs.get("baud", "115200"))
        ttk.Combobox(bar, textvariable=self.baud_var, values=BAUD_RATES, width=8, state="readonly").pack(side=tk.LEFT)
        self.conn_btn = ttk.Button(bar, text="Connect", style="Accent.TButton", command=self.toggle_connect, width=12)
        self.conn_btn.pack(side=tk.LEFT, padx=(12, 6))
        self.conn_lbl = ttk.Label(bar, text="\u25cf Disconnected", foreground=C_ERR, font=("Segoe UI", 10, "bold"))
        self.conn_lbl.pack(side=tk.LEFT, padx=4)
        ttk.Button(bar, text="Read all settings", command=self.read_all).pack(side=tk.RIGHT)
        self.autorc_var = tk.BooleanVar(value=self.prefs.get("auto_reconnect", True))
        ttk.Checkbutton(bar, text="Auto-reconnect", variable=self.autorc_var).pack(side=tk.RIGHT, padx=10)
        self.fw_lbl = ttk.Label(bar, text="", foreground=C_MUTED)
        self.fw_lbl.pack(side=tk.RIGHT, padx=10)

    # ------------------------------------------------------------------ live panel
    def _build_live(self, parent):
        lf = ttk.LabelFrame(parent, text=" Live readings ", padding=8)
        lf.pack(side=tk.LEFT, fill=tk.Y, padx=(0, 8), pady=4)
        row = ttk.Frame(lf)
        row.pack(fill=tk.X)
        g = ttk.Frame(row)
        g.pack(side=tk.LEFT)
        ttk.Label(g, text="Rudder angle", style="Head.TLabel").pack(anchor="w")
        self.gauge = RudderGauge(g)
        self.gauge.pack()
        o = ttk.Frame(row)
        o.pack(side=tk.LEFT, padx=(10, 0))
        ttk.Label(o, text="Oil level", style="Head.TLabel").pack(anchor="w")
        self.levelbar = LevelBar(o)
        self.levelbar.pack()

        grid = ttk.Frame(lf, padding=(0, 6, 0, 0))
        grid.pack(fill=tk.X)
        self.live = {}
        items = (("rudder", "Rudder"), ("sensv", "Rudder sensor"), ("pointer", "HMI pointer z0 / n0"),
                 ("oil", "Oil level"), ("oilv", "Float sensor"), ("vdd", "Supply (VDD)"),
                 ("hmi", "HMI display"), ("mode", "Mode"), ("alarms", "Alarms"))
        for i, (key, text) in enumerate(items):
            ttk.Label(grid, text=text + ":").grid(row=i, column=0, sticky="w", pady=0)
            lbl = ttk.Label(grid, text="--", style="Value.TLabel")
            lbl.grid(row=i, column=1, sticky="w", padx=(8, 0), pady=0)
            self.live[key] = lbl
        self.live["alarms"].configure(wraplength=250, justify=tk.LEFT)
        self.live["alarms"].grid_configure(columnspan=1)
        self.ack_btn = ttk.Button(grid, text="ACK", style="Small.TButton", width=5, command=lambda: self.send("ACK"))
        self.ack_btn.grid(row=len(items) - 1, column=2, sticky="ne", padx=(6, 0))
        self.ack_btn.grid_remove()

    # ------------------------------------------------------------------ tabs
    def _build_tabs(self, parent):
        self.nb = ttk.Notebook(parent)
        self.nb.pack(side=tk.LEFT, fill=tk.BOTH, expand=True, pady=4)
        self._tab_rudder()
        self._tab_float()
        self._tab_meter()
        self._tab_alarms()
        self._tab_device()

    # ---- Rudder calibration -------------------------------------------------
    def _tab_rudder(self):
        t = ttk.Frame(self.nb, padding=10)
        self.nb.add(t, text="Rudder calibration")

        lf = ttk.LabelFrame(t, text=" Calibrate with the sensor (recommended) ", padding=(10, 6))
        lf.pack(fill=tk.X)
        self.cal_now_lbl = ttk.Label(lf, text="Sensor now: --", style="Head.TLabel", foreground=C_ACCENT)
        self.cal_now_lbl.grid(row=0, column=0, columnspan=4, sticky="w", pady=(0, 6))
        steps = (("CENTRE", "1", "Record CENTRE  (0\u00b0)", "Rudder amidships  \u2192  sensor at 180\u00b0"),
                 ("MAX", "2", "Record MAX  (+45\u00b0)", "Rudder hard over to +45\u00b0  \u2192  sensor at 225\u00b0"),
                 ("MIN", "3", "Record MIN  (\u221245\u00b0)", "Rudder hard over to \u221245\u00b0  \u2192  sensor at 135\u00b0"))
        self.cal_step_lbl = {}
        for i, (cmd, num, btn, desc) in enumerate(steps, start=1):
            ttk.Label(lf, text=num, style="Big.TLabel", foreground=C_ACCENT).grid(row=i, column=0, padx=(0, 8))
            ttk.Button(lf, text=btn, style="Cal.TButton", width=22,
                       command=lambda c=cmd, d=desc: self.capture_cal(c, d)).grid(row=i, column=1, sticky="w", pady=3)
            ttk.Label(lf, text=desc).grid(row=i, column=2, sticky="w", padx=12)
            sl = ttk.Label(lf, text="", foreground=C_OK)
            sl.grid(row=i, column=3, sticky="w")
            self.cal_step_lbl[cmd] = sl
        ttk.Label(lf, text="Order: CENTRE, MAX, MIN.  Each step averages 32 readings and is saved automatically.",
                  foreground=C_MUTED).grid(row=4, column=0, columnspan=4, sticky="w", pady=(4, 0))

        lf2 = ttk.LabelFrame(t, text=" Stored calibration voltages ", padding=(10, 6))
        lf2.pack(fill=tk.X, pady=(8, 0))
        for c, h in enumerate(("Point", "Default", "On device", "New value (V)", "", "")):
            ttk.Label(lf2, text=h, style="Head.TLabel").grid(row=0, column=c, sticky="w", padx=(0, 14))
        rows = (("CENTRE", "CENTRE  (0\u00b0)", rp.DEFAULTS["cal_centre"], True),
                ("MAX", "MAX  (+45\u00b0)", rp.DEFAULTS["cal_max"], True),
                ("MIN", "MIN  (\u221245\u00b0)", rp.DEFAULTS["cal_min"], True),
                ("SHORTV", "Short-circuit below", rp.DEFAULTS["ang_short"], False),
                ("OPENV", "Open-circuit above", rp.DEFAULTS["ang_open"], False))
        self.cal_lbl, self.cal_new = {}, {}
        for r, (key, name, dflt, can_live) in enumerate(rows, start=1):
            ttk.Label(lf2, text=name).grid(row=r, column=0, sticky="w", pady=1)
            ttk.Label(lf2, text=f"{dflt:.4f} V", foreground=C_MUTED).grid(row=r, column=1, sticky="w")
            lbl = ttk.Label(lf2, text="--", style="Value.TLabel")
            lbl.grid(row=r, column=2, sticky="w")
            self.cal_lbl[key] = lbl
            var = tk.StringVar()
            ent = ttk.Entry(lf2, textvariable=var, width=10)
            ent.grid(row=r, column=3, sticky="w")
            ent.bind("<Return>", lambda e, k=key: self.write_angle(k))
            self.cal_new[key] = var
            ttk.Button(lf2, text="Write", style="Small.TButton", width=7,
                       command=lambda k=key: self.write_angle(k)).grid(row=r, column=4, padx=6)
            if can_live:
                ttk.Button(lf2, text="\u2190 Use sensor now", style="Small.TButton",
                           command=lambda v=var: self.fill_live(v, "sensor")).grid(row=r, column=5, sticky="w")
        self.cal_health = ttk.Label(lf2, text="", foreground=C_MUTED, wraplength=640, justify=tk.LEFT)
        self.cal_health.grid(row=6, column=0, columnspan=6, sticky="w", pady=(8, 0))

        # The two action buttons sit in the free space beside the short/open rows,
        # so they never need extra height (fits 1366x768 laptop screens).
        ttk.Button(lf2, text="Read from device", style="Small.TButton", command=lambda: self.send("STATUS")).grid(
            row=4, column=5, sticky="we")
        ttk.Button(lf2, text="Restore defaults", style="SmallDanger.TButton",
                   command=lambda: self.confirm_send(
                       "DEFAULTS ANGLE", "Restore the default rudder calibration?\n\nCENTRE 1.6500 V, MAX 2.0625 V, "
                                         "MIN 1.2375 V, wire-fault 0.100 / 3.200 V, alarm 48\u00b0.\n\n"
                                         "The current calibration will be lost.")).grid(
            row=5, column=5, sticky="we")

    # ---- Float sensor --------------------------------------------------------
    def _tab_float(self):
        t = ttk.Frame(self.nb, padding=(10, 6))
        self.nb.add(t, text="Float sensor (13 levels)")
        self.float_tab = t
        self.oil_disabled_lbl = ttk.Label(t, text="This device runs firmware OPTION 1 (rudder angle only): the "
                                                  "hydraulic oil level function is disabled.",
                                          foreground=C_ERR, font=("Segoe UI", 10, "bold"))
        ttk.Label(t, text="Float at a level \u2192 \u201cRecord\u201d, or type a voltage \u2192 \u201cWrite\u201d."
                          "   Level 1 = empty, 13 = full.", foreground=C_MUTED).pack(anchor="w")
        body = ttk.Frame(t)
        body.pack(fill=tk.BOTH, expand=True, pady=(4, 0))

        tbl = ttk.Frame(body)
        tbl.pack(side=tk.LEFT, anchor="n")
        for c, h in enumerate(("Level", "Default", "On device", "\u2248 Ohm", "New (V)", "", "")):
            ttk.Label(tbl, text=h, style="Head.TLabel").grid(row=0, column=c, sticky="w", padx=(0, 8))
        self.lv_name, self.lv_lbl, self.lv_ohm, self.lv_new = [], [], [], []
        self.float_widgets = []
        for i in range(NUM_LEVELS):
            n = i + 1
            r = i + 1
            name = ttk.Label(tbl, text=f"{n:2d}  ({rp.level_percent(n)}%)")
            name.grid(row=r, column=0, sticky="w", pady=0)
            self.lv_name.append(name)
            ttk.Label(tbl, text=f"{rp.default_level_volts(n):.4f}", foreground=C_MUTED).grid(row=r, column=1, sticky="w")
            lbl = ttk.Label(tbl, text="--", style="Value.TLabel")
            lbl.grid(row=r, column=2, sticky="w")
            self.lv_lbl.append(lbl)
            ohm = ttk.Label(tbl, text="--", foreground=C_MUTED)
            ohm.grid(row=r, column=3, sticky="w")
            self.lv_ohm.append(ohm)
            var = tk.StringVar()
            ent = ttk.Entry(tbl, textvariable=var, width=8)
            ent.grid(row=r, column=4, sticky="w")
            ent.bind("<Return>", lambda e, k=n: self.write_level(k))
            self.lv_new.append(var)
            b1 = ttk.Button(tbl, text="Record", style="Small.TButton", width=7,
                            command=lambda k=n: self.send(f"LEVEL {k}", refresh=("LEVELS",)))
            b1.grid(row=r, column=5, padx=(6, 2))
            b2 = ttk.Button(tbl, text="Write", style="Small.TButton", width=7, command=lambda k=n: self.write_level(k))
            b2.grid(row=r, column=6)
            self.float_widgets += [ent, b1, b2]

        side = ttk.Frame(body)
        side.pack(side=tk.LEFT, fill=tk.Y, padx=(12, 0), anchor="n")
        lf = ttk.LabelFrame(side, text=" Float sensor now ", padding=8)
        lf.pack(fill=tk.X)
        self.float_now_lbl = ttk.Label(lf, text="--", style="Big.TLabel", foreground=C_ACCENT)
        self.float_now_lbl.pack(anchor="w")
        self.float_now_sub = ttk.Label(lf, text="", foreground=C_MUTED)
        self.float_now_sub.pack(anchor="w")

        wz = ttk.LabelFrame(side, text=" Guided calibration ", padding=8)
        wz.pack(fill=tk.X, pady=(8, 0))
        ttk.Label(wz, text="Move the float to the level,\nwait until it settles, record.",
                  foreground=C_MUTED).grid(row=0, column=0, columnspan=3, sticky="w")
        ttk.Label(wz, text="Next level:").grid(row=1, column=0, sticky="w", pady=4)
        self.wiz_var = tk.IntVar(value=1)
        sp = ttk.Spinbox(wz, from_=1, to=NUM_LEVELS, textvariable=self.wiz_var, width=4)
        sp.grid(row=1, column=1, sticky="w", padx=4)
        wb = ttk.Button(wz, text="Record  \u25b6  next", style="Accent.TButton", command=self.wizard_record)
        wb.grid(row=2, column=0, columnspan=3, sticky="we", pady=(2, 0))
        self.wiz_msg = ttk.Label(wz, text="", foreground=C_OK, wraplength=180)
        self.wiz_msg.grid(row=3, column=0, columnspan=3, sticky="w", pady=(4, 0))
        self.float_widgets += [sp, wb]

        th = ttk.LabelFrame(side, text=" Wire fault thresholds ", padding=8)
        th.pack(fill=tk.X, pady=(8, 0))
        self.short_var, e1 = labeled_entry(th, 0, "Short below V", 6)
        b1 = ttk.Button(th, text="Write", style="Small.TButton", width=7, command=lambda: self.write_float_thresh("SHORTV"))
        b1.grid(row=0, column=2)
        self.open_var, e2 = labeled_entry(th, 1, "Open above V", 6)
        b2 = ttk.Button(th, text="Write", style="Small.TButton", width=7, command=lambda: self.write_float_thresh("OPENV"))
        b2.grid(row=1, column=2)
        ttk.Label(th, text="0 V = wire shorted\n3.3 V (reads 2.048) = open",
                  foreground=C_MUTED).grid(row=2, column=0, columnspan=3, sticky="w", pady=(4, 0))
        self.float_widgets += [e1, e2, b1, b2]

        bf = ttk.Frame(tbl)
        bf.grid(row=NUM_LEVELS + 1, column=0, columnspan=7, sticky="w", pady=(6, 0))
        for text, cmd, style in (("Read levels from device", lambda: self.send("LEVELS"), "TButton"),
                                 ("Write all new values", self.write_all_levels, "TButton"),
                                 ("Restore default level table", lambda: self.confirm_send(
                                     "DEFAULTS LEVEL", "Restore the default 13-level table and fault thresholds?\n\n"
                                                       "All recorded level voltages will be replaced."),
                                  "Danger.TButton")):
            b = ttk.Button(bf, text=text, style=style, command=cmd)
            b.pack(side=tk.LEFT, padx=(0, 6))
            self.float_widgets.append(b)
        self.levels_warn_lbl = ttk.Label(side, text="", foreground=C_ERR, wraplength=180)
        self.levels_warn_lbl.pack(anchor="w", pady=(4, 0))

    # ---- Meter / HMI test -----------------------------------------------------
    def _tab_meter(self):
        t = ttk.Frame(self.nb, padding=10)
        self.nb.add(t, text="HMI meter & test")
        top = ttk.Frame(t)
        top.pack(fill=tk.X)

        # ---- Pointer 1 (z0 meter)
        lf = ttk.LabelFrame(top, text=" Pointer 1  -  z0 meter ", padding=8)
        lf.pack(side=tk.LEFT, fill=tk.Y, anchor="n")
        self.m_centre, _ = labeled_entry(lf, 0, "Value at rudder 0", 6)
        ttk.Button(lf, text="Write", style="Small.TButton", width=6,
                   command=lambda: self.write_meter("CENTRE", self.m_centre)).grid(row=0, column=2)
        self.m_scale, _ = labeled_entry(lf, 1, "Pointer \u00b0 per rudder \u00b0", 6)
        ttk.Button(lf, text="Write", style="Small.TButton", width=6,
                   command=lambda: self.write_meter("SCALE", self.m_scale)).grid(row=1, column=2)
        self.m_limit, _ = labeled_entry(lf, 2, "Limit rudder angle \u00b1", 6)
        ttk.Button(lf, text="Write", style="Small.TButton", width=6,
                   command=lambda: self.write_meter("LIMIT", self.m_limit)).grid(row=2, column=2)
        ttk.Label(lf, text="Direction").grid(row=3, column=0, sticky="w", pady=3)
        df = ttk.Frame(lf)
        df.grid(row=3, column=1, columnspan=1, sticky="w", padx=6)
        self.m_dir = tk.StringVar(value="1")
        ttk.Radiobutton(df, text="Normal", value="1", variable=self.m_dir, command=self.update_preview).pack(anchor="w")
        ttk.Radiobutton(df, text="Reversed", value="-1", variable=self.m_dir,
                        command=self.update_preview).pack(anchor="w")
        ttk.Button(lf, text="Write", style="Small.TButton", width=6,
                   command=lambda: self.send(f"METER DIR {self.m_dir.get()}")).grid(row=3, column=2)
        ttk.Label(lf, text="Defaults: 0, 2.0, 45, Normal", foreground=C_MUTED).grid(
            row=4, column=0, columnspan=4, sticky="w", pady=(2, 0))
        bf = ttk.Frame(lf)
        bf.grid(row=5, column=0, columnspan=4, sticky="w", pady=(6, 0))
        ttk.Button(bf, text="Show mapping", command=lambda: self.send("METER")).pack(side=tk.LEFT)
        ttk.Button(bf, text="Restore defaults", style="Danger.TButton",
                   command=lambda: self.confirm_send("DEFAULTS METER", "Restore the default pointer 1 (z0) mapping?\n\n"
                                                     "Centre 0, scale 2.0, normal direction, limit 45\u00b0.")
                   ).pack(side=tk.LEFT, padx=6)
        for v in (self.m_centre, self.m_scale, self.m_limit):
            v.trace_add("write", lambda *a: self.update_preview())

        # ---- Pointer 2 (z1 boat graphic) - configured independently
        lf2 = ttk.LabelFrame(top, text=" Pointer 2  -  z1 boat graphic ", padding=8)
        lf2.pack(side=tk.LEFT, fill=tk.Y, anchor="n", padx=(8, 0))
        self.m2 = {}
        for row, (key, text) in enumerate((("LEFT", "Value at \u221245\u00b0"), ("ZERO", "Value at 0\u00b0"),
                                           ("RIGHT", "Value at +45\u00b0"))):
            var, _ = labeled_entry(lf2, row, text, 6)
            ttk.Button(lf2, text="Write", style="Small.TButton", width=6,
                       command=lambda k=key, v=var: self.try_cmd(rp.cmd_meter2, k, v.get())).grid(row=row, column=2)
            var.trace_add("write", lambda *a: self.update_preview())
            self.m2[key] = var
        ttk.Label(lf2, text="Defaults: 45, 0, 315\nTurns the short way across 0/360.", foreground=C_MUTED,
                  justify=tk.LEFT).grid(row=3, column=0, columnspan=4, sticky="w", pady=3)
        bf2 = ttk.Frame(lf2)
        bf2.grid(row=4, column=0, columnspan=4, sticky="w", pady=(6, 0))
        ttk.Button(bf2, text="Show mapping", command=lambda: self.send("METER2")).pack(side=tk.LEFT)
        ttk.Button(bf2, text="Restore defaults", style="Danger.TButton",
                   command=lambda: self.confirm_send("DEFAULTS METER2", "Restore the default pointer 2 (z1) mapping?"
                                                     "\n\n\u221245\u00b0 \u2192 45,  0\u00b0 \u2192 0,  "
                                                     "+45\u00b0 \u2192 315.")).pack(side=tk.LEFT, padx=6)

        # ---- Preview of both pointers
        pv = ttk.LabelFrame(top, text=" Mapping preview ", padding=8)
        pv.pack(side=tk.LEFT, fill=tk.BOTH, expand=True, padx=(8, 0), anchor="n")
        self.preview = ttk.Treeview(pv, columns=("rudder", "z0", "z1"), show="headings", height=7)
        for col, txt, w in (("rudder", "Rudder", 58), ("z0", "z0", 46), ("z1", "z1", 46)):
            self.preview.heading(col, text=txt)
            self.preview.column(col, width=w, minwidth=40, anchor="center")
        self.preview.pack(fill=tk.BOTH, expand=True)

        tf = ttk.LabelFrame(t, text=" Display test  (stops rudder tracking until AUTO) ", padding=10)
        tf.pack(fill=tk.X, pady=(10, 0))
        self.test_var = tk.DoubleVar(value=0.0)
        self.test_lbl = ttk.Label(tf, text="+0.0\u00b0", style="Big.TLabel", width=8)
        self.test_lbl.grid(row=0, column=0, sticky="w")
        self.test_scale = ttk.Scale(tf, from_=-45, to=45, variable=self.test_var, orient=tk.HORIZONTAL, length=520,
                                    command=lambda v: self.test_lbl.configure(text=f"{float(v):+.1f}\u00b0"))
        self.test_scale.grid(row=0, column=1, columnspan=8, sticky="we", padx=8)
        self.test_scale.bind("<ButtonRelease-1>", lambda e: self.slider_released())
        self.test_live = tk.BooleanVar(value=True)
        ttk.Checkbutton(tf, text="Send when the slider is released", variable=self.test_live).grid(
            row=0, column=9, sticky="w")
        qf = ttk.Frame(tf)
        qf.grid(row=1, column=0, columnspan=10, sticky="w", pady=(8, 0))
        ttk.Label(qf, text="Quick:").pack(side=tk.LEFT)
        for d in (-45, -30, -15, 0, 15, 30, 45):
            ttk.Button(qf, text=f"{d:+d}\u00b0" if d else "0\u00b0", width=6, style="Small.TButton",
                       command=lambda d=d: self.test_move(d)).pack(side=tk.LEFT, padx=2)
        ttk.Button(qf, text="Show slider angle", command=lambda: self.test_move(self.test_var.get())).pack(
            side=tk.LEFT, padx=(12, 2))
        af = ttk.Frame(tf)
        af.grid(row=2, column=0, columnspan=10, sticky="w", pady=(10, 0))
        ttk.Button(af, text="Full sweep test", command=lambda: self.send("SWEEP")).pack(side=tk.LEFT)
        ttk.Button(af, text="Re-sync HMI  (HOME)", command=lambda: self.send("HOME")).pack(side=tk.LEFT, padx=8)
        ttk.Button(af, text="Resume rudder tracking  (AUTO)", style="Cal.TButton",
                   command=lambda: self.send("AUTO")).pack(side=tk.LEFT, padx=8)
        self.mode_lbl = ttk.Label(af, text="", style="Head.TLabel")
        self.mode_lbl.pack(side=tk.LEFT, padx=12)

    # ---- Alarms & buzzer -------------------------------------------------------
    def _tab_alarms(self):
        t = ttk.Frame(self.nb, padding=10)
        self.nb.add(t, text="Alarms & buzzer")
        left = ttk.Frame(t)
        left.pack(side=tk.LEFT, fill=tk.Y, anchor="n")

        bz = ttk.LabelFrame(left, text=" HMI buzzer pattern  (repeats while an alarm is active) ", padding=10)
        bz.pack(fill=tk.X)
        ttk.Label(bz, text="Preset").grid(row=0, column=0, sticky="w")
        self.buz_preset = ttk.Combobox(bz, values=list(BUZZER_PRESETS), state="readonly", width=28)
        self.buz_preset.grid(row=0, column=1, columnspan=3, sticky="w", padx=6, pady=3)
        self.buz_preset.bind("<<ComboboxSelected>>", self.apply_preset)
        ttk.Label(bz, text="ON time (ms)").grid(row=1, column=0, sticky="w")
        self.buz_on = tk.StringVar(value="1000")
        ttk.Spinbox(bz, from_=50, to=60000, increment=50, textvariable=self.buz_on, width=8).grid(
            row=1, column=1, sticky="w", padx=6, pady=3)
        ttk.Label(bz, text="OFF time (ms)").grid(row=1, column=2, sticky="w", padx=(10, 0))
        self.buz_off = tk.StringVar(value="2000")
        ttk.Spinbox(bz, from_=50, to=60000, increment=50, textvariable=self.buz_off, width=8).grid(
            row=1, column=3, sticky="w", padx=6)
        ttk.Button(bz, text="Write", style="Small.TButton", width=7, command=self.write_buzzer).grid(row=1, column=4)
        self.buz_prev = BuzzerPreview(bz)
        self.buz_prev.grid(row=2, column=0, columnspan=5, sticky="w", pady=(6, 4))
        for v in (self.buz_on, self.buz_off):
            v.trace_add("write", lambda *a: self.buz_prev.show(self.buz_on.get(), self.buz_off.get()))
        self.buz_prev.show(1000, 2000)
        ef = ttk.Frame(bz)
        ef.grid(row=3, column=0, columnspan=5, sticky="w", pady=(4, 0))
        self.buz_en = tk.StringVar(value="ENABLE")
        ttk.Radiobutton(ef, text="Buzzer enabled", value="ENABLE", variable=self.buz_en).pack(side=tk.LEFT)
        ttk.Radiobutton(ef, text="Disabled (silent)", value="DISABLE", variable=self.buz_en).pack(side=tk.LEFT, padx=8)
        ttk.Button(ef, text="Write", style="Small.TButton", width=7,
                   command=lambda: self.send(f"BUZZER {self.buz_en.get()}")).pack(side=tk.LEFT)
        ttk.Button(ef, text="\u266a Test beep", command=lambda: self.send("BUZZER TEST")).pack(side=tk.LEFT, padx=12)
        self.buz_state_lbl = ttk.Label(bz, text="", foreground=C_MUTED)
        self.buz_state_lbl.grid(row=4, column=0, columnspan=5, sticky="w", pady=(6, 0))

        th = ttk.LabelFrame(left, text=" Alarm thresholds ", padding=10)
        th.pack(fill=tk.X, pady=(10, 0))
        self.al_rudder, _ = labeled_entry(th, 0, "Rudder over-limit alarm above \u00b1", 8, "deg  (default 48)")
        ttk.Button(th, text="Write", style="Small.TButton", width=7, command=self.write_rudder_alarm).grid(row=0, column=2)
        ttk.Label(th, text="Low oil level alarm at level \u2264").grid(row=1, column=0, sticky="w", pady=3)
        self.al_low = ttk.Combobox(th, values=["Off"] + [str(i) for i in range(1, NUM_LEVELS + 1)],
                                   state="readonly", width=6)
        self.al_low.grid(row=1, column=1, sticky="w", padx=6)
        self.al_low_btn = ttk.Button(th, text="Write", style="Small.TButton", width=7, command=self.write_low_level)
        self.al_low_btn.grid(row=1, column=2)
        ttk.Label(th, text="(default 2)", foreground=C_MUTED).grid(row=1, column=3, sticky="w", padx=4)

        right = ttk.Frame(t)
        right.pack(side=tk.LEFT, fill=tk.BOTH, expand=True, padx=(12, 0))
        al = ttk.LabelFrame(right, text=" Active alarms ", padding=8)
        al.pack(fill=tk.BOTH, expand=True)
        self.alarm_tree = ttk.Treeview(al, columns=("alarm", "state", "since"), show="headings", height=6)
        for c, w, txt in (("alarm", 190, "Alarm"), ("state", 110, "State"), ("since", 64, "Since")):
            self.alarm_tree.heading(c, text=txt)
            self.alarm_tree.column(c, width=w, minwidth=50, anchor="w")
        self.alarm_tree.tag_configure("new", foreground=C_ERR)
        self.alarm_tree.tag_configure("ack", foreground=C_WARN)
        self.alarm_tree.pack(fill=tk.BOTH, expand=True)
        bf = ttk.Frame(al)
        bf.pack(fill=tk.X, pady=(6, 0))
        ttk.Button(bf, text="Refresh list", command=lambda: self.send("ALARMS")).pack(side=tk.LEFT)
        ttk.Button(bf, text="Acknowledge (ACK)", style="Accent.TButton",
                   command=lambda: self.send("ACK")).pack(side=tk.LEFT, padx=8)
        hf = ttk.LabelFrame(right, text=" Alarm history  (this session) ", padding=8)
        hf.pack(fill=tk.BOTH, expand=True, pady=(8, 0))
        self.hist_tree = ttk.Treeview(hf, columns=("time", "event", "alarm"), show="headings", height=6)
        for c, w, txt in (("time", 64, "Time"), ("event", 70, "Event"), ("alarm", 230, "Alarm")):
            self.hist_tree.heading(c, text=txt)
            self.hist_tree.column(c, width=w, minwidth=50, anchor="w")
        self.hist_tree.tag_configure("raised", foreground=C_ERR)
        self.hist_tree.tag_configure("cleared", foreground=C_OK)
        self.hist_tree.pack(fill=tk.BOTH, expand=True)

    # ---- Device -------------------------------------------------------------------
    def _tab_device(self):
        t = ttk.Frame(self.nb, padding=10)
        self.nb.add(t, text="Device")
        left = ttk.Frame(t)
        left.pack(side=tk.LEFT, fill=tk.Y, anchor="n")

        inf = ttk.LabelFrame(left, text=" Device information ", padding=10)
        inf.pack(fill=tk.X)
        self.info = {}
        for i, (k, txt) in enumerate((("fw", "Firmware"), ("option", "Build option"), ("uptime", "Uptime"),
                                      ("hmi", "HMI"), ("adc", "ADC (ADS1115)"), ("port", "Connection"))):
            ttk.Label(inf, text=txt + ":").grid(row=i, column=0, sticky="w", pady=1)
            lbl = ttk.Label(inf, text="--", style="Value.TLabel")
            lbl.grid(row=i, column=1, sticky="w", padx=8)
            self.info[k] = lbl

        dg = ttk.LabelFrame(left, text=" Diagnostics ", padding=10)
        dg.pack(fill=tk.X, pady=(10, 0))
        bf = ttk.Frame(dg)
        bf.pack(fill=tk.X)
        ttk.Button(bf, text="Detailed status", command=lambda: self.send("STATUS")).pack(side=tk.LEFT)
        ttk.Button(bf, text="Raw ADC voltages", command=lambda: self.send("RAW")).pack(side=tk.LEFT, padx=6)
        ttk.Button(bf, text="Command list (HELP)", command=lambda: self.send("HELP")).pack(side=tk.LEFT)
        self.raw_tree = ttk.Treeview(dg, columns=("ch", "use", "raw", "pin", "corr", "avg"), show="headings", height=4)
        for c, w, txt in (("ch", 46, "Input"), ("use", 84, "Use"), ("raw", 60, "Counts"), ("pin", 64, "Pin V"),
                          ("corr", 84, "Corrected V"), ("avg", 72, "Average V")):
            self.raw_tree.heading(c, text=txt)
            self.raw_tree.column(c, width=w, anchor="center")
        self.raw_tree.pack(fill=tk.X, pady=(8, 0))
        for ch, use in ((0, "Angle sensor"), (1, "Float sensor"), (2, "GND ref"), (3, "VDD ref")):
            self.raw_tree.insert("", tk.END, iid=f"ain{ch}", values=(f"AIN{ch}", use, "--", "--", "--", "--"))

        sc = ttk.LabelFrame(left, text=" Supply correction ", padding=10)
        sc.pack(fill=tk.X, pady=(10, 0))
        self.ratio_var = tk.StringVar(value="ON")
        ttk.Radiobutton(sc, text="ON  (correct using measured VDD, AIN3)", value="ON",
                        variable=self.ratio_var).grid(row=0, column=0, sticky="w")
        ttk.Radiobutton(sc, text="OFF", value="OFF", variable=self.ratio_var).grid(row=1, column=0, sticky="w")
        ttk.Button(sc, text="Write", style="Small.TButton", width=7, command=self.write_ratio).grid(row=0, column=1, padx=8)

        right = ttk.Frame(t)
        right.pack(side=tk.LEFT, fill=tk.BOTH, expand=True, padx=(12, 0), anchor="n")
        bk = ttk.LabelFrame(right, text=" Backup, restore & report ", padding=10)
        bk.pack(fill=tk.X)
        ttk.Button(bk, text="Backup settings to file...", command=self.backup).pack(fill=tk.X, pady=2)
        ttk.Button(bk, text="Restore from file...", command=self.restore).pack(fill=tk.X, pady=2)
        ttk.Button(bk, text="Calibration report...", command=self.save_report).pack(fill=tk.X, pady=2)
        ttk.Label(bk, text="A backup holds the rudder and float calibration, thresholds, meter mapping, buzzer "
                           "and supply settings. Restore writes it to this or another device and verifies it.",
                  foreground=C_MUTED, wraplength=250, justify=tk.LEFT).pack(anchor="w", pady=(4, 0))
        self.restore_lbl = ttk.Label(bk, text="", wraplength=250, justify=tk.LEFT)
        self.restore_lbl.pack(anchor="w", pady=(4, 0))
        self.restore_pb = ttk.Progressbar(bk, mode="determinate", length=240)

        mem = ttk.LabelFrame(right, text=" Settings memory ", padding=10)
        mem.pack(fill=tk.X, pady=(10, 0))
        ttk.Button(mem, text="Save to flash", command=lambda: self.send("SAVE")).pack(fill=tk.X, pady=2)
        ttk.Button(mem, text="Reload from flash", command=lambda: self.send("LOAD", refresh=("STATUS",))).pack(
            fill=tk.X, pady=2)
        ttk.Button(mem, text="Factory defaults (all)", style="Danger.TButton",
                   command=lambda: self.confirm_send(
                       "DEFAULTS ALL", "Reset EVERYTHING to factory defaults?\n\nRudder calibration, all 13 float "
                                       "levels, thresholds, meter, alarm and buzzer settings will be lost.\n\n"
                                       "Tip: save a backup first (Device tab).")).pack(fill=tk.X, pady=2)
        ttk.Label(mem, text="Calibration and settings are saved automatically when written.",
                  foreground=C_MUTED, wraplength=250, justify=tk.LEFT).pack(anchor="w", pady=(4, 0))

    # ------------------------------------------------------------------ console
    def _build_console(self, body):
        lf = ttk.LabelFrame(body, text=" Serial console ", padding=6)
        body.add(lf, weight=1)
        row = ttk.Frame(lf)
        row.pack(side=tk.BOTTOM, fill=tk.X, pady=(6, 0))
        tf = ttk.Frame(lf)
        tf.pack(fill=tk.BOTH, expand=True)
        self.console = tk.Text(tf, height=5, wrap="none", font=("Consolas", 9), bg="#fbfbfb", state=tk.DISABLED,
                               relief=tk.FLAT, borderwidth=1)
        sb = ttk.Scrollbar(tf, command=self.console.yview)
        self.console.configure(yscrollcommand=sb.set)
        self.console.pack(side=tk.LEFT, fill=tk.BOTH, expand=True)
        sb.pack(side=tk.RIGHT, fill=tk.Y)
        for tag, kw in (("tx", dict(foreground=C_ACCENT, font=("Consolas", 9, "bold"))),
                        ("echo", dict(foreground="#999999")), ("err", dict(foreground=C_ERR)),
                        ("ok", dict(foreground=C_OK)), ("warn", dict(foreground=C_WARN)),
                        ("alarm", dict(foreground=C_ERR, font=("Consolas", 9, "bold"))),
                        ("live", dict(foreground="#8a8a8a")), ("muted", dict(foreground="#999999")),
                        ("ts", dict(foreground="#b0b0b0"))):
            self.console.tag_configure(tag, **kw)

        ttk.Label(row, text="Command:").pack(side=tk.LEFT)
        self.cmd_var = tk.StringVar()
        ent = ttk.Entry(row, textvariable=self.cmd_var, width=36, font=("Consolas", 10))
        ent.pack(side=tk.LEFT, padx=4)
        ent.bind("<Return>", lambda e: self.send_manual())
        ent.bind("<Up>", lambda e: self.history(-1))
        ent.bind("<Down>", lambda e: self.history(1))
        ttk.Button(row, text="Send", command=self.send_manual).pack(side=tk.LEFT)
        self.show_mon = tk.BooleanVar(value=self.prefs.get("show_live", False))
        ttk.Checkbutton(row, text="Show live lines", variable=self.show_mon).pack(side=tk.LEFT, padx=(12, 4))
        self.show_ts = tk.BooleanVar(value=self.prefs.get("timestamps", False))
        ttk.Checkbutton(row, text="Timestamps", variable=self.show_ts).pack(side=tk.LEFT, padx=4)
        ttk.Button(row, text="Clear", command=self.clear_console).pack(side=tk.LEFT, padx=4)
        ttk.Button(row, text="Save log...", command=self.save_log).pack(side=tk.LEFT)
        ttk.Separator(row, orient=tk.VERTICAL).pack(side=tk.LEFT, fill=tk.Y, padx=10)
        self.live_on = tk.BooleanVar(value=self.prefs.get("live_updates", True))
        ttk.Checkbutton(row, text="Live updates every", variable=self.live_on,
                        command=self.apply_monitor).pack(side=tk.LEFT)
        self.mon_var = tk.StringVar(value=str(self.prefs.get("mon_ms", 500)))
        ttk.Spinbox(row, from_=100, to=10000, increment=100, textvariable=self.mon_var, width=6).pack(side=tk.LEFT,
                                                                                                    padx=4)
        ttk.Label(row, text="ms").pack(side=tk.LEFT)
        ttk.Button(row, text="Apply", command=self.apply_monitor).pack(side=tk.LEFT, padx=4)

    def _build_statusbar(self):
        sb = ttk.Frame(self, relief=tk.SUNKEN)
        sb.pack(fill=tk.X, side=tk.BOTTOM)
        self.status = ttk.Label(sb, text="Select the device's COM port and click Connect.", anchor="w")
        self.status.pack(side=tk.LEFT, fill=tk.X, expand=True, padx=4)
        self.counter_lbl = ttk.Label(sb, text="", foreground=C_MUTED)
        self.counter_lbl.pack(side=tk.RIGHT, padx=6)

    # ================================================================== connection
    def refresh_ports(self):
        ports = sorted(serial.tools.list_ports.comports(), key=lambda p: p.device)
        items, best = [], None
        for p in ports:
            desc = p.description if p.description and p.description != "n/a" else ""
            item = f"{p.device}  -  {desc}" if desc else p.device
            items.append(item)
            if best is None and (p.vid == ESPRESSIF_VID or any(h in (desc or "").upper() for h in PORT_HINTS)):
                best = item
        self.port_cb["values"] = items
        cur = self.port_var.get().split("  -  ")[0].strip()
        last = self.prefs.get("port", "")
        if not any(i.split("  -  ")[0] == cur for i in items) or not cur:
            pick = next((i for i in items if i.split("  -  ")[0] == last), None) or best or (items[0] if items else "")
            if pick or not cur:
                self.port_var.set(pick)
        self.set_status(f"{len(items)} serial port(s) found." if items else
                        "No serial ports found. Plug in the device and click Refresh.")

    def toggle_connect(self):
        if self.link.is_open:
            self.user_disconnected = True
            self.disconnect("Disconnected.")
        else:
            self.connect()

    def connect(self, quiet=False):
        port = self.port_var.get().split("  -  ")[0].strip()
        if not port:
            if not quiet:
                messagebox.showwarning(APP_NAME, "Select a COM port first.")
            return False
        try:
            self.link.open(port, int(self.baud_var.get()))
        except Exception as e:
            if not quiet:
                messagebox.showerror(APP_NAME, f"Could not open {port}:\n\n{e}\n\n"
                                               "Close any other program using the port (Arduino IDE, terminal).")
            return False
        self.user_disconnected = False
        self.reconnect_at = 0.0
        self.st = rp.DeviceState()
        self.alarm_first_seen.clear()
        self.conn_btn.configure(text="Disconnect")
        self.conn_lbl.configure(text=f"\u25cf Connected to {port}", foreground=C_OK)
        self.log(f"--- connected to {port} @ {self.baud_var.get()} ---", "muted")
        self.set_status(f"Connected to {port}. Reading settings...")
        self.prefs["port"], self.prefs["baud"] = port, self.baud_var.get()
        self.refresh_all_views()
        self.after(400, self.read_all)
        return True

    def disconnect(self, why="Disconnected.", lost=False):
        self.link.close()
        self.conn_btn.configure(text="Connect")
        self.conn_lbl.configure(text="\u25cf Disconnected" if not lost else "\u25cf Connection lost", foreground=C_ERR)
        self.log(f"--- {why} ---", "err" if lost else "muted")
        self.set_status(why, C_ERR if lost else None)
        self.gauge.set_angle(None)
        self.refresh_all_views()

    def on_close(self):
        self.prefs.update(geometry=self.geometry(), mon_ms=self.mon_var.get(), live_updates=self.live_on.get(),
                          show_live=self.show_mon.get(), timestamps=self.show_ts.get(),
                          auto_reconnect=self.autorc_var.get())
        save_prefs(self.prefs)
        self.link.close()
        self.destroy()

    # ================================================================== sending
    def send(self, cmd, refresh=(), quiet=False):
        if not self.link.is_open:
            self.set_status("Not connected - select a port and click Connect.", C_ERR)
            if not quiet:
                self.bell()
            return False
        try:
            self.link.send(cmd)
        except Exception as e:
            self.disconnect(f"Connection lost: {e}", lost=True)
            return False
        self.tx_count += 1
        self.log(f"\u2192 {cmd}", "tx")
        self.set_status(f"Sent: {cmd}")
        for i, r in enumerate(refresh):
            self.after(250 + 150 * i, lambda r=r: self.send(r, quiet=True))
        return True

    def confirm_send(self, cmd, question):
        if messagebox.askyesno(APP_NAME, question, icon="warning"):
            self.send(cmd, refresh=("STATUS",))

    def send_manual(self):
        cmd = self.cmd_var.get().strip()
        if not cmd:
            return
        if self.send(cmd):
            if not self.cmd_history or self.cmd_history[-1] != cmd:
                self.cmd_history.append(cmd)
            self.hist_pos = len(self.cmd_history)
            self.cmd_var.set("")

    def history(self, step):
        if not self.cmd_history:
            return "break"
        self.hist_pos = max(0, min(len(self.cmd_history), self.hist_pos + step))
        self.cmd_var.set(self.cmd_history[self.hist_pos] if self.hist_pos < len(self.cmd_history) else "")
        return "break"

    def read_all(self):
        if self.send("STATUS"):
            self.after(300, lambda: self.apply_monitor(quiet=True))

    def apply_monitor(self, quiet=False):
        if not self.link.is_open:
            return
        if self.live_on.get():
            try:
                cmd = rp.cmd_mon(self.mon_var.get())
            except ValueError as e:
                if not quiet:
                    messagebox.showwarning(APP_NAME, str(e))
                return
            if self.st.mon_ms != int(cmd.split()[1]):       # avoid needless flash writes
                self.send(cmd, quiet=True)
        elif self.st.mon_ms != 0:
            self.send("MON OFF", quiet=True)

    def try_cmd(self, builder, *args, refresh=()):
        try:
            cmd = builder(*args)
        except ValueError as e:
            messagebox.showwarning(APP_NAME, str(e))
            return None
        self.send(cmd, refresh=refresh)
        return cmd

    # ---- specific writers
    def capture_cal(self, cmd, desc):
        if not self.link.is_open:
            self.send(cmd)
            return
        if messagebox.askyesno(APP_NAME, f"Record {cmd} now?\n\nCheck: {desc}.\n\n"
                                         "The current sensor position will be stored in the device."):
            self.cal_done[cmd] = time.strftime("%H:%M:%S")
            self.send(cmd)

    def write_angle(self, key):
        if self.try_cmd(rp.cmd_angle, key, self.cal_new[key].get()):
            self.cal_new[key].set("")

    def write_level(self, n):
        if self.try_cmd(rp.cmd_level, n, self.lv_new[n - 1].get(), refresh=("LEVELS",)):
            self.lv_new[n - 1].set("")

    def write_all_levels(self):
        cmds = []
        for i, var in enumerate(self.lv_new):
            if var.get().strip():
                try:
                    cmds.append(rp.cmd_level(i + 1, var.get()))
                except ValueError as e:
                    messagebox.showwarning(APP_NAME, str(e))
                    return
        if not cmds:
            messagebox.showinfo(APP_NAME, "Type voltages in the 'New value' column first.")
            return
        if messagebox.askyesno(APP_NAME, f"Write {len(cmds)} level voltage(s) to the device?"):
            self.run_sequence(cmds + ["LEVELS"], on_done=lambda: [v.set("") for v in self.lv_new])

    def write_float_thresh(self, which):
        self.try_cmd(rp.cmd_float_thresh, which, self.short_var.get() if which == "SHORTV" else self.open_var.get())

    def write_meter(self, which, var):
        self.try_cmd(rp.cmd_meter, which, var.get())

    def write_buzzer(self):
        self.try_cmd(rp.cmd_buzzer, self.buz_on.get(), self.buz_off.get())

    def apply_preset(self, _e=None):
        on, off = BUZZER_PRESETS[self.buz_preset.get()]
        self.buz_on.set(str(on))
        self.buz_off.set(str(off))

    def write_rudder_alarm(self):
        self.try_cmd(rp.cmd_rudder_alarm, self.al_rudder.get())

    def write_low_level(self):
        v = self.al_low.get()
        if not v:
            messagebox.showwarning(APP_NAME, "Select a level (Off = no low-level alarm).")
            return
        self.send(rp.cmd_low_level(0 if v == "Off" else int(v)))

    def write_ratio(self):
        if self.ratio_var.get() == "OFF" and not messagebox.askyesno(
                APP_NAME, "Switch the supply (ratiometric) correction OFF?\n\nCheck the calibration afterwards."):
            return
        self.send(f"RATIO {self.ratio_var.get()}")

    def fill_live(self, var, which):
        v = self.st.sensor_v if which == "sensor" else self.st.float_v
        if v is None:
            messagebox.showinfo(APP_NAME, "No live sensor reading yet. Enable live updates (bottom right).")
            return
        var.set(f"{v:.4f}")

    def wizard_record(self):
        n = int(self.wiz_var.get())
        if self.send(f"LEVEL {n}", refresh=("LEVELS",)):
            self.wiz_msg.configure(text=f"Level {n} recorded."
                                        + (f"  Now move the float to level {n + 1}." if n < NUM_LEVELS else
                                           "  All 13 levels done."))
            if n < NUM_LEVELS:
                self.wiz_var.set(n + 1)

    def test_move(self, deg):
        lim = self.st.meter_limit or 45.0
        deg = max(-lim, min(lim, float(deg)))
        self.test_var.set(deg)
        self.test_lbl.configure(text=f"{deg:+.1f}\u00b0")
        self.send(rp.cmd_test(deg, lim))

    def slider_released(self):
        if self.test_live.get():
            self.test_move(round(self.test_var.get()))

    # ---- command sequences (restore, write all) --------------------------------
    def run_sequence(self, cmds, on_done=None, progress=None, gap_ms=220):
        if not self.link.is_open:
            self.send(cmds[0])
            return

        def step(i):
            if i >= len(cmds) or not self.link.is_open:
                self.restore_job = None
                if on_done:
                    on_done()
                return
            self.send(cmds[i], quiet=True)
            if progress:
                progress(i + 1, len(cmds))
            self.restore_job = self.after(gap_ms, lambda: step(i + 1))

        step(0)

    # ---- backup / restore / report ----------------------------------------------
    def backup(self):
        try:
            data = rp.backup_dict(self.st)
        except ValueError as e:
            messagebox.showwarning(APP_NAME, str(e))
            return
        path = filedialog.asksaveasfilename(
            title="Save settings backup", defaultextension=".json", filetypes=[("RAI settings", "*.json")],
            initialfile=f"rai_settings_{datetime.now():%Y%m%d_%H%M}.json")
        if not path:
            return
        with open(path, "w", encoding="utf-8") as f:
            json.dump(data, f, indent=2)
        self.set_status(f"Settings saved to {path}", C_OK)

    def restore(self):
        if not self.link.is_open:
            messagebox.showwarning(APP_NAME, "Connect to the device first.")
            return
        path = filedialog.askopenfilename(title="Restore settings", filetypes=[("RAI settings", "*.json"),
                                                                                 ("All files", "*.*")])
        if not path:
            return
        try:
            d = rp.load_backup(path)
        except (ValueError, OSError) as e:
            messagebox.showerror(APP_NAME, f"Cannot use this file:\n\n{e}")
            return
        oil = self.st.oil_enabled
        cmds = rp.restore_commands(d["settings"], oil)
        note = "" if oil or d.get("option") != 2 else "\n\nThis device is OPTION 1: the oil level part is skipped."
        if not messagebox.askyesno(APP_NAME, f"Write the settings from\n{os.path.basename(path)}\n"
                                             f"(saved {d.get('saved', '?')}, firmware {d.get('firmware', '?')})\n"
                                             f"to the connected device?\n\n{len(cmds)} commands will be sent and "
                                             f"the current calibration will be replaced.{note}", icon="warning"):
            return
        self.restore_pb.pack(fill=tk.X, pady=(4, 0))
        self.restore_lbl.configure(text="Writing settings...", foreground=C_TEXT)

        def prog(i, n):
            self.restore_pb.configure(maximum=n, value=i)

        def verify():
            diffs = rp.compare_with_backup(d["settings"], self.st, oil)
            self.restore_pb.pack_forget()
            if diffs:
                self.restore_lbl.configure(foreground=C_ERR,
                                           text="Restore finished with differences:\n" + "\n".join(diffs[:8]))
                messagebox.showwarning(APP_NAME, "Some settings differ from the file:\n\n" + "\n".join(diffs[:15]))
            else:
                self.restore_lbl.configure(foreground=C_OK, text="\u2714 Restore complete and verified.")
                self.set_status("Settings restored and verified.", C_OK)

        self.run_sequence(cmds + ["STATUS"], progress=prog, on_done=lambda: self.after(1500, verify))

    def save_report(self):
        path = filedialog.asksaveasfilename(
            title="Save calibration report", defaultextension=".txt", filetypes=[("Text", "*.txt")],
            initialfile=f"rai_calibration_{datetime.now():%Y%m%d_%H%M}.txt")
        if path:
            with open(path, "w", encoding="utf-8") as f:
                f.write(rp.report_text(self.st, self.link.port if self.link.is_open else ""))
            self.set_status(f"Report saved to {path}", C_OK)

    def save_log(self):
        path = filedialog.asksaveasfilename(title="Save console log", defaultextension=".txt",
                                            filetypes=[("Text", "*.txt")],
                                            initialfile=f"rai_log_{datetime.now():%Y%m%d_%H%M}.txt")
        if path:
            with open(path, "w", encoding="utf-8") as f:
                f.write(self.console.get("1.0", tk.END))
            self.set_status(f"Log saved to {path}", C_OK)

    # ================================================================== receiving
    def _poll_rx(self):
        try:
            for _ in range(300):
                kind, data = self.rxq.get_nowait()
                if kind == "line":
                    self.handle_line(data)
                elif kind == "error" and self.link.is_open:
                    self.disconnect(f"Connection lost: {data}", lost=True)
                    if self.autorc_var.get():
                        self.reconnect_at = time.time() + 1.5
        except queue.Empty:
            pass
        self.after(50, self._poll_rx)

    def _watchdog(self):
        now = time.time()
        if not self.link.is_open and self.reconnect_at and now >= self.reconnect_at and not self.user_disconnected:
            port = self.port_var.get().split("  -  ")[0].strip()
            if self.connect(quiet=True):
                self.log("--- reconnected automatically ---", "ok")
            else:
                self.reconnect_at = now + 1.5
                self.set_status(f"Connection lost - waiting for {port} to come back...", C_WARN)
        if self.link.is_open and self.live_on.get():
            try:
                ms = int(self.mon_var.get())
            except ValueError:
                ms = 500
            if self.last_monitor and now - self.last_monitor > max(3.0, 4 * ms / 1000):
                self.live["mode"].configure(text="no live data", foreground=C_WARN)
                self.gauge.set_angle(self.st.rudder, stale=True, sub="no live data")
        self.counter_lbl.configure(text=f"TX {self.tx_count}   RX {self.rx_count}")
        self.after(1000, self._watchdog)

    def handle_line(self, line):
        self.rx_count += 1
        ev = rp.parse_line(line, self.st)
        cls = rp.classify(line)
        if cls == "live":
            self.last_monitor = time.time()
            if self.show_mon.get():
                self.log(line, "live")
        else:
            self.log(line, cls or None)
        s = line.strip()
        if cls == "err":
            self.set_status(s, C_ERR)
        elif s.startswith("Saved to flash"):
            self.set_status("Saved to the device.", C_OK)
        elif cls == "alarm":
            self.set_status(s, C_ERR)
        if "reboot" in ev:
            self.log("--- device restarted: reading settings again ---", "warn")
            self.after(1500, self.read_all)
        if "alarms" in ev:
            self.track_alarm_history(s, ev)
        if ev:
            self.refresh_views(ev)

    def track_alarm_history(self, line, ev):
        now = time.strftime("%H:%M:%S")
        m = rp.RE["alarm_raised"].match(line)
        if m:
            self.hist_tree.insert("", 0, values=(now, "RAISED", m.group(1)), tags=("raised",))
        m = rp.RE["alarm_cleared"].match(line)
        if m:
            self.hist_tree.insert("", 0, values=(now, "CLEARED", m.group(1)), tags=("cleared",))
            self.alarm_first_seen.pop(m.group(1), None)
        for a in self.st.alarms:
            self.alarm_first_seen.setdefault(a, now)

    # ================================================================== views
    def refresh_all_views(self):
        self.refresh_views({"live", "settings", "levels", "alarms", "raw", "identity", "mode"})

    def refresh_views(self, ev):
        st = self.st
        if ev & {"live", "mode", "alarms"}:
            self.view_live()
        if ev & {"settings", "identity"}:
            self.view_settings()
        if ev & {"levels", "live", "identity", "settings"}:
            self.view_levels()
        if "alarms" in ev:
            self.view_alarms()
        if ev & {"raw", "identity", "live"}:
            self.view_device()
        if "mode" in ev:
            colour = C_WARN if st.mode and st.mode != "AUTO" else C_OK
            self.mode_lbl.configure(text=f"Mode: {st.mode}" if st.mode else "", foreground=colour)

    @staticmethod
    def _v(x, f="{:.4f}", unit=" V"):
        return "--" if x is None else f.format(x) + unit

    def view_live(self):
        st, L = self.st, self.live
        con = self.link.is_open
        self.gauge.set_zones(st.meter_limit, st.rudder_alarm)
        if con and st.rudder is not None:
            sub = f"sensor {st.sensor_v:.4f} V" if st.sensor_v is not None else ""
            self.gauge.set_angle(st.rudder, sub=sub)
            alarm = st.rudder_alarm is not None and abs(st.rudder) > st.rudder_alarm
            L["rudder"].configure(text=f"{st.rudder:+.1f}\u00b0", foreground=C_ERR if alarm else C_TEXT)
        else:
            L["rudder"].configure(text="--", foreground=C_MUTED)
        L["sensv"].configure(text=(f"{st.sensor_v:.4f} V" + (f"   (\u2248{st.sensor_v / 3.3 * 360:.1f}\u00b0 sensor)")
                                   if con and st.sensor_v is not None else "--"), foreground=C_TEXT)
        L["pointer"].configure(text=f"{st.z0} / {st.n0:+d}" if con and st.z0 is not None and st.n0 is not None
                               else "--", foreground=C_TEXT)
        if not con:
            self.levelbar.set_level(None)
            for k in ("oil", "oilv"):
                L[k].configure(text="--", foreground=C_MUTED)
        elif not st.oil_enabled:
            self.levelbar.set_level(None, disabled=True)
            L["oil"].configure(text="n/a  (Option 1 firmware)", foreground=C_MUTED)
            L["oilv"].configure(text="--", foreground=C_MUTED)
        else:
            self.levelbar.set_level(st.level, st.percent, fault=st.oil_fault, low=st.low_level)
            if st.oil_fault:
                L["oil"].configure(text="WIRE FAULT (open / short)", foreground=C_ERR)
            elif st.level:
                low = st.low_level and st.level <= st.low_level
                L["oil"].configure(text=f"Level {st.level} / {NUM_LEVELS}   ({st.percent}%)   "
                                        + ("LOW" if low else "NORMAL"), foreground=C_WARN if low else C_OK)
            else:
                L["oil"].configure(text="--", foreground=C_MUTED)
            if st.float_v is not None:
                ohm = "open" if st.float_ohm in (None, float("inf")) else f"{st.float_ohm:.1f} \u03a9"
                L["oilv"].configure(text=f"{st.float_v:.4f} V   ({ohm})", foreground=C_TEXT)
            self.highlight_level(st.level if not st.oil_fault else None)
        if con and st.vdd is not None:
            ok = 3.10 <= st.vdd <= 3.50
            L["vdd"].configure(text=f"{st.vdd:.3f} V   {'OK' if ok else 'OUT OF RANGE'}",
                               foreground=C_OK if ok else C_ERR)
        else:
            L["vdd"].configure(text="--", foreground=C_MUTED)
        L["hmi"].configure(text=(st.hmi if con and st.hmi else "--"),
                           foreground=C_OK if st.hmi == "LIVE" else C_WARN)
        L["mode"].configure(text=(st.mode if con and st.mode else "--"),
                            foreground=C_WARN if st.mode and st.mode != "AUTO" else C_TEXT)
        n = st.alarm_count if st.alarm_count is not None else len(st.alarms)
        if not con:
            L["alarms"].configure(text="--", foreground=C_MUTED)
        elif st.alarms:
            L["alarms"].configure(text="\n".join(f"\u26a0 {a}" for a in st.alarms), foreground=C_ERR)
        else:
            L["alarms"].configure(text="none" if not n else f"{n} active", foreground=C_ERR if n else C_OK)
        if con and (st.alarms or n):
            self.ack_btn.grid()
        else:
            self.ack_btn.grid_remove()
        # rudder calibration tab live readout
        if con and st.sensor_v is not None:
            self.cal_now_lbl.configure(text=f"Sensor now: {st.sensor_v:.4f} V   (\u2248{st.sensor_v / 3.3 * 360:.1f}\u00b0"
                                            f" sensor)   \u2192   rudder {st.rudder:+.1f}\u00b0")
        else:
            self.cal_now_lbl.configure(text="Sensor now: --  (connect and enable live updates)")
        if con and st.oil_enabled and st.float_v is not None:
            self.float_now_lbl.configure(text=f"{st.float_v:.4f} V")
            ohm = "open circuit" if st.float_ohm in (None, float("inf")) else f"\u2248 {st.float_ohm:.1f} \u03a9"
            lvl = "WIRE FAULT" if st.oil_fault else (f"level {st.level} ({st.percent}%)" if st.level else "")
            self.float_now_sub.configure(text=f"{ohm}    {lvl}")
        else:
            self.float_now_lbl.configure(text="--")
            self.float_now_sub.configure(text="")

    def view_settings(self):
        st = self.st
        for key, val in (("CENTRE", st.cal_centre), ("MAX", st.cal_max), ("MIN", st.cal_min),
                         ("SHORTV", st.ang_short), ("OPENV", st.ang_open)):
            self.cal_lbl[key].configure(text=self._v(val, "{:.4f}" if key in ("CENTRE", "MAX", "MIN") else "{:.3f}"))
        for key in ("CENTRE", "MAX", "MIN"):
            if key in self.cal_done:
                self.cal_step_lbl[key].configure(text=f"\u2714 recorded at {self.cal_done[key]}")
        if None not in (st.cal_centre, st.cal_max, st.cal_min):
            dp, dm = st.cal_max - st.cal_centre, st.cal_centre - st.cal_min
            if st.cal_warning or dp * dm <= 0:
                self.cal_health.configure(foreground=C_ERR, text="\u26a0 MAX and MIN are on the same side of CENTRE "
                                                                 "- record the calibration again.")
            else:
                sym = 100 * abs(abs(dp) - abs(dm)) / max(abs(dp), abs(dm))
                col = C_OK if sym < 10 else C_WARN
                self.cal_health.configure(
                    foreground=col,
                    text=f"Calibration check:  + side {45 / dp:.1f} \u00b0/V,  \u2212 side {45 / dm:.1f} \u00b0/V,  "
                         f"asymmetry {sym:.1f}%  " + ("\u2714 looks good" if sym < 10 else
                                                     "\u26a0 sides differ a lot - check the sensor mounting"))
        else:
            self.cal_health.configure(text="")
        if self.st.meter_centre is not None:
            self.m_centre.set(f"{st.meter_centre:g}")
            self.m_scale.set(f"{st.meter_scale:g}")
            self.m_limit.set(f"{st.meter_limit:g}")
            self.m_dir.set(str(st.meter_dir))
            lim = st.meter_limit
            self.test_scale.configure(from_=-lim, to=lim)
        if st.p2_left is not None:
            self.m2["LEFT"].set(f"{st.p2_left:g}")
            self.m2["ZERO"].set(f"{st.p2_zero:g}")
            self.m2["RIGHT"].set(f"{st.p2_right:g}")
        self.update_preview()
        if st.buz_on is not None:
            self.buz_on.set(str(st.buz_on))
            self.buz_off.set(str(st.buz_off))
            self.buz_en.set("ENABLE" if st.buz_enabled else "DISABLE")
            self.buz_state_lbl.configure(
                text=f"On the device: {'enabled' if st.buz_enabled else 'DISABLED'}, ON {st.buz_on} ms / "
                     f"OFF {st.buz_off} ms", foreground=C_OK if st.buz_enabled else C_WARN)
            match = next((k for k, v in BUZZER_PRESETS.items() if v == (st.buz_on, st.buz_off)), "")
            self.buz_preset.set(match)
        if st.rudder_alarm is not None:
            self.al_rudder.set(f"{st.rudder_alarm:g}")
        if st.low_level is not None:
            self.al_low.set("Off" if st.low_level == 0 else str(st.low_level))
        if st.ratio is not None:
            self.ratio_var.set("ON" if st.ratio else "OFF")
        if st.float_short is not None:
            self.short_var.set(f"{st.float_short:.3f}")
            self.open_var.set(f"{st.float_open:.3f}")

    def view_levels(self):
        st = self.st
        for i in range(NUM_LEVELS):
            v = st.levels[i]
            self.lv_lbl[i].configure(text=self._v(v, "{:.4f}", ""))
            self.lv_ohm[i].configure(text="--" if v is None else f"{rp.volts_to_ohms(v):.1f}")
        self.levels_warn_lbl.configure(text="\u26a0 The level voltages are not in order - check the calibration."
                                       if st.levels_warning else "")
        disabled = self.link.is_open and not st.oil_enabled
        for w in self.float_widgets + [self.al_low, self.al_low_btn]:
            try:
                w.state(["disabled"] if disabled else ["!disabled"])
            except tk.TclError:
                pass
        if disabled:
            if not self.oil_disabled_lbl.winfo_ismapped():
                self.oil_disabled_lbl.pack(anchor="w", before=self.float_tab.winfo_children()[1])
        else:
            self.oil_disabled_lbl.pack_forget()

    def highlight_level(self, level):
        for i, lbl in enumerate(self.lv_name):
            on = level is not None and i == level - 1
            lbl.configure(text=f"{i + 1:2d}  ({rp.level_percent(i + 1)}%)" + ("  \u25c0" if on else ""),
                          foreground=C_OK if on else C_TEXT, font=("Segoe UI", 9, "bold") if on else ("Segoe UI", 9))

    def view_alarms(self):
        self.alarm_tree.delete(*self.alarm_tree.get_children())
        for a, acked in self.st.alarms.items():
            self.alarm_tree.insert("", tk.END, values=(a, "acknowledged" if acked else "NEW (beeping)",
                                                       self.alarm_first_seen.get(a, "")),
                                   tags=("ack" if acked else "new",))
        if not self.st.alarms:
            self.alarm_tree.insert("", tk.END, values=("No active alarms", "", ""))

    def view_device(self):
        st, con = self.st, self.link.is_open
        self.info["fw"].configure(text=st.firmware or "--")
        opt = {1: "Option 1 - rudder angle only", 2: "Option 2 - rudder angle + oil level"}.get(st.option, "--")
        self.info["option"].configure(text=opt)
        self.fw_lbl.configure(text=f"Firmware {st.firmware}   {opt}" if con and st.firmware else "")
        if st.uptime_s is not None:
            h, r = divmod(st.uptime_s, 3600)
            self.info["uptime"].configure(text=f"{h} h {r // 60:02d} min {r % 60:02d} s")
        self.info["hmi"].configure(text=(f"{st.hmi}   ({st.hmi_event})" if st.hmi_event else st.hmi) if st.hmi
                                   else "--")
        if st.adc_ok is not None:
            self.info["adc"].configure(text=("OK" if st.adc_ok else "NOT RESPONDING")
                                       + (f", {st.adc_errors} errors" if st.adc_errors is not None else ""),
                                       foreground=C_OK if st.adc_ok else C_ERR)
        self.info["port"].configure(text=f"{self.link.port} @ {self.link.baud}" if con else "not connected")
        for ch in range(4):
            r = st.raw.get(ch, "x")
            use = ("Angle sensor", "Float sensor", "GND ref", "VDD ref")[ch]
            if r == "x":
                vals = (f"AIN{ch}", use, "--", "--", "--", "--")
            elif r is None:
                vals = (f"AIN{ch}", use, "not used", "", "", "")
            else:
                vals = (f"AIN{ch}", use, r["raw"], f"{r['v']:.4f}", f"{r['corr']:.4f}", f"{r['avg']:.4f}")
            self.raw_tree.item(f"ain{ch}", values=vals)

    def update_preview(self):
        try:
            c = float(self.m_centre.get().replace(",", "."))
            s = float(self.m_scale.get().replace(",", "."))
            lim = float(self.m_limit.get().replace(",", "."))
            d = int(self.m_dir.get())
        except ValueError:
            c, s, lim, d = 0.0, 2.0, 45.0, 1
        try:
            l2, z2, r2 = (float(self.m2[k].get().replace(",", ".")) for k in ("LEFT", "ZERO", "RIGHT"))
        except (ValueError, AttributeError):
            l2, z2, r2 = rp.P2_DEFAULTS["p2_left"], rp.P2_DEFAULTS["p2_zero"], rp.P2_DEFAULTS["p2_right"]
        self.preview.delete(*self.preview.get_children())
        for r in (-lim, -lim * 2 / 3, -lim / 3, 0, lim / 3, lim * 2 / 3, lim):
            self.preview.insert("", tk.END, values=(f"{r:+.0f}\u00b0" if r else "0\u00b0",
                                                    rp.pointer_value(r, c, s, d, lim),
                                                    rp.pointer2_value(r, l2, z2, r2, lim)))

    # ================================================================== helpers
    def log(self, text, tag=None):
        self.console.configure(state=tk.NORMAL)
        if self.show_ts.get():
            self.console.insert(tk.END, time.strftime("%H:%M:%S "), ("ts",))
        self.console.insert(tk.END, text + "\n", (tag,) if tag else ())
        lines = int(self.console.index("end-1c").split(".")[0])
        if lines > MAX_CONSOLE_LINES:
            self.console.delete("1.0", f"{lines - MAX_CONSOLE_LINES}.0")
        self.console.see(tk.END)
        self.console.configure(state=tk.DISABLED)

    def clear_console(self):
        self.console.configure(state=tk.NORMAL)
        self.console.delete("1.0", tk.END)
        self.console.configure(state=tk.DISABLED)

    def set_status(self, text, colour=None):
        self.status.configure(text=text, foreground=colour or C_TEXT)

    def _on_error(self, exc, val, tb):
        """Unexpected error in a callback: log it to a file instead of losing it (no console in the .exe)."""
        import traceback
        self.errors += 1
        text = "".join(traceback.format_exception(exc, val, tb))
        try:
            path = os.path.join(os.path.dirname(prefs_path()), "error.log")
            os.makedirs(os.path.dirname(path), exist_ok=True)
            with open(path, "a", encoding="utf-8") as f:
                f.write(f"--- {datetime.now():%Y-%m-%d %H:%M:%S}  v{APP_VERSION}\n{text}\n")
        except OSError:
            path = "(could not write log)"
        self.log(f"!! internal error: {val}  (details in {path})", "err")
        if self.errors == 1 and not self.args.selftest:
            messagebox.showerror(APP_NAME, f"An unexpected error occurred:\n\n{val}\n\nDetails were saved to:\n{path}")


# =============================================================================
#  Entry point
# =============================================================================
# Real device output (firmware 1.0.0) used by --selftest to exercise every view
SELFTEST_LINES = [
    " Digital Rudder Angle Indicator  fw 1.0.0",
    "------------------------------ STATUS ------------------------------",
    "Firmware 1.0.0   OPTION 2 - RUDDER ANGLE + HYDRAULIC OIL LEVEL",
    "Uptime 42 s   HMI LIVE (34000 ms)   last HMI event: live: boot timer",
    "Supply AIN3 3.3012 V   GND AIN2 0.0004 V   ratio ON   ADC OK",
    "RUDDER",
    "  Sensor 1.7200 V (~187.6 deg sensor)   rudder +7.63 deg   shown +7.6 deg   mode AUTO",
    "  HMI  z0=15  z1=15  n0=8",
    "  Rudder cal: CENTRE 1.6512 V | MAX(+45) 2.0633 V | MIN(-45) 1.2371 V",
    "  Rudder wire fault: SHORT < 0.100 V, OPEN > 3.200 V   over-limit alarm > 48.0 deg",
    "  Meter: centre 0.0  scale 2.00  dir +1  limit 45.0 deg",
    "HYDRAULIC OIL",
    "  Float 0.5180 V (~95.0 ohm)   level 7/13   50 %",
    "  Level  Volts    ~Ohms   Percent",
] + [f"  {n:3d}   {rp.default_level_volts(n):.4f}  {rp.volts_to_ohms(rp.default_level_volts(n)):7.1f}   "
     f"{rp.level_percent(n):3d} %" + ("   <== now" if n == 7 else "") for n in range(1, NUM_LEVELS + 1)] + [
    "  Wire fault: SHORT < 0.010 V, OPEN > 1.500 V   low-level alarm at level <= 2",
    "BUZZER  enabled   ON 1000 ms / OFF 2000 ms",
    "  No active alarms.",
    "--------------------------------------------------------------------",
    "ALARM  : LOW HYDRAULIC OIL LEVEL",
    "ADS1115 OK, 0 errors, ratio ON",
    "  AIN0 angle : raw  13762 cnt  1.7203 V   corrected 1.7203 V   filtered 1.7201 V   avg 1.7200 V",
    "[MON] V0=1.7200 rud= +8.73 z0= 17 n0= +9 | V1=0.5180 R=95.0 L=7 50% | VDD=3.301 | HMI live | alarms 1",
]
def parse_args(argv):
    import argparse
    p = argparse.ArgumentParser(description=APP_TITLE)
    p.add_argument("--port", help="serial port to connect to at start-up, e.g. COM5")
    p.add_argument("--baud", default=None, help="baud rate (default 115200)")
    p.add_argument("--selftest", action="store_true", help="build the window, exercise every tab, then exit")
    p.add_argument("--selftest-out", default="selftest_ok.txt", help=argparse.SUPPRESS)
    p.add_argument("--selftest-hold", type=float, default=0.0, help=argparse.SUPPRESS)
    p.add_argument("--tk-scaling", type=float, default=None, help=argparse.SUPPRESS)
    return p.parse_args(argv)


def main(argv=None):
    args = parse_args(sys.argv[1:] if argv is None else argv)
    if sys.platform.startswith("win"):
        try:
            import ctypes
            ctypes.windll.shcore.SetProcessDpiAwareness(1)
        except Exception:
            pass
    app = App(args)
    if args.baud:
        app.baud_var.set(args.baud)
    try:
        app.iconbitmap(resource_path("rai_icon.ico"))
    except Exception:
        pass
    if args.selftest:
        def done():
            type(app.link).is_open = property(lambda self: True)       # pretend connected (no hardware)
            app.link.send = lambda text: None
            for line in SELFTEST_LINES:
                app.handle_line(line)
            app.refresh_all_views()
            for i in range(len(app.nb.tabs())):
                app.nb.select(i)
                app.update()
            st = app.st
            ok = (app.errors == 0 and st.firmware == "1.0.0" and st.cal_max == 2.0633 and st.levels[12] == 0.8957
                  and st.meter_scale == 2.0 and st.buz_on == 1000 and "LOW HYDRAULIC OIL LEVEL" in st.alarms
                  and st.rudder == 8.73 and st.level == 7)
            with open(args.selftest_out, "w", encoding="utf-8") as f:
                f.write(f"{APP_TITLE} v{APP_VERSION}\n"
                        f"RESULT: {'PASS' if ok else 'FAIL'}  (callback errors: {app.errors})\n"
                        f"tabs: {[app.nb.tab(t, 'text') for t in app.nb.tabs()]}\n"
                        f"ports: {list(app.port_cb['values'])}\n"
                        f"parsed: fw={st.firmware} option={st.option} cal=({st.cal_centre}, {st.cal_max}, {st.cal_min}) "
                        f"levels[13]={st.levels[12]} meter=({st.meter_centre}, {st.meter_scale}, {st.meter_dir}, "
                        f"{st.meter_limit}) buzzer=({st.buz_on}, {st.buz_off}) rudder={st.rudder} level={st.level} "
                        f"alarms={list(st.alarms)}\n")
            app.after(int(args.selftest_hold * 1000), app.destroy)
        app.after(1500, done)
    app.mainloop()


if __name__ == "__main__":
    main()
