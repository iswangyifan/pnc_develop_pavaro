#!/usr/bin/env python3
"""
Safety log 交互式绘图工具

功能:
  - 左侧信号选择 (按组分类, 可合并多信号到同一plot)
  - 矩形框选放大 (左键拖拽)
  - 单独放大X轴 (中键拖拽, Y自动缩放)
  - 测量线 (右键点击, 显示X时间和各信号Y值)
  - Esc/Z 还原 | C 清除测量线
  - ebag/log 时间切换

用法:
    python3 plot_safety_log_new.py                # ebag 绝对时间
    python3 plot_safety_log_new.py --no-ebag      # 日志相对时间
    python3 plot_safety_log_new.py --no-sidebar   # 旧版无侧栏模式
"""

import re
import sys
import os
import argparse
import numpy as np
import matplotlib
matplotlib.use("TkAgg")
import matplotlib.pyplot as plt
import matplotlib.dates as mdates
from matplotlib.ticker import FuncFormatter
from matplotlib.backends.backend_tkagg import FigureCanvasTkAgg
from matplotlib.patches import Rectangle
from datetime import datetime, timezone, timedelta
import tkinter as tk
from tkinter import ttk

BASE_DIR = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))
LOG_FILE = os.path.join(BASE_DIR, "log", "pnc.safety.log")
PNC_LOG = os.path.join(BASE_DIR, "log", "pnc.log")
EBAG_START_STR = "20260710153606"
CST = timezone(timedelta(hours=8))

TS_RE = re.compile(r"^(\d{4}-\d{2}-\d{2} \d{2}:\d{2}:\d{2}\.\d+)")
ST_RE = re.compile(r"^(\d{4}-\d{2}-\d{2} \d{2}:\d{2}:\d{2}\.\d+).*SimTimeMessage\s*:\s*(\d+)")

SIG_RE = {
    "hnp_status":         re.compile(r"HNP_status:\s*(\d+)"),
    "ego_speed":          re.compile(r"in_ego_speed:\s*([\d.]+)"),
    "fcw_cip":            re.compile(r"fcw_cip:\s*(\d+)"),
    "fcw_rel_x":          re.compile(r"fcw_obstacle_rel_x:\s*([\d.]+)"),
    "fcw_rel_y":          re.compile(r"fcw_obstacle_rel_y:\s*([\d.-]+)"),
    "fcw_min_ttc":        re.compile(r"fcw_min_ttc:\s*([\d.]+)"),
    "fcw_min_dist":       re.compile(r"fcw_min_distance:\s*([\d.]+)"),
    "aeb_cip":            re.compile(r"aeb_cip:\s*(\d+)"),
    "aeb_rel_x":          re.compile(r"aeb_obstacle_rel_x:\s*([\d.]+)"),
    "safe_distance":      re.compile(r"safe_distance:\s*([\d.]+)"),
    "aeb_rel_y":          re.compile(r"aeb_obstacle_rel_y:\s*([\d.-]+)"),
    "d_soft_min":         re.compile(r"d_soft_min:\s*([\d.]+)"),
    "d_min":              re.compile(r"d_min:\s*([\d.]+)"),
    "warning_distance":   re.compile(r"warning_distance:\s*([\d.]+)"),
    "occ_distance":       re.compile(r"occ_current_distance:\s*([\d.]+)"),
    "occ_ttc":            re.compile(r"occ_ttc:\s*([\d.]+)"),
    "occ_warning_dist":   re.compile(r"occ_warning_distance:\s*([\d.]+)"),
    "risk_level":         re.compile(r"risk_level:\s*(\d+)"),
    "locp_level":         re.compile(r"locp_and_aeb_level,locp_level:(\d+)"),
    "locp_type":          re.compile(r"locp_and_aeb_type,locp_type:(\d+)"),
    "aeb_level":          re.compile(r"locp_and_aeb_level,aebl_evel:(\d+)"),
    "aeb_type":           re.compile(r"locp_and_aeb_type,aeb_type:(\d+)"),
    "arb_level":          re.compile(r"locp_aeb_arbitrator_level:(\d+)"),
    "arb_type":           re.compile(r"locp_aeb_arbitrator_type:(\d+)"),
}

SIG_CFG = [
    ("hnp_status",       int,   "HNP Status",         "#2196F3", False),
    ("ego_speed",        float, "Ego Speed (m/s)",    "#FF9800", False),
    ("fcw_cip",          int,   "FCW CIP",            "#9C27B0", True),
    ("fcw_rel_x",        float, "FCW Rel X (m)",      "#00BCD4", False),
    ("fcw_rel_y",        float, "FCW Rel Y (m)",      "#009688", False),
    ("fcw_min_ttc",      float, "FCW Min TTC",        "#E91E63", False),
    ("fcw_min_dist",     float, "FCW Min Dist (m)",   "#795548", False),
    ("aeb_cip",          int,   "AEB CIP",            "#607D8B", True),
    ("aeb_rel_x",        float, "AEB Rel X (m)",      "#3F51B5", False),
    ("safe_distance",    float, "Safe Dist (m)",      "#4CAF50", False),
    ("aeb_rel_y",        float, "AEB Rel Y (m)",      "#009688", False),
    ("d_soft_min",       float, "D Soft Min (m)",     "#FF5722", False),
    ("d_min",            float, "D Min (m)",          "#FFC107", False),
    ("warning_distance", float, "Warn Dist (m)",      "#F44336", False),
    ("occ_distance",     float, "OCC Dist (m)",       "#8BC34A", False),
    ("occ_ttc",          float, "OCC TTC",            "#03A9F4", False),
    ("occ_warning_dist", float, "OCC Warn Dist (m)",  "#FFEB3B", False),
    ("risk_level",       int,   "Risk Level",         "#9E9E9E", True),
    ("locp_level",       int,   "LOCP Level",         "#2196F3", True),
    ("locp_type",        int,   "LOCP Type",          "#1976D2", True),
    ("aeb_level",        int,   "AEB Level",          "#F44336", True),
    ("aeb_type",         int,   "AEB Type",           "#D32F2F", True),
    ("arb_level",        int,   "Arbitrator Level",   "#4CAF50", True),
    ("arb_type",         int,   "Arbitrator Type",    "#388E3C", True),
]

SIG_GROUPS_DEF = [
    ("Ego",  ["hnp_status", "ego_speed"]),
    ("FCW",  ["fcw_cip", "fcw_rel_x", "fcw_rel_y", "fcw_min_ttc", "fcw_min_dist"]),
    ("AEB",  ["aeb_cip", "aeb_rel_x", "aeb_rel_y", "safe_distance",
              "d_soft_min", "d_min", "warning_distance"]),
    ("OCC",  ["occ_distance", "occ_ttc", "occ_warning_dist"]),
    ("Risk", ["risk_level"]),
    ("LOCP/AEB Arb", ["locp_level", "locp_type", "aeb_level", "aeb_type",
                       "arb_level", "arb_type"]),
]

GROUP_OPTIONS = ["Sep", "1", "2", "3", "4", "5"]


def parse_ts(s):
    return datetime.strptime(s, "%Y-%m-%d %H:%M:%S.%f")


def parse_ebag(s):
    return datetime.strptime(s, "%Y%m%d%H%M%S").replace(tzinfo=CST).timestamp()


def parse_log(fn):
    d = {k: ([], []) for k in SIG_RE}
    raw_log_times = []  # store all raw log absolute timestamps
    with open(fn) as f:
        for line in f:
            m = TS_RE.match(line)
            if not m:
                continue
            ts = parse_ts(m.group(1))
            sec = ts.hour * 3600 + ts.minute * 60 + ts.second + ts.microsecond / 1e6
            raw_log_times.append(ts)
            for k, rx in SIG_RE.items():
                mm = rx.search(line)
                if mm:
                    d[k][0].append(sec)
                    d[k][1].append(float(mm.group(1)))
    d['_raw_log_times'] = raw_log_times
    return d


def build_map(pnc_fn, ebag_unix):
    anc = []
    with open(pnc_fn) as f:
        for line in f:
            m = ST_RE.match(line)
            if m:
                ts = parse_ts(m.group(1))
                sec = ts.hour * 3600 + ts.minute * 60 + ts.second + ts.microsecond / 1e6
                anc.append((sec, int(m.group(2))))
    if not anc:
        return None, None, None
    from collections import OrderedDict
    dd = OrderedDict()
    for ls, su in anc:
        dd[round(ls, 1)] = (ls, su)
    anc = list(dd.values())
    ls = np.array([a[0] for a in anc])
    er = np.array([(a[1] - ebag_unix * 1e6) / 1e6 for a in anc])
    mn, mx = float(ls[0]), float(ls[-1])
    print(f"  SimTime: {len(anc)} pts, ebag-rel [{er[0]:.1f}s ~ {er[-1]:.1f}s], log [{mn:.2f} ~ {mx:.2f}]")
    if len(anc) >= 2:
        c = np.polyfit(ls, er, 1)
        sl, ic = c[0], c[1]
        print(f"  map: ebag_rel = {sl:.6f}*sec + {ic:.3f}")
        return (lambda s: sl * s + ic), mn, mx
    return (lambda s: s + (er[0] - ls[0])), mn, mx


def convert(data, mf, ebgs, lmn, lmx, use_eb):
    res, drp = {}, {}
    if use_eb and mf:
        edt = datetime.strptime(ebgs, "%Y%m%d%H%M%S").replace(tzinfo=CST)
        eus = edt.timestamp() * 1e6
        for k, v in data.items():
            if k == '_raw_log_times':
                res[k] = v
                continue
            ls, vs = v
            x, v_list, dp = [], [], 0
            for s, val in zip(ls, vs):
                # 保留全量数据，不做时间范围过滤
                r = mf(s)
                x.append(datetime.fromtimestamp((eus + r * 1e6) / 1e6, tz=CST))
                v_list.append(val)
            res[k] = (x, v_list)
            drp[k] = dp
    else:
        alls = []
        for k, v in data.items():
            if k == '_raw_log_times':
                res[k] = v
                continue
            ls, _ = v
            alls.extend(ls)
        b = min(alls) if alls else 0
        for k, v in data.items():
            if k == '_raw_log_times':
                continue
            ls, vs = v
            res[k] = ([s - b for s in ls], vs)
            drp[k] = 0
    return res, drp


def fmt_time(v, use_eb):
    """Format x value to time string."""
    if use_eb:
        if hasattr(v, 'strftime'):
            return v.strftime("%H:%M:%S.") + f"{v.microsecond // 1000:03d}"
        d = mdates.num2date(v)
        if d.tzinfo:
            d = d.astimezone(CST)
        return d.strftime("%H:%M:%S.") + f"{d.microsecond // 1000:03d}"
    else:
        m2, s2 = divmod(v, 60)
        return f"{int(m2):02d}:{s2:05.2f}"


def find_y_at_x(x_arr, y_arr, x_target):
    """Find the Y value nearest to x_target. Works for both numeric and datetime x."""
    if not x_arr:
        return None
    if hasattr(x_arr[0], 'timestamp'):
        # datetime
        xt = mdates.date2num(x_target) if hasattr(x_target, 'timestamp') else x_target
        xa = np.array([mdates.date2num(x) for x in x_arr])
    else:
        xt = x_target
        xa = np.array(x_arr)
    idx = np.argmin(np.abs(xa - xt))
    return y_arr[idx]


class MeasureLineInfo:
    """A draggable measurement line with X/Y annotations on all axes."""
    def __init__(self, zoom, x_val):
        self.zoom = zoom
        self.x_val = x_val
        self.artists = []  # all matplotlib artists

    def draw(self):
        """Draw vertical line + X label + Y values on all axes."""
        fig = self.zoom.fig
        axes = self.zoom.axes
        x_val = self.x_val

        # Vertical line on all axes
        for a in axes:
            vl = a.axvline(x=x_val, color='red', linestyle='--',
                           linewidth=1.2, alpha=0.6, zorder=999)
            self.artists.append(vl)

        # X time label on top axis
        time_str = fmt_time(x_val, self.zoom.use_eb)
        lbl = axes[0].annotate(
            f"X: {time_str}  (drag to move)",
            xy=(x_val, 1.0), xycoords=('data', 'axes fraction'),
            xytext=(5, 10), textcoords='offset points',
            fontsize=8, fontweight='bold', color='red',
            bbox=dict(boxstyle='round,pad=0.2', facecolor='#FFF3E0',
                      edgecolor='red', alpha=0.9),
            zorder=1000)
        self.artists.append(lbl)

        # Y values on each axis
        for a in axes:
            sigs = self.zoom.signal_map.get(a, [])
            y_offset = 5
            for sig_key, sig_ylabel, sig_color in sigs:
                x_arr, y_arr = self.zoom._get_sig_data(sig_key)
                yv = find_y_at_x(x_arr, y_arr, x_val)
                if yv is not None:
                    yv_str = f"{yv:.4g}" if isinstance(yv, float) else str(int(yv))
                    ann = a.annotate(
                        f"{sig_ylabel}={yv_str}",
                        xy=(x_val, yv),
                        xytext=(5, y_offset), textcoords='offset points',
                        fontsize=7, color=sig_color, fontweight='bold',
                        bbox=dict(boxstyle='round,pad=0.15', facecolor='white',
                                  edgecolor=sig_color, alpha=0.85),
                        zorder=1000)
                    self.artists.append(ann)
                    y_offset += 14

    def remove(self):
        """Remove all artists from the figure."""
        for art in self.artists:
            try:
                art.remove()
            except Exception:
                pass
        self.artists = []


class Zoom:
    """Left-drag: 2D zoom | Middle-drag: X-only zoom | Right-click: measure line with X+Y values."""
    def __init__(self, fig, axes, use_eb, signal_map):
        self.fig, self.axes = fig, axes
        self.use_eb = use_eb
        self.signal_map = signal_map  # {ax: [(key, ylabel, color), ...]}
        self.stack = []
        self.rect = None
        self.x0 = self.y0 = None
        self.active_ax = None
        self.press = False
        self.x_only = False  # True for middle-click X-only zoom
        self.measure_lines = []  # [MeasureLineInfo, ...]
        self.dragging_measure = None  # MeasureLineInfo being dragged
        fig.canvas.mpl_connect("button_press_event", self.on_p)
        fig.canvas.mpl_connect("motion_notify_event", self.on_m)
        fig.canvas.mpl_connect("button_release_event", self.on_r)
        fig.canvas.mpl_connect("key_press_event", self.on_k)

    def _save(self):
        self.stack.append([(a.get_xlim(), a.get_ylim()) for a in self.axes])

    def on_p(self, e):
        if e.button == 1 and e.inaxes in self.axes:
            # Left click: 2D zoom
            self.active_ax, self.x0, self.y0 = e.inaxes, e.xdata, e.ydata
            self.press = True
            self.x_only = False
            if self.rect:
                self.rect.remove()
            self.rect = Rectangle((self.x0, self.y0), 0, 0,
                                  lw=1.5, ec="red", fc="red", alpha=0.15, zorder=999)
            self.active_ax.add_patch(self.rect)
            self.fig.canvas.draw_idle()

        elif e.button == 2 and e.inaxes in self.axes:
            # Middle click: X-only zoom
            self.active_ax, self.x0 = e.inaxes, e.xdata
            self.press = True
            self.x_only = True
            if self.rect:
                self.rect.remove()
            ylim = self.active_ax.get_ylim()
            self.rect = Rectangle((self.x0, ylim[0]), 0, ylim[1] - ylim[0],
                                  lw=1.5, ec="blue", fc="blue", alpha=0.12, zorder=999)
            self.active_ax.add_patch(self.rect)
            self.fig.canvas.draw_idle()

        elif e.button == 3 and e.inaxes in self.axes:
            # Right click: check if near existing measure line -> start drag, else add new
            hit = self._hit_measure_line(e.xdata)
            if hit is not None:
                self.dragging_measure = hit
            else:
                self._add_measure_line(e.inaxes, e.xdata)

    def _add_measure_line(self, ax, x_val):
        """Add vertical measurement line with X time label and Y values for all signals.
        Lines are draggable with left-button on the line."""
        ml = MeasureLineInfo(self, x_val)
        self.measure_lines.append(ml)
        ml.draw()
        self.fig.canvas.draw_idle()

    def _hit_measure_line(self, x_val):
        """Check if x_val is near any measure line. Returns the MeasureLineInfo or None."""
        if not self.measure_lines or not self.axes:
            return None
        xl = self.axes[0].get_xlim()
        threshold = (xl[1] - xl[0]) * 0.015  # 1.5% of visible range
        best, best_d = None, threshold
        for ml in self.measure_lines:
            d = abs(ml.x_val - x_val)
            if d < best_d:
                best, best_d = ml, d
        return best

    def _update_measure_line(self, ml, new_x):
        """Move a measure line to new_x."""
        ml.remove()
        ml.x_val = new_x
        ml.draw()
        self.fig.canvas.draw_idle()

    def _get_sig_data(self, key):
        """Get x, y data for a signal key from the app (set externally)."""
        if hasattr(self, '_data_dict') and key in self._data_dict:
            return self._data_dict[key]
        return [], []

    def on_m(self, e):
        # Dragging a measure line
        if self.dragging_measure is not None and e.xdata is not None:
            self._update_measure_line(self.dragging_measure, e.xdata)
            # Update cursor status if app reference exists
            if hasattr(self, '_app') and hasattr(self._app, 'cursor_var'):
                ts = fmt_time(e.xdata, self.use_eb)
                self._app.cursor_var.set(f"Dragging measure → {ts}")
            return
        if not (self.press and self.rect and e.inaxes == self.active_ax):
            return
        if self.x_only:
            # X-only: only change width
            self.rect.set_width(e.xdata - self.x0)
        else:
            self.rect.set_width(e.xdata - self.x0)
            self.rect.set_height(e.ydata - self.y0)
        self.fig.canvas.draw_idle()

    def on_r(self, e):
        # Finish dragging measure line
        if self.dragging_measure is not None:
            self.dragging_measure = None
            return
        if not self.press:
            return
        self.press = False
        if self.rect:
            self.rect.remove()
            self.rect = None
        if e.inaxes != self.active_ax or self.x0 is None:
            return
        dx = abs(e.xdata - self.x0)
        xl = self.active_ax.get_xlim()
        if dx < (xl[1] - xl[0]) * 0.01:
            return
        self._save()
        mn, mx = min(self.x0, e.xdata), max(self.x0, e.xdata)
        if self.x_only:
            # X-only zoom: only change xlim, let Y auto-scale
            for a in self.axes:
                a.set_xlim(mn, mx)
                a.relim()
                a.autoscale_view(scalex=False, scaley=True)
        else:
            # Full 2D zoom on active axis, sync X across all axes
            dy = abs(e.ydata - self.y0) if not self.x_only else 0
            for a in self.axes:
                a.set_xlim(mn, mx)
                if a == self.active_ax and dy > (a.get_ylim()[1] - a.get_ylim()[0]) * 0.01:
                    my, My = min(self.y0, e.ydata), max(self.y0, e.ydata)
                    a.set_ylim(my, My)
                else:
                    a.relim()
                    a.autoscale_view(scalex=False, scaley=True)
        self.fig.canvas.draw_idle()
        self.x0 = None

    def on_k(self, e):
        if e.key in ("escape", "z"):
            if self.stack:
                views = self.stack.pop()
                for a, (xl, yl) in zip(self.axes, views):
                    a.set_xlim(xl)
                    a.set_ylim(yl)
            else:
                for a in self.axes:
                    a.autoscale()
            self.fig.canvas.draw_idle()
        elif e.key == "c":
            self._clear_measures()
            self.fig.canvas.draw_idle()
        elif e.key == "s":
            # Trigger statistics from app
            if hasattr(self, '_app') and hasattr(self._app, '_show_statistics'):
                self._app._show_statistics()
        elif e.key == "e":
            # Trigger export from app
            if hasattr(self, '_app') and hasattr(self._app, '_export_csv'):
                self._app._export_csv()
        elif e.key == "b":
            # Trigger bookmark save from app
            if hasattr(self, '_app') and hasattr(self._app, '_save_bookmark'):
                self._app._save_bookmark()
        elif e.key == "r":
            # Trigger bookmark restore from app
            if hasattr(self, '_app') and hasattr(self._app, '_restore_bookmark'):
                self._app._restore_bookmark()

    def _clear_measures(self):
        for ml in self.measure_lines:
            ml.remove()
        self.measure_lines = []

    def clear_all(self):
        self._clear_measures()
        self.stack = []


class SafetyPlotApp:
    """Main application with left sidebar signal selector (with group merge) and right plot area."""

    def __init__(self, md, use_eb, ebgs):
        self.md = md
        self.use_eb = use_eb
        self.ebgs = ebgs
        self.zoom = None
        self.canvas = None
        self.fig = None
        self.axes = []

        self.selected_keys = {k for k, _, _, _, _ in SIG_CFG}
        self.group_assign = {k: "Sep" for k, _, _, _, _ in SIG_CFG}

        # ── Root window ──
        self.root = tk.Tk()
        self.root.title("Safety Log Viewer")
        self.root.geometry("1700x950")
        self.root.minsize(1100, 650)
        
        # Register window close handler
        self.root.protocol("WM_DELETE_WINDOW", self._on_close)

        # ── Main paned window ──
        paned = ttk.PanedWindow(self.root, orient=tk.HORIZONTAL)
        paned.pack(fill=tk.BOTH, expand=True)

        # ── Left sidebar ──
        sidebar_frame = tk.Frame(paned, bg="#F5F5F5", width=260)
        paned.add(sidebar_frame, weight=0)

        tk.Label(sidebar_frame, text="Signal Selector", font=("Arial", 12, "bold"),
                 bg="#F5F5F5", fg="#333").pack(pady=(6, 2))

        # Help text
        tk.Label(sidebar_frame,
                 text="Check to show | Group: merge signals into one plot",
                 font=("Arial", 7), bg="#F5F5F5", fg="#888").pack(pady=(0, 2))

        canvas_wrap = tk.Canvas(sidebar_frame, bg="#F5F5F5", highlightthickness=0)
        scrollbar = ttk.Scrollbar(sidebar_frame, orient="vertical", command=canvas_wrap.yview)
        self.cb_frame = tk.Frame(canvas_wrap, bg="#F5F5F5")
        self.cb_frame.bind("<Configure>",
                           lambda e: canvas_wrap.configure(scrollregion=canvas_wrap.bbox("all")))
        canvas_wrap.create_window((0, 0), window=self.cb_frame, anchor="nw")
        canvas_wrap.configure(yscrollcommand=scrollbar.set)

        # Buttons
        btn_frame = tk.Frame(sidebar_frame, bg="#F5F5F5")
        btn_frame.pack(fill=tk.X, padx=6, pady=(2, 2))
        tk.Button(btn_frame, text="Select All", command=self._select_all,
                  bg="#E3F2FD", relief="flat", padx=4, font=("Arial", 8)).pack(
                  side=tk.LEFT, expand=True, fill=tk.X, padx=2)
        tk.Button(btn_frame, text="Clear All", command=self._clear_all,
                  bg="#FFEBEE", relief="flat", padx=4, font=("Arial", 8)).pack(
                  side=tk.LEFT, expand=True, fill=tk.X, padx=2)
        tk.Button(btn_frame, text="All Sep", command=self._all_separate,
                  bg="#FFF9C4", relief="flat", padx=4, font=("Arial", 8)).pack(
                  side=tk.LEFT, expand=True, fill=tk.X, padx=2)

        self.cb_vars = {}
        self.grp_vars = {}
        for group_name, group_keys in SIG_GROUPS_DEF:
            gf = tk.LabelFrame(self.cb_frame, text=group_name, bg="#F5F5F5",
                               font=("Arial", 10, "bold"), fg="#555", padx=4, pady=2)
            gf.pack(fill=tk.X, padx=6, pady=3)
            for key in group_keys:
                cfg = next((c for c in SIG_CFG if c[0] == key), None)
                if cfg is None:
                    continue
                _, _, ylabel, color, _ = cfg
                has_data = bool(self.md[key][0])
                n_pts = len(self.md[key][0])

                row = tk.Frame(gf, bg="#F5F5F5")
                row.pack(fill=tk.X, pady=1)

                var = tk.BooleanVar(value=has_data)
                self.cb_vars[key] = var
                cb = tk.Checkbutton(row, text=ylabel, variable=var,
                                    command=self._on_checkbox_change,
                                    bg="#F5F5F5", anchor="w", font=("Arial", 8),
                                    activebackground="#F5F5F5",
                                    fg=color if has_data else "#AAA",
                                    selectcolor="#FFFFFF")
                cb.pack(side=tk.LEFT, fill=tk.X, expand=True)

                # Group dropdown
                gv = tk.StringVar(value="Sep")
                self.grp_vars[key] = gv
                grp_cb = ttk.Combobox(row, textvariable=gv, values=GROUP_OPTIONS,
                                       width=4, font=("Arial", 8), state="readonly")
                grp_cb.pack(side=tk.RIGHT, padx=(2, 0))

                if has_data:
                    cnt_lbl = tk.Label(gf, text=f"    {n_pts} pts", font=("Arial", 7),
                                       bg="#F5F5F5", fg="#999", anchor="w")
                    cnt_lbl.pack(fill=tk.X)

        canvas_wrap.pack(side=tk.LEFT, fill=tk.BOTH, expand=True, padx=(6, 0), pady=4)
        scrollbar.pack(side=tk.RIGHT, fill=tk.Y)

        tk.Button(sidebar_frame, text="▶  Apply", command=self._apply_selection,
                  bg="#4CAF50", fg="white", font=("Arial", 11, "bold"),
                  relief="flat", pady=6).pack(fill=tk.X, padx=6, pady=(4, 6))

        # ── Right plot area ──
        self.plot_frame = tk.Frame(paned)
        paned.add(self.plot_frame, weight=1)

        # PlotJuggler-style features
        features_frame = tk.LabelFrame(sidebar_frame, text="PlotJuggler Features",
                                       bg="#F5F5F5", font=("Arial", 9, "bold"),
                                       fg="#555", padx=4, pady=4)
        features_frame.pack(fill=tk.X, padx=6, pady=4)

        # Signal search
        search_frame = tk.Frame(features_frame, bg="#F5F5F5")
        search_frame.pack(fill=tk.X, pady=2)
        tk.Label(search_frame, text="Search:", bg="#F5F5F5",
                 font=("Arial", 8)).pack(side=tk.LEFT)
        self.search_var = tk.StringVar()
        self.search_var.trace("w", self._on_search_change)
        search_entry = tk.Entry(search_frame, textvariable=self.search_var,
                               font=("Arial", 8), width=15)
        search_entry.pack(side=tk.LEFT, fill=tk.X, expand=True, padx=(4, 0))

        # Feature buttons
        btn_row1 = tk.Frame(features_frame, bg="#F5F5F5")
        btn_row1.pack(fill=tk.X, pady=2)
        tk.Button(btn_row1, text="📊 Stats", command=self._show_statistics,
                  bg="#E8F5E9", relief="flat", font=("Arial", 8)).pack(
                  side=tk.LEFT, expand=True, fill=tk.X, padx=1)
        tk.Button(btn_row1, text="💾 Export CSV", command=self._export_csv,
                  bg="#E3F2FD", relief="flat", font=("Arial", 8)).pack(
                  side=tk.LEFT, expand=True, fill=tk.X, padx=1)

        btn_row2 = tk.Frame(features_frame, bg="#F5F5F5")
        btn_row2.pack(fill=tk.X, pady=2)
        tk.Button(btn_row2, text="📌 Bookmark", command=self._save_bookmark,
                  bg="#FFF9C4", relief="flat", font=("Arial", 8)).pack(
                  side=tk.LEFT, expand=True, fill=tk.X, padx=1)
        tk.Button(btn_row2, text="🔄 Restore", command=self._restore_bookmark,
                  bg="#FFECB3", relief="flat", font=("Arial", 8)).pack(
                  side=tk.LEFT, expand=True, fill=tk.X, padx=1)

        # Keyboard hint
        tk.Label(sidebar_frame,
                 text="Left-drag: zoom | Mid-drag: X-zoom\nRight-click: measure | Esc/Z: undo | C: clear\n"
                      "S: stats | E: export | B: bookmark | R: restore",
                 font=("Arial", 7), bg="#F5F5F5", fg="#777", justify="left").pack(
                 fill=tk.X, padx=6, pady=(0, 2))

        # Status bar with live cursor tracking
        self.status_var = tk.StringVar(value="Ready")
        self.cursor_var = tk.StringVar(value="")
        status_frame = tk.Frame(sidebar_frame, bg="#F5F5F5")
        status_frame.pack(fill=tk.X, padx=6, side=tk.BOTTOM)
        tk.Label(status_frame, textvariable=self.status_var,
                 bg="#F5F5F5", fg="#777", font=("Arial", 8), anchor="w").pack(
                 fill=tk.X, side=tk.TOP)
        tk.Label(status_frame, textvariable=self.cursor_var,
                 bg="#F5F5F5", fg="#1976D2", font=("Arial", 7), anchor="w").pack(
                 fill=tk.X, side=tk.TOP)
        
        self.bookmarks = []

        # ── Time info panel in sidebar ──
        time_frame = tk.LabelFrame(sidebar_frame, text="Time Info",
                                    bg="#F5F5F5", font=("Arial", 9, "bold"),
                                    fg="#555", padx=4, pady=4)
        time_frame.pack(fill=tk.X, padx=6, pady=(2, 4), side=tk.BOTTOM)

        self.time_info_var = tk.StringVar(value="")
        self._update_time_info()
        tk.Label(time_frame, textvariable=self.time_info_var,
                 bg="#F5F5F5", fg="#333", font=("Courier", 8),
                 anchor="w", justify="left").pack(fill=tk.X)

        self._draw_plot()

        # ── Auto export CSV on startup ──
        self.root.after(500, self._auto_export_csv)

    def _on_close(self):
        """Handle window close event."""
        self.root.destroy()

    def _update_time_info(self):
        """Update sidebar time info panel with ebag/log/relative times."""
        info = []
        if self.use_eb:
            ed = datetime.strptime(self.ebgs, "%Y%m%d%H%M%S")
            info.append(f"ebag: {ed.strftime('%Y-%m-%d %H:%M:%S')} CST")
        # Get log absolute time range from raw data
        raw_times = self.md.get('_raw_log_times', [])
        if raw_times:
            info.append(f"log:  {raw_times[0].strftime('%Y-%m-%d %H:%M:%S.%f')[:-3]}")
            info.append(f"  ~   {raw_times[-1].strftime('%Y-%m-%d %H:%M:%S.%f')[:-3]}")
            dur = (raw_times[-1] - raw_times[0]).total_seconds()
            info.append(f"dur:  {dur:.1f}s")
        # Get plot relative time range
        all_x = []
        for k, _, _, _, _ in SIG_CFG:
            x, _ = self.md.get(k, ([], []))
            if x:
                all_x.extend(x)
        if all_x:
            if hasattr(all_x[0], 'timestamp'):
                info.append(f"plot: {all_x[0].strftime('%H:%M:%S.%f')[:-3]}")
                info.append(f"  ~   {all_x[-1].strftime('%H:%M:%S.%f')[:-3]}")
            else:
                info.append(f"plot: {min(all_x):.2f}s ~ {max(all_x):.2f}s")
        self.time_info_var.set("\n".join(info))

    def _auto_export_csv(self):
        """Auto export CSV on startup."""
        try:
            filename = self._export_csv()
            if filename:
                n_rows = sum(1 for _ in open(filename)) - 1
                print(f"\n✅ Auto CSV exported: {filename} ({n_rows} rows)")
                self.status_var.set(f"CSV: {os.path.basename(filename)} ({n_rows} rows)")
        except Exception as e:
            print(f"\n⚠️  Auto CSV export failed: {e}")

    def _select_all(self):
        for var in self.cb_vars.values():
            var.set(True)

    def _clear_all(self):
        for var in self.cb_vars.values():
            var.set(False)

    def _all_separate(self):
        for var in self.grp_vars.values():
            var.set("Sep")
        self._apply_selection()

    def _on_checkbox_change(self, *args):
        """Called when any checkbox or group combobox is toggled."""
        self._apply_selection()

    def _apply_selection(self):
        new_keys = {k for k, var in self.cb_vars.items() if var.get()}
        new_groups = {k: var.get() for k, var in self.grp_vars.items()}
        if not new_keys:
            self.status_var.set("Select at least one signal")
            return
        self.selected_keys = new_keys
        self.group_assign = new_groups
        self._draw_plot()
        n_shown = len(new_keys)
        n_merged = len(set(v for v in new_groups.values() if v != "Sep" and
                          any(k for k in new_keys if self.grp_vars[k].get() == v)))
        self.status_var.set(f"Showing {n_shown} signals, {n_merged} merged groups")

    def _build_subplot_layout(self):
        """Determine which signals go into which subplot.
        Returns list of subplot specs: [(group_id, [key, ...]), ...]
        Grouped signals share one subplot, "Sep" signals get their own.
        """
        active_keys = [k for k, _, _, _, _ in SIG_CFG if k in self.selected_keys]
        groups = {}  # group_id -> [keys]
        separates = []

        for key in active_keys:
            grp = self.group_assign.get(key, "Sep")
            if grp == "Sep":
                separates.append(key)
            else:
                groups.setdefault(grp, []).append(key)

        # Build ordered layout: numbered groups first, then separates
        layout = []
        for gid in sorted(groups.keys()):
            layout.append((gid, groups[gid]))
        for key in separates:
            layout.append(("Sep", [key]))
        return layout

    def _draw_plot(self):
        if self.canvas is not None:
            self.canvas.get_tk_widget().destroy()
        if self.fig is not None:
            plt.close(self.fig)

        layout = self._build_subplot_layout()
        n = len(layout)
        if n == 0:
            return

        plot_h = self.plot_frame.winfo_height()
        if plot_h < 100:
            plot_h = 800
        fig_h = max(3 * n + 2, plot_h / 100)

        self.fig, raw_axes = plt.subplots(n, 1, figsize=(16, fig_h), sharex=True)
        if n == 1:
            raw_axes = [raw_axes]
        self.axes = list(raw_axes)

        # Connect mouse motion for live cursor tracking
        self.fig.canvas.mpl_connect("motion_notify_event", self._on_mouse_move)

        # Title
        if self.use_eb:
            ed = datetime.strptime(self.ebgs, "%Y%m%d%H%M%S")
            self.fig.suptitle(
                f"Safety Log - ebag time ({ed.strftime('%Y-%m-%d %H:%M:%S')} CST)   |   "
                f"Left-drag: zoom   Mid-drag: X-zoom   Right-click: measure   Esc/Z: undo   C: clear",
                fontsize=10, fontweight="bold", y=0.995)
        else:
            self.fig.suptitle(
                "Safety Log - log time   |   "
                "Left-drag: zoom   Mid-drag: X-zoom   Right-click: measure   Esc/Z: undo   C: clear",
                fontsize=10, fontweight="bold", y=0.995)

        # signal_map: {ax: [(key, ylabel, color), ...]} for measure line Y-value lookup
        signal_map = {}

        for idx, (gid, keys) in enumerate(layout):
            ax = raw_axes[idx]
            ax_signals = []

            for key in keys:
                cfg = next(c for c in SIG_CFG if c[0] == key)
                _, tp, ylabel, color, step = cfg
                x, vals = self.md[key]
                if not x:
                    continue

                if step:
                    ax.step(x, vals, color=color, where="post", lw=1.2, alpha=0.85, label=ylabel)
                    if len(keys) == 1:
                        ax.fill_between(x, vals, step="post", alpha=0.12, color=color)
                else:
                    ax.plot(x, vals, color=color, lw=1.0, alpha=0.85, label=ylabel)
                    if len(keys) == 1:
                        ax.fill_between(x, vals, alpha=0.08, color=color)

                if tp == int and len(keys) == 1:
                    uv = sorted(set(vals))
                    ax.set_yticks(uv)
                    ax.set_yticklabels([str(v) for v in uv])

                ax_signals.append((key, ylabel, color))

            # Title
            if gid != "Sep":
                title_parts = [next(c[2] for c in SIG_CFG if c[0] == k) for k in keys
                              if self.md[k][0]]
                ax.set_title(f"Group {gid}: {' / '.join(title_parts)}", fontsize=9, fontweight='bold')
            else:
                key = keys[0]
                cfg = next(c for c in SIG_CFG if c[0] == key)
                x_data = self.md[key][0]
                ax.set_title(f"{cfg[2]}  ({len(x_data)} pts)", fontsize=9)

            # Legend for grouped plots
            if len(keys) > 1:
                ax.legend(loc='upper right', fontsize=7, ncol=min(len(keys), 4),
                          framealpha=0.8, edgecolor='#CCC')
                # For integer types in grouped plots, don't force ticks
                pass

            ax.grid(True, alpha=0.3)
            signal_map[ax] = ax_signals

        # X-axis formatting
        ax_last = raw_axes[-1]
        if self.use_eb:
            def fm(v, _):
                d = mdates.num2date(v)
                if d.tzinfo:
                    d = d.astimezone(CST)
                return d.strftime("%H:%M:%S.") + f"{d.microsecond // 1000:03d}"
            ax_last.xaxis.set_major_formatter(FuncFormatter(fm))
            ax_last.set_xlabel("ebag absolute time (CST)")
        else:
            def fr(v, _):
                m2, s2 = divmod(v, 60)
                return f"{int(m2):02d}:{s2:05.2f}"
            ax_last.xaxis.set_major_formatter(FuncFormatter(fr))
            ax_last.set_xlabel("log relative time (s)")

        self.fig.autofmt_xdate(rotation=30)
        self.fig.tight_layout(rect=[0, 0, 1, 0.96])

        # Embed
        self.canvas = FigureCanvasTkAgg(self.fig, master=self.plot_frame)
        self.canvas.get_tk_widget().pack(fill=tk.BOTH, expand=True)
        self.canvas.draw()

        # Zoom handler with signal map for Y-value lookup
        self.zoom = Zoom(self.fig, self.axes, self.use_eb, signal_map)
        self.zoom._data_dict = self.md

        # Print summary
        print(f"\n=== {n} subplots, {sum(len(v) for v in signal_map.values())} signals ===")
        for gid, keys in layout:
            names = [next(c[2] for c in SIG_CFG if c[0] == k) for k in keys]
            prefix = f"Group {gid}" if gid != "Sep" else "Separate"
            print(f"  [{prefix}] {', '.join(names)}")

    def _on_search_change(self, *args):
        """Filter signals based on search text."""
        search_text = self.search_var.get().lower()
        for key, var in self.cb_vars.items():
            cfg = next((c for c in SIG_CFG if c[0] == key), None)
            if cfg is None:
                continue
            _, _, ylabel, _, _ = cfg
            if search_text == "":
                var.set(bool(self.md[key][0]))
            else:
                var.set(search_text in key.lower() or search_text in ylabel.lower())
        self._apply_selection()

    def _on_mouse_move(self, event):
        """Update cursor position display on mouse move."""
        if event.inaxes not in self.axes or event.xdata is None:
            self.cursor_var.set("")
            return
        
        time_str = fmt_time(event.xdata, self.use_eb)
        
        # Find Y values at this X position for visible signals
        signal_map = getattr(self.zoom, 'signal_map', {})
        ax_signals = signal_map.get(event.inaxes, [])
        
        y_values = []
        for sig_key, sig_ylabel, sig_color in ax_signals:
            x_arr, y_arr = self._get_sig_data(sig_key)
            yv = find_y_at_x(x_arr, y_arr, event.xdata)
            if yv is not None:
                if isinstance(yv, float):
                    y_values.append(f"{sig_ylabel}={yv:.3g}")
                else:
                    y_values.append(f"{sig_ylabel}={int(yv)}")
        
        if y_values:
            self.cursor_var.set(f"X: {time_str} | {' | '.join(y_values[:3])}")
        else:
            self.cursor_var.set(f"X: {time_str}")

    def _get_sig_data(self, key):
        """Get x, y data for a signal key."""
        if key in self.md:
            return self.md[key]
        return [], []

    def _show_statistics(self):
        """Show statistics dialog for all visible signals."""
        stats_text = "Signal Statistics\n" + "="*60 + "\n\n"
        
        active_keys = [k for k, var in self.cb_vars.items() if var.get()]
        
        for key in active_keys:
            x, vals = self.md.get(key, ([], []))
            if not vals:
                continue
            
            cfg = next((c for c in SIG_CFG if c[0] == key), None)
            if cfg is None:
                continue
            _, _, ylabel, _, _ = cfg
            
            arr = np.array(vals)
            stats_text += f"{ylabel}:\n"
            stats_text += f"  Count: {len(vals)}\n"
            stats_text += f"  Min:   {np.min(arr):.4g}\n"
            stats_text += f"  Max:   {np.max(arr):.4g}\n"
            stats_text += f"  Mean:  {np.mean(arr):.4g}\n"
            stats_text += f"  Std:   {np.std(arr):.4g}\n"
            if len(x) >= 2:
                duration = (x[-1] - x[0]).total_seconds() if hasattr(x[0], 'timestamp') else (x[-1] - x[0])
                stats_text += f"  Duration: {duration:.2f}s\n"
            stats_text += "\n"
        
        # Show in messagebox
        from tkinter import messagebox
        messagebox.showinfo("Statistics", stats_text)

    def _export_csv(self):
        """Export visible signals to CSV file with simulation date/time naming."""
        import csv
        from tkinter import messagebox
        
        # 确定保存目录
        csv_dir = "/home/deepway/L4version/Pavaro/pnc/bag/csv"
        os.makedirs(csv_dir, exist_ok=True)
        
        # 生成文件名：按仿真日期和时间命名
        if self.use_eb:
            # 使用ebag时间
            sim_time = datetime.strptime(self.ebgs, "%Y%m%d%H%M%S")
            filename = os.path.join(csv_dir, f"safety_{sim_time.strftime('%Y%m%d_%H%M%S')}.csv")
        else:
            # 使用当前时间
            filename = os.path.join(csv_dir, f"safety_{datetime.now().strftime('%Y%m%d_%H%M%S')}.csv")
        
        active_keys = [k for k, var in self.cb_vars.items() if var.get()]
        
        # Collect all timestamps
        all_times = set()
        for key in active_keys:
            x, _ = self.md.get(key, ([], []))
            all_times.update(x)
        all_times = sorted(list(all_times))
        
        if not all_times:
            messagebox.showwarning("Export Failed", "No data to export")
            return
        
        # Build CSV with multiple time columns
        with open(filename, 'w', newline='') as f:
            writer = csv.writer(f)
            
            # Header: 多种时间格式 + 信号
            headers = ["ebag_absolute_time", "log_absolute_time", "relative_time_seconds"]
            for key in active_keys:
                cfg = next((c for c in SIG_CFG if c[0] == key), None)
                if cfg:
                    headers.append(cfg[2])
            writer.writerow(headers)
            
            # Data rows
            for t in all_times:
                # 生成多种时间格式
                if hasattr(t, 'strftime'):
                    ebag_abs = t.strftime("%Y-%m-%d %H:%M:%S.") + f"{t.microsecond // 1000:03d}"
                    log_abs = ebag_abs  # ebag模式下相同
                    rel_sec = (t.timestamp() - all_times[0].timestamp()) if all_times else 0
                else:
                    ebag_abs = ""
                    log_abs = ""
                    rel_sec = t
                
                row = [ebag_abs, log_abs, f"{rel_sec:.6f}"]
                for key in active_keys:
                    x, vals = self.md.get(key, ([], []))
                    yv = find_y_at_x(x, vals, t)
                    row.append(yv if yv is not None else "")
                writer.writerow(row)
        
        messagebox.showinfo("Export Complete", 
                          f"Data exported to:\n{filename}\n\nRows: {len(all_times)}")
        print(f"Exported {len(all_times)} rows to {filename}")
        self.status_var.set(f"CSV exported: {os.path.basename(filename)}")

    def _save_bookmark(self):
        """Save current view state as bookmark."""
        if not self.axes:
            return
        
        bookmark = {
            'xlim': [ax.get_xlim() for ax in self.axes],
            'ylim': [ax.get_ylim() for ax in self.axes],
            'timestamp': datetime.now().strftime("%H:%M:%S")
        }
        self.bookmarks.append(bookmark)
        self.status_var.set(f"Bookmark saved ({len(self.bookmarks)} total)")

    def _restore_bookmark(self):
        """Restore last saved bookmark."""
        if not self.bookmarks:
            self.status_var.set("No bookmarks saved")
            return
        
        bookmark = self.bookmarks[-1]
        for ax, (xlim, ylim) in zip(self.axes, zip(bookmark['xlim'], bookmark['ylim'])):
            ax.set_xlim(xlim)
            ax.set_ylim(ylim)
        
        self.fig.canvas.draw_idle()
        self.status_var.set(f"Restored bookmark from {bookmark['timestamp']}")


def plot_legacy(md, use_eb, ebgs):
    """Legacy single-window plot without sidebar."""
    n = len(SIG_CFG)
    fig, axes = plt.subplots(n, 1, figsize=(18, 3 * n + 2), sharex=True)
    if n == 1:
        axes = [axes]
    if use_eb:
        ed = datetime.strptime(ebgs, "%Y%m%d%H%M%S")
        fig.suptitle(f"Safety Log - ebag time ({ed.strftime('%Y-%m-%d %H:%M:%S')} CST)\n"
                     "Left-drag: zoom | Mid-drag: X-zoom | Right-click: measure | Esc/Z: undo | C: clear",
                     fontsize=12, fontweight="bold", y=0.98)
    else:
        fig.suptitle("Safety Log - log time\n"
                     "Left-drag: zoom | Mid-drag: X-zoom | Right-click: measure | Esc/Z: undo | C: clear",
                     fontsize=12, fontweight="bold", y=0.98)
    signal_map = {}
    for i, (k, tp, yl, cl, step) in enumerate(SIG_CFG):
        ax = axes[i]
        x, vals = md[k]
        if not x:
            ax.set_ylabel(yl)
            ax.set_title(f"{k} (no data)")
            ax.grid(True, alpha=0.3)
            continue
        if step:
            ax.step(x, vals, color=cl, where="post", lw=1.2, alpha=0.85)
            ax.fill_between(x, vals, step="post", alpha=0.12, color=cl)
        else:
            ax.plot(x, vals, color=cl, lw=1.0, alpha=0.85)
            ax.fill_between(x, vals, alpha=0.08, color=cl)
        if tp == int:
            uv = sorted(set(vals))
            ax.set_yticks(uv)
            ax.set_yticklabels([str(v) for v in uv])
        ax.set_ylabel(yl)
        ax.set_title(f"{k} ({len(x)} pts)")
        ax.grid(True, alpha=0.3)
        signal_map[ax] = [(k, yl, cl)]
    ax = axes[-1]
    if use_eb:
        def fm(v, _):
            d = mdates.num2date(v)
            if d.tzinfo:
                d = d.astimezone(CST)
            return d.strftime("%H:%M:%S.") + f"{d.microsecond // 1000:03d}"
        ax.xaxis.set_major_formatter(FuncFormatter(fm))
        ax.set_xlabel("ebag absolute time (CST)")
    else:
        def fr(v, _):
            m2, s2 = divmod(v, 60)
            return f"{int(m2):02d}:{s2:05.2f}"
        ax.xaxis.set_major_formatter(FuncFormatter(fr))
        ax.set_xlabel("log relative time (s)")
    fig.autofmt_xdate(rotation=30)
    plt.tight_layout(rect=[0, 0, 1, 0.96])
    zoom = Zoom(fig, list(axes), use_eb, signal_map)
    zoom._data_dict = md
    print("\n=== Data ===")
    for k, tp, yl, cl, step in SIG_CFG:
        x, vals = md[k]
        if vals:
            if use_eb:
                t0 = x[0].strftime("%H:%M:%S.") + f"{x[0].microsecond // 1000:03d}"
                t1 = x[-1].strftime("%H:%M:%S.") + f"{x[-1].microsecond // 1000:03d}"
            else:
                t0 = f"{x[0]:.2f}s"
                t1 = f"{x[-1]:.2f}s"
            print(f"  {k}: {len(vals)} pts [{min(vals):.2f}~{max(vals):.2f}] [{t0}~{t1}]")
    plt.show()


def main():
    p = argparse.ArgumentParser(description="Safety log interactive plotter with signal selector")
    p.add_argument("safety_log", nargs="?", default=LOG_FILE)
    p.add_argument("--pnc-log", default=PNC_LOG)
    p.add_argument("--ebag-start", default=EBAG_START_STR)
    p.add_argument("--no-sidebar", action="store_true",
                   help="Use legacy full-window mode without sidebar")
    g = p.add_mutually_exclusive_group()
    g.add_argument("--ebag", action="store_true", default=True)
    g.add_argument("--no-ebag", action="store_true")
    a = p.parse_args()
    ue = not a.no_ebag
    if not os.path.exists(a.safety_log):
        print(f"Err: {a.safety_log}")
        sys.exit(1)
    print(f"Parse: {a.safety_log}")
    data = parse_log(a.safety_log)
    tot = sum(len(v[1]) for k, v in data.items() if k != '_raw_log_times')
    if tot == 0:
        print("Err: no data")
        sys.exit(1)
    print(f"Total: {tot} pts")
    mf = lmn = lmx = None
    if ue:
        if os.path.exists(a.pnc_log):
            print(f"\nBuild ebag map ({a.pnc_log})")
            mf, lmn, lmx = build_map(a.pnc_log, parse_ebag(a.ebag_start))
            if mf is None:
                print("  No SimTime -> log time")
                ue = False
        else:
            print(f"\nNo {a.pnc_log} -> log time")
            ue = False
    md, drp = convert(data, mf, a.ebag_start, lmn, lmx, ue)
    if ue:
        for k, c in drp.items():
            if c > 0:
                print(f"  Drop {k}: {c} pts")
    print(f"\nMode: {'ebag' if ue else 'log'} time")
    if a.no_sidebar:
        plot_legacy(md, ue, a.ebag_start)
    else:
        app = SafetyPlotApp(md, ue, a.ebag_start)
        app.root.mainloop()


if __name__ == "__main__":
    main()
