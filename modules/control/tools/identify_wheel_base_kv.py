#!/usr/bin/env python3
"""Interactive tool to identify wheel base L and kv from lat_control_log.csv."""

from __future__ import annotations

import argparse
import csv
import math
from dataclasses import dataclass
from pathlib import Path
from statistics import median
from bisect import bisect_left
from typing import List

try:
    import matplotlib.pyplot as plt
    from matplotlib.widgets import Button, RectangleSelector, TextBox
except Exception as exc:  # pragma: no cover
    raise SystemExit(f"[ERROR] matplotlib import failed: {exc}")


@dataclass
class Record:
    frame_id: int
    speed_mps: float
    delta_rad: float
    yaw_rate_raw: float


@dataclass
class AlignedSeries:
    frame_id: List[int]
    speed_mps: List[float]
    delta_rad: List[float]
    yaw_rate_raw: List[float]


def _to_float(value: str, default: float = float("nan")) -> float:
    try:
        return float(value)
    except Exception:
        return default


def _to_int(value: str, default: int = 0) -> int:
    try:
        return int(float(value))
    except Exception:
        return default


def _load_records(csv_path: Path, steer_ratio: float) -> List[Record]:
    records: List[Record] = []
    with csv_path.open("r", newline="") as f:
        reader = csv.DictReader(f)
        for row_idx, row in enumerate(reader):
            speed_mps = _to_float(row.get("speed_mps", "nan"))
            yaw_rate_raw = _to_float(row.get("yaw_rate", "nan"))
            steer_wheel_deg = _to_float(row.get("delta_real(deg)", "nan"))
            if not (
                math.isfinite(speed_mps)
                and math.isfinite(yaw_rate_raw)
                and math.isfinite(steer_wheel_deg)
            ):
                continue
            records.append(
                Record(
                    frame_id=_to_int(row.get("frame_id", ""), row_idx),
                    speed_mps=speed_mps,
                    delta_rad=math.radians(steer_wheel_deg / steer_ratio),
                    yaw_rate_raw=yaw_rate_raw,
                )
            )
    return records


def _align_records(records: List[Record], offset_frames: int) -> AlignedSeries:
    if not records:
        return AlignedSeries([], [], [], [])

    frame_id: List[int] = []
    speed_mps: List[float] = []
    delta_rad: List[float] = []
    yaw_rate_raw: List[float] = []

    if offset_frames >= 0:
        base_start = 0
        yaw_start = offset_frames
        size = min(len(records) - base_start, len(records) - yaw_start)
    else:
        base_start = -offset_frames
        yaw_start = 0
        size = min(len(records) - base_start, len(records) - yaw_start)

    for i in range(max(0, size)):
        base = records[base_start + i]
        yaw = records[yaw_start + i]
        frame_id.append(base.frame_id)
        speed_mps.append(base.speed_mps)
        delta_rad.append(base.delta_rad)
        yaw_rate_raw.append(yaw.yaw_rate_raw)

    return AlignedSeries(frame_id, speed_mps, delta_rad, yaw_rate_raw)


def _predict_yaw_rate(speed_mps: float, delta_rad: float, wheel_base_m: float, kv: float) -> float:
    denom = wheel_base_m * (1.0 + kv * speed_mps * speed_mps)
    if abs(denom) < 1e-12:
        return float("nan")
    return speed_mps * math.tan(delta_rad) / denom


def _predict_series(series: AlignedSeries, wheel_base_m: float, kv: float) -> List[float]:
    return [
        _predict_yaw_rate(v, delta, wheel_base_m, kv)
        for v, delta in zip(series.speed_mps, series.delta_rad)
    ]


def _estimate_bias(raw: List[float], model: List[float]) -> float:
    residuals = [
        raw_i - model_i
        for raw_i, model_i in zip(raw, model)
        if math.isfinite(raw_i) and math.isfinite(model_i)
    ]
    if not residuals:
        return 0.0
    return median(residuals)


def _moving_average(values: List[float], window: int) -> List[float]:
    if window <= 1 or not values:
        return values[:]

    radius = window // 2
    out: List[float] = []
    for i in range(len(values)):
        left = max(0, i - radius)
        right = min(len(values), i + radius + 1)
        chunk = [v for v in values[left:right] if math.isfinite(v)]
        out.append(sum(chunk) / len(chunk) if chunk else float("nan"))
    return out


def _linear_fit(xs: List[float], ys: List[float]) -> tuple[float, float]:
    n = len(xs)
    if n < 2:
        raise ValueError("need at least 2 valid samples")

    sum_x = sum(xs)
    sum_y = sum(ys)
    sum_xx = sum(x * x for x in xs)
    sum_xy = sum(x * y for x, y in zip(xs, ys))
    denom = n * sum_xx - sum_x * sum_x
    if abs(denom) < 1e-12:
        raise ValueError("linear fit is ill-conditioned")

    slope = (n * sum_xy - sum_x * sum_y) / denom
    intercept = (sum_y * sum_xx - sum_x * sum_xy) / denom
    return intercept, slope


def _fit_parameters(
    series: AlignedSeries,
    init_wheel_base_m: float,
    init_kv: float,
) -> tuple[float, float, float, List[float], List[float], float, float, float]:
    wheel_base_m = init_wheel_base_m
    kv = init_kv
    bias = 0.0
    yaw_filtered: List[float] = []
    yaw_model: List[float] = []

    for _ in range(5):
        yaw_model = _predict_series(series, wheel_base_m, kv)
        bias = _estimate_bias(series.yaw_rate_raw, yaw_model)
        yaw_corrected = [y - bias for y in series.yaw_rate_raw]
        yaw_filtered = _moving_average(yaw_corrected, window=11)

        xs: List[float] = []
        ys: List[float] = []
        for speed_mps, delta_rad, yaw_rate in zip(
            series.speed_mps, series.delta_rad, yaw_filtered
        ):
            if not (
                math.isfinite(speed_mps)
                and math.isfinite(delta_rad)
                and math.isfinite(yaw_rate)
            ):
                continue
            if abs(speed_mps) <= 0.5 or abs(yaw_rate) <= 1e-4 or abs(delta_rad) <= math.radians(0.05):
                continue
            xs.append(speed_mps * speed_mps)
            ys.append(speed_mps * math.tan(delta_rad) / yaw_rate)

        wheel_base_m, slope = _linear_fit(xs, ys)
        if abs(wheel_base_m) < 1e-9:
            raise ValueError("identified wheel base is too close to zero")
        kv = slope / wheel_base_m

    yaw_model = _predict_series(series, wheel_base_m, kv)
    bias = _estimate_bias(series.yaw_rate_raw, yaw_model)
    yaw_corrected = [y - bias for y in series.yaw_rate_raw]
    yaw_filtered = _moving_average(yaw_corrected, window=11)
    mae, rmse, r2 = _compute_metrics(yaw_filtered, yaw_model)
    return wheel_base_m, kv, bias, series.yaw_rate_raw, yaw_filtered, mae, rmse, r2


def _compute_metrics(yaw_filtered: List[float], yaw_model: List[float]) -> tuple[float, float, float]:
    pairs = [
        (yf, ym)
        for yf, ym in zip(yaw_filtered, yaw_model)
        if math.isfinite(yf) and math.isfinite(ym)
    ]
    if not pairs:
        return float("nan"), float("nan"), float("nan")

    residuals = [ym - yf for yf, ym in pairs]
    mae = sum(abs(r) for r in residuals) / len(residuals)
    rmse = math.sqrt(sum(r * r for r in residuals) / len(residuals))
    y_vals = [yf for yf, _ in pairs]
    mean_y = sum(y_vals) / len(y_vals)
    ss_res = sum(r * r for r in residuals)
    ss_tot = sum((y - mean_y) * (y - mean_y) for y in y_vals)
    r2 = float("nan") if ss_tot < 1e-12 else 1.0 - ss_res / ss_tot
    return mae, rmse, r2


class IdentifyApp:
    def __init__(self, csv_path: Path, steer_ratio: float) -> None:
        self.csv_path = csv_path
        self.steer_ratio = steer_ratio
        self.records = _load_records(csv_path, steer_ratio)
        if not self.records:
            raise RuntimeError(f"No valid records in {csv_path}")

        self.fig = plt.figure(figsize=(16, 9))
        self.ax = self.fig.add_axes([0.07, 0.22, 0.90, 0.72])
        self.ax.grid(True)
        self.ax.set_title("Yaw Rate Identification")
        self.ax.set_xlabel("frame_id")
        self.ax.set_ylabel("yaw_rate [rad/s]")
        self.default_xlim = None
        self.default_ylim = None
        self.hover_vline = None
        self.hover_text = None
        self.latest_series: AlignedSeries | None = None
        self.latest_yaw_raw: List[float] = []
        self.latest_yaw_filtered: List[float] = []
        self.latest_yaw_model: List[float] = []

        self.info_text = self.fig.text(0.07, 0.965, "", ha="left", va="top", fontsize=10)

        self.offset_box = TextBox(plt.axes([0.08, 0.10, 0.10, 0.05]), "Offset", initial="0")
        self.l_box = TextBox(plt.axes([0.23, 0.10, 0.10, 0.05]), "L [m]", initial="5.0")
        self.kv_box = TextBox(plt.axes([0.38, 0.10, 0.12, 0.05]), "kv", initial="0.0000")
        self.plot_button = Button(plt.axes([0.56, 0.10, 0.10, 0.05]), "Plot")
        self.fit_button = Button(plt.axes([0.70, 0.10, 0.10, 0.05]), "Fit")

        self.plot_button.on_clicked(lambda _event: self.plot_current())
        self.fit_button.on_clicked(lambda _event: self.fit_current())
        self.rect_selector = RectangleSelector(
            self.ax,
            self._on_rect_zoom,
            useblit=True,
            button=[1],
            minspanx=1.0,
            minspany=1e-4,
            spancoords="data",
            interactive=False,
        )
        self.fig.canvas.mpl_connect("scroll_event", self._on_scroll_zoom)
        self.fig.canvas.mpl_connect("key_press_event", self._on_key)
        self.fig.canvas.mpl_connect("motion_notify_event", self._on_mouse_move)

        self.plot_current()

    def _parse_int_box(self, box: TextBox, default: int) -> int:
        try:
            return int(float(box.text.strip()))
        except Exception:
            return default

    def _parse_float_box(self, box: TextBox, default: float) -> float:
        try:
            return float(box.text.strip())
        except Exception:
            return default

    def _build_series(self) -> AlignedSeries:
        offset_frames = self._parse_int_box(self.offset_box, 0)
        series = _align_records(self.records, offset_frames)
        if len(series.frame_id) < 2:
            raise RuntimeError("not enough aligned data after applying frame offset")
        return series

    def _update_plot(
        self,
        series: AlignedSeries,
        yaw_raw: List[float],
        yaw_filtered: List[float],
        yaw_model: List[float],
        title_suffix: str,
    ) -> None:
        self.latest_series = series
        self.latest_yaw_raw = yaw_raw[:]
        self.latest_yaw_filtered = yaw_filtered[:]
        self.latest_yaw_model = yaw_model[:]
        self.ax.cla()
        self.ax.grid(True)
        self.ax.set_title(f"Yaw Rate Identification {title_suffix}".strip())
        self.ax.set_xlabel("frame_id")
        self.ax.set_ylabel("yaw_rate [rad/s]")
        self.ax.plot(series.frame_id, yaw_raw, label="yawrate_raw", color="#1f77b4", alpha=0.55)
        self.ax.plot(series.frame_id, yaw_filtered, label="yawrate_filtered_unbiased", color="#2ca02c", linewidth=1.6)
        self.ax.plot(series.frame_id, yaw_model, label="yawrate_model", color="#d62728", linewidth=1.4)
        self.ax.legend(loc="upper right")
        self.default_xlim = self.ax.get_xlim()
        self.default_ylim = self.ax.get_ylim()
        self.hover_vline = self.ax.axvline(series.frame_id[0], color="#666666", linestyle="--", linewidth=1.0, alpha=0.0)
        self.hover_text = self.ax.text(
            0.015,
            0.98,
            "",
            transform=self.ax.transAxes,
            va="top",
            ha="left",
            fontsize=9,
            bbox={"facecolor": "white", "alpha": 0.85, "edgecolor": "#cccccc"},
            visible=False,
        )
        self.fig.canvas.draw_idle()

    def _reset_view(self) -> None:
        if self.default_xlim is None or self.default_ylim is None:
            return
        self.ax.set_xlim(*self.default_xlim)
        self.ax.set_ylim(*self.default_ylim)
        self.fig.canvas.draw_idle()

    def _on_key(self, event) -> None:
        if event.key in ["r", "R"]:
            self._reset_view()

    def _on_scroll_zoom(self, event) -> None:
        if event.inaxes is not self.ax:
            return
        x0, x1 = self.ax.get_xlim()
        y0, y1 = self.ax.get_ylim()
        x_center = event.xdata if event.xdata is not None else 0.5 * (x0 + x1)
        y_center = event.ydata if event.ydata is not None else 0.5 * (y0 + y1)
        scale = 0.85 if event.button == "up" else 1.0 / 0.85
        new_x0 = x_center - (x_center - x0) * scale
        new_x1 = x_center + (x1 - x_center) * scale
        new_y0 = y_center - (y_center - y0) * scale
        new_y1 = y_center + (y1 - y_center) * scale
        self.ax.set_xlim(new_x0, new_x1)
        self.ax.set_ylim(new_y0, new_y1)
        self.fig.canvas.draw_idle()

    def _on_rect_zoom(self, eclick, erelease) -> None:
        if eclick.xdata is None or eclick.ydata is None:
            return
        if erelease.xdata is None or erelease.ydata is None:
            return
        x0, x1 = sorted([eclick.xdata, erelease.xdata])
        y0, y1 = sorted([eclick.ydata, erelease.ydata])
        if abs(x1 - x0) < 1e-9 or abs(y1 - y0) < 1e-12:
            return
        self.ax.set_xlim(x0, x1)
        self.ax.set_ylim(y0, y1)
        self.fig.canvas.draw_idle()

    @staticmethod
    def _sample_series_at_x(xs: List[int], ys: List[float], x_query: float) -> tuple[int, float]:
        if not xs or not ys:
            return 0, float("nan")
        if len(xs) != len(ys):
            n = min(len(xs), len(ys))
            xs = xs[:n]
            ys = ys[:n]
        idx = bisect_left(xs, x_query)
        if idx <= 0:
            return xs[0], ys[0]
        if idx >= len(xs):
            return xs[-1], ys[-1]
        if abs(xs[idx] - x_query) < abs(x_query - xs[idx - 1]):
            return xs[idx], ys[idx]
        return xs[idx - 1], ys[idx - 1]

    def _on_mouse_move(self, event) -> None:
        if event.inaxes is not self.ax:
            if self.hover_vline is not None:
                self.hover_vline.set_alpha(0.0)
            if self.hover_text is not None:
                self.hover_text.set_visible(False)
            self.fig.canvas.draw_idle()
            return
        if event.xdata is None or self.latest_series is None or self.hover_vline is None or self.hover_text is None:
            return

        frame_id, raw_val = self._sample_series_at_x(
            self.latest_series.frame_id, self.latest_yaw_raw, event.xdata
        )
        _, filt_val = self._sample_series_at_x(
            self.latest_series.frame_id, self.latest_yaw_filtered, event.xdata
        )
        _, model_val = self._sample_series_at_x(
            self.latest_series.frame_id, self.latest_yaw_model, event.xdata
        )
        self.hover_vline.set_xdata([frame_id, frame_id])
        self.hover_vline.set_alpha(0.9)
        self.hover_text.set_text(
            f"frame={frame_id}\n"
            f"raw={raw_val:.6f}\n"
            f"filtered={filt_val:.6f}\n"
            f"model={model_val:.6f}"
        )
        self.hover_text.set_visible(True)
        self.fig.canvas.draw_idle()

    def plot_current(self) -> None:
        try:
            series = self._build_series()
            wheel_base_m = self._parse_float_box(self.l_box, 5.0)
            kv = self._parse_float_box(self.kv_box, 0.0)
            yaw_model = _predict_series(series, wheel_base_m, kv)
            bias = _estimate_bias(series.yaw_rate_raw, yaw_model)
            yaw_filtered = _moving_average(
                [y - bias for y in series.yaw_rate_raw],
                window=11,
            )
            mae, rmse, r2 = _compute_metrics(yaw_filtered, yaw_model)
            self.info_text.set_text(
                f"offset={self._parse_int_box(self.offset_box, 0)}  "
                f"L={wheel_base_m:.6f}  kv={kv:.8f}  bias={bias:.6f}  "
                f"mae={mae:.6f}  rmse={rmse:.6f}  r2={r2:.6f}  "
                f"samples={len(series.frame_id)}"
            )
            self._update_plot(series, series.yaw_rate_raw, yaw_filtered, yaw_model, "(Plot)")
        except Exception as exc:
            self.info_text.set_text(f"[ERROR] {exc}")
            self.fig.canvas.draw_idle()

    def fit_current(self) -> None:
        try:
            series = self._build_series()
            init_wheel_base_m = self._parse_float_box(self.l_box, 5.0)
            init_kv = self._parse_float_box(self.kv_box, 0.0)
            wheel_base_m, kv, bias, yaw_raw, yaw_filtered, mae, rmse, r2 = _fit_parameters(
                series,
                init_wheel_base_m,
                init_kv,
            )
            yaw_model = _predict_series(series, wheel_base_m, kv)
            self.l_box.set_val(f"{wheel_base_m:.6f}")
            self.kv_box.set_val(f"{kv:.8f}")
            self.info_text.set_text(
                f"offset={self._parse_int_box(self.offset_box, 0)}  "
                f"L={wheel_base_m:.6f}  kv={kv:.8f}  bias={bias:.6f}  "
                f"mae={mae:.6f}  rmse={rmse:.6f}  r2={r2:.6f}  "
                f"samples={len(series.frame_id)}"
            )
            self._update_plot(series, yaw_raw, yaw_filtered, yaw_model, "(Fit)")
        except Exception as exc:
            self.info_text.set_text(f"[ERROR] {exc}")
            self.fig.canvas.draw_idle()

    def show(self) -> None:
        print("Controls:")
        print("  Offset: yawrate frame shift relative to delta/speed")
        print("  Plot: draw raw yawrate, unbiased filtered yawrate, and model yawrate")
        print("  Fit: identify L and kv, update text boxes, and redraw")
        print("  Mouse wheel: Zoom in/out")
        print("  Left mouse drag on plot: Box zoom")
        print("  Mouse move: Vertical hover line and value readout")
        print("  R: Reset plot view")
        plt.show()


def main() -> int:
    parser = argparse.ArgumentParser(description="Interactive yawrate identification tool")
    parser.add_argument("--csv", required=True, help="Path to lat_control_log.csv")
    parser.add_argument(
        "--steer-ratio",
        type=float,
        default=24.8,
        help="Steering wheel ratio used to convert delta_real(deg) to front wheel angle",
    )
    args = parser.parse_args()

    csv_path = Path(args.csv)
    if not csv_path.exists():
        raise SystemExit(f"[ERROR] CSV not found: {csv_path}")
    if args.steer_ratio <= 1e-6:
        raise SystemExit("[ERROR] --steer-ratio must be positive")

    app = IdentifyApp(csv_path=csv_path, steer_ratio=args.steer_ratio)
    app.show()
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
