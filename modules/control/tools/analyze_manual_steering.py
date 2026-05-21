#!/usr/bin/env python3
"""Analyze manual-driving steering angle/rate, yawrate and ay by speed bins."""

from __future__ import annotations

import argparse
import csv
from dataclasses import dataclass
import math
from pathlib import Path
import statistics
import sys
import time
import textwrap
from typing import Dict, List, Mapping, Optional, Sequence, Tuple


@dataclass
class RawRow:
    source: str
    timestamp: float
    speed_mps: float
    yawrate_radps: float
    front_wheel_rad: float


@dataclass
class Sample:
    source: str
    timestamp: float
    speed_mps: float
    yawrate_radps: float
    front_wheel_rad: float
    steering_wheel_rad: float
    steering_wheel_rate_radps: float


@dataclass
class SummaryRow:
    speed_bin: str
    speed_low_kph: float
    speed_high_kph: float
    count: int
    mean_speed_kph: float
    mean_yawrate_degps: float
    median_abs_yawrate_degps: float
    envelope_abs_yawrate_degps: float
    mean_ay_mps2: float
    median_abs_ay_mps2: float
    envelope_abs_ay_mps2: float
    mean_front_wheel_deg: float
    median_front_wheel_deg: float
    envelope_abs_front_wheel_deg: float
    mean_steering_wheel_deg: float
    median_steering_wheel_deg: float
    envelope_abs_steering_wheel_deg: float
    median_abs_steering_wheel_rate_degps: float
    envelope_abs_steering_wheel_rate_degps: float


@dataclass
class LimitCurve:
    name: str
    kind: str
    speeds_kph: List[float]
    values: List[float]


def _to_float(value: object, default: float = float("nan")) -> float:
    try:
        return float(value)  # type: ignore[arg-type]
    except Exception:
        return default


def _is_finite(value: float) -> bool:
    return math.isfinite(value)


def _mean(values: Sequence[float]) -> float:
    vals = [v for v in values if _is_finite(v)]
    return sum(vals) / len(vals) if vals else float("nan")


def _median(values: Sequence[float]) -> float:
    vals = [v for v in values if _is_finite(v)]
    return statistics.median(vals) if vals else float("nan")


def _percentile(values: Sequence[float], pct: float) -> float:
    vals = sorted(v for v in values if _is_finite(v))
    if not vals:
        return float("nan")
    if len(vals) == 1:
        return vals[0]
    pos = (len(vals) - 1) * pct / 100.0
    low = int(math.floor(pos))
    high = int(math.ceil(pos))
    if low == high:
        return vals[low]
    ratio = pos - low
    return vals[low] * (1.0 - ratio) + vals[high] * ratio


def _moving_average(values: Sequence[float], window: int) -> List[float]:
    if window <= 1:
        return list(values)
    radius = window // 2
    out: List[float] = []
    for idx in range(len(values)):
        left = max(0, idx - radius)
        right = min(len(values), idx + radius + 1)
        chunk = [v for v in values[left:right] if _is_finite(v)]
        out.append(sum(chunk) / len(chunk) if chunk else float("nan"))
    return out


def _find_column(fieldnames: Sequence[str], candidates: Sequence[str]) -> Optional[str]:
    lower = {name.lower(): name for name in fieldnames}
    for candidate in candidates:
        found = lower.get(candidate.lower())
        if found is not None:
            return found
    return None


def _discover_csv_files(path: Path) -> List[Path]:
    if not path.exists():
        raise FileNotFoundError(f"CSV path does not exist: {path}")
    if path.is_file():
        if path.suffix.lower() != ".csv":
            raise ValueError(f"input file must be .csv: {path}")
        return [path]
    return sorted(
        csv_path
        for csv_path in path.glob("*.csv")
        if not csv_path.name.endswith("_steering_summary.csv")
    )


def _speed_from_row(row: Dict[str, str], speed_col: str, vy_col: Optional[str]) -> float:
    if speed_col == "__hypot_vx_vy__":
        vx = _to_float(row.get("vx", "nan"))
        vy = _to_float(row.get(vy_col or "vy", "0"), 0.0)
        return math.hypot(vx, vy)
    return abs(_to_float(row.get(speed_col, "nan")))


def _load_raw_rows(
    csv_files: Sequence[Path],
    manual_hnp_status: Optional[float],
    manual_hnp_op: str,
    min_speed_mps: float,
    max_abs_yawrate_radps: float,
    steering_ratio: float,
) -> List[RawRow]:
    raw_rows: List[RawRow] = []
    for csv_path in csv_files:
        with csv_path.open("r", newline="", encoding="utf-8") as f:
            reader = csv.DictReader(f)
            fieldnames = reader.fieldnames or []
            timestamp_col = _find_column(fieldnames, ["timestamp", "time", "time_s"])
            speed_col = _find_column(fieldnames, ["speed_mps", "speed", "vx"])
            vy_col = _find_column(fieldnames, ["vy"])
            yawrate_col = _find_column(fieldnames, ["yawrate", "yaw_rate", "yaw_rate_raw"])
            front_wheel_col = _find_column(fieldnames, ["wheel_real_rad", "front_wheel_rad", "delta_rad", "steer_rad"])
            steering_wheel_col = _find_column(fieldnames, ["steering_wheel_rad", "steer_wheel_rad"])
            hnp_col = _find_column(fieldnames, ["hnp_work_status"])

            missing = []
            if timestamp_col is None:
                missing.append("timestamp")
            if speed_col is None:
                missing.append("speed/vx")
            if yawrate_col is None:
                missing.append("yawrate")
            if front_wheel_col is None and steering_wheel_col is None:
                missing.append("wheel_real_rad/front_wheel_rad/steering_wheel_rad")
            if missing:
                print(f"[WARN] skip {csv_path}, missing columns: {', '.join(missing)}", file=sys.stderr)
                continue

            speed_key = "__hypot_vx_vy__" if speed_col == "vx" and vy_col else speed_col
            for row in reader:
                if manual_hnp_status is not None and hnp_col is not None:
                    hnp_status = _to_float(row.get(hnp_col, "nan"))
                    if manual_hnp_op == "eq" and hnp_status != manual_hnp_status:
                        continue
                    if manual_hnp_op == "ne" and hnp_status == manual_hnp_status:
                        continue

                timestamp = _to_float(row.get(timestamp_col, "nan"))
                speed_mps = _speed_from_row(row, speed_key, vy_col)
                yawrate = _to_float(row.get(yawrate_col, "nan"))
                if steering_wheel_col is not None:
                    steering_wheel_rad = _to_float(row.get(steering_wheel_col, "nan"))
                    front_wheel_rad = steering_wheel_rad / steering_ratio
                else:
                    front_wheel_rad = _to_float(row.get(front_wheel_col or "", "nan"))

                values = [timestamp, speed_mps, yawrate, front_wheel_rad]
                if not all(_is_finite(v) for v in values):
                    continue
                if speed_mps < min_speed_mps:
                    continue
                if abs(yawrate) > max_abs_yawrate_radps:
                    continue
                raw_rows.append(RawRow(str(csv_path), timestamp, speed_mps, yawrate, front_wheel_rad))
    return raw_rows


def _build_samples(
    raw_rows: Sequence[RawRow],
    steering_ratio: float,
    max_abs_steering_rate_degps: float,
    steer_filter_window: int,
    rate_filter_window: int,
) -> List[Sample]:
    by_source: Dict[str, List[RawRow]] = {}
    for row in raw_rows:
        by_source.setdefault(row.source, []).append(row)

    max_abs_rate = math.radians(max_abs_steering_rate_degps)
    samples: List[Sample] = []
    for source_rows in by_source.values():
        rows = sorted(source_rows, key=lambda row: row.timestamp)
        steering_raw = [row.front_wheel_rad * steering_ratio for row in rows]
        steering_filtered = _moving_average(steering_raw, steer_filter_window)

        rates: List[float] = []
        for idx, row in enumerate(rows):
            if idx == 0:
                rates.append(0.0)
                continue
            dt = row.timestamp - rows[idx - 1].timestamp
            if dt <= 1e-4:
                rates.append(float("nan"))
            else:
                rates.append((steering_filtered[idx] - steering_filtered[idx - 1]) / dt)
        rates_filtered = _moving_average(rates, rate_filter_window)

        for row, steering_wheel_rad, rate in zip(rows, steering_filtered, rates_filtered):
            if not _is_finite(rate) or abs(rate) > max_abs_rate:
                continue
            samples.append(
                Sample(
                    source=row.source,
                    timestamp=row.timestamp,
                    speed_mps=row.speed_mps,
                    yawrate_radps=row.yawrate_radps,
                    front_wheel_rad=steering_wheel_rad / steering_ratio,
                    steering_wheel_rad=steering_wheel_rad,
                    steering_wheel_rate_radps=rate,
                )
            )
    return samples


def _speed_kph(speed_mps: float) -> float:
    return speed_mps * 3.6


def _yawrate_degps(yawrate_radps: float) -> float:
    return math.degrees(yawrate_radps)


def _ay_mps2(sample: Sample) -> float:
    return sample.yawrate_radps * sample.speed_mps


def _summarize(samples: Sequence[Sample], bin_size_kph: float, min_count: int, envelope_percentile: float) -> List[SummaryRow]:
    grouped: Dict[int, List[Sample]] = {}
    for sample in samples:
        idx = int(math.floor(_speed_kph(sample.speed_mps) / bin_size_kph))
        grouped.setdefault(idx, []).append(sample)

    rows: List[SummaryRow] = []
    for idx in sorted(grouped):
        group = grouped[idx]
        if len(group) < min_count:
            continue
        low = idx * bin_size_kph
        high = (idx + 1) * bin_size_kph
        speeds = [_speed_kph(s.speed_mps) for s in group]
        yawrates = [_yawrate_degps(s.yawrate_radps) for s in group]
        ay = [_ay_mps2(s) for s in group]
        front_deg = [math.degrees(s.front_wheel_rad) for s in group]
        steer_deg = [math.degrees(s.steering_wheel_rad) for s in group]
        steer_rate = [math.degrees(s.steering_wheel_rate_radps) for s in group]
        rows.append(
            SummaryRow(
                speed_bin=f"[{low:.1f},{high:.1f})",
                speed_low_kph=low,
                speed_high_kph=high,
                count=len(group),
                mean_speed_kph=_mean(speeds),
                mean_yawrate_degps=_mean(yawrates),
                median_abs_yawrate_degps=_median([abs(v) for v in yawrates]),
                envelope_abs_yawrate_degps=_percentile([abs(v) for v in yawrates], envelope_percentile),
                mean_ay_mps2=_mean(ay),
                median_abs_ay_mps2=_median([abs(v) for v in ay]),
                envelope_abs_ay_mps2=_percentile([abs(v) for v in ay], envelope_percentile),
                mean_front_wheel_deg=_mean(front_deg),
                median_front_wheel_deg=_median(front_deg),
                envelope_abs_front_wheel_deg=_percentile([abs(v) for v in front_deg], envelope_percentile),
                mean_steering_wheel_deg=_mean(steer_deg),
                median_steering_wheel_deg=_median(steer_deg),
                envelope_abs_steering_wheel_deg=_percentile([abs(v) for v in steer_deg], envelope_percentile),
                median_abs_steering_wheel_rate_degps=_median([abs(v) for v in steer_rate]),
                envelope_abs_steering_wheel_rate_degps=_percentile([abs(v) for v in steer_rate], envelope_percentile),
            )
        )
    return rows


def _write_summary(path: Path, rows: Sequence[SummaryRow]) -> None:
    path.parent.mkdir(parents=True, exist_ok=True)
    with path.open("w", newline="", encoding="utf-8") as f:
        writer = csv.writer(f)
        writer.writerow([field for field in SummaryRow.__dataclass_fields__])
        for row in rows:
            writer.writerow([getattr(row, field) for field in SummaryRow.__dataclass_fields__])


def _strip_pbtxt_comment(line: str) -> str:
    return line.split("#", 1)[0]


def _extract_scheduler_blocks(text: str, name: str) -> List[Tuple[int, str]]:
    blocks: List[Tuple[int, str]] = []
    search_from = 0
    token = f"{name}:"
    while True:
        start = text.find(token, search_from)
        if start < 0:
            break
        brace = text.find("{", start + len(token))
        if brace < 0:
            break
        depth = 0
        end = brace
        for idx in range(brace, len(text)):
            char = text[idx]
            if char == "{":
                depth += 1
            elif char == "}":
                depth -= 1
                if depth == 0:
                    end = idx + 1
                    break
        line_no = text[:start].count("\n") + 1
        blocks.append((line_no, text[brace:end]))
        search_from = end
    return blocks


def _parse_scheduler_pairs(block: str) -> List[Tuple[float, float]]:
    pairs: List[Tuple[float, float]] = []
    current_speed: Optional[float] = None
    for raw_line in block.splitlines():
        line = _strip_pbtxt_comment(raw_line).strip()
        if not line:
            continue
        if line.startswith("speed:"):
            current_speed = _to_float(line.split(":", 1)[1].strip())
        elif line.startswith("ratio:") and current_speed is not None:
            ratio = _to_float(line.split(":", 1)[1].strip())
            if _is_finite(current_speed) and _is_finite(ratio):
                pairs.append((current_speed, ratio))
            current_speed = None
    return pairs


def _default_limit_config_path() -> Path:
    return (
        Path(__file__).resolve().parents[2]
        / "configs/control/scenarios/lane_follow_scenario_config.pb.txt"
    )


def _load_limit_curves(config_path: Optional[Path]) -> List[LimitCurve]:
    if config_path is None:
        return []
    if not config_path.exists():
        print(f"[WARN] limit config not found, skip config limit curves: {config_path}", file=sys.stderr)
        return []

    text = config_path.read_text(encoding="utf-8")
    curves: List[LimitCurve] = []

    def append_curve(block_name: str, label: str, kind: str, speed_scale: float, min_abs_ratio: float) -> None:
        for line_no, block in _extract_scheduler_blocks(text, block_name):
            pairs = _parse_scheduler_pairs(block)
            if not pairs:
                continue
            max_abs_ratio = max(abs(ratio) for _speed, ratio in pairs)
            if max_abs_ratio < min_abs_ratio:
                continue
            speeds = [speed * speed_scale for speed, _ratio in pairs]
            values = [ratio for _speed, ratio in pairs]
            curves.append(
                LimitCurve(
                    name=f"{label} L{line_no}",
                    kind=kind,
                    speeds_kph=speeds,
                    values=values,
                )
            )

    append_curve("steer_gain_scheduler", "steer limit", "angle", 1.0, 10.0)
    append_curve("steer_rate_gain_scheduler", "steer rate limit", "rate", 3.6, 10.0)
    append_curve("steer_bound_gain_scheduler", "mpc steer bound", "angle", 1.0, 10.0)
    append_curve("steer_rate_bound_gain_scheduler", "mpc steer rate bound", "rate", 1.0, 10.0)
    return curves


def _safe_ratio(value: float, envelope: float) -> float:
    if not _is_finite(value) or not _is_finite(envelope) or envelope <= 1e-9:
        return 0.0
    return abs(value) / envelope


def _summary_for_speed(summary: Sequence[SummaryRow], speed_kph: float) -> Optional[SummaryRow]:
    if not summary:
        return None
    for row in summary:
        if row.speed_low_kph <= speed_kph < row.speed_high_kph:
            return row
    return min(
        summary,
        key=lambda row: abs(((row.speed_low_kph + row.speed_high_kph) * 0.5) - speed_kph),
    )


def _envelope_priority(sample: Sample, summary: Sequence[SummaryRow]) -> float:
    speed_kph = _speed_kph(sample.speed_mps)
    row = _summary_for_speed(summary, speed_kph)
    if row is None:
        return 0.0

    steer_deg = math.degrees(sample.steering_wheel_rad)
    rate_degps = math.degrees(sample.steering_wheel_rate_radps)
    yawrate_degps = _yawrate_degps(sample.yawrate_radps)
    ay_mps2 = _ay_mps2(sample)
    return max(
        _safe_ratio(steer_deg, row.envelope_abs_steering_wheel_deg),
        _safe_ratio(rate_degps, row.envelope_abs_steering_wheel_rate_degps),
        _safe_ratio(yawrate_degps, row.envelope_abs_yawrate_degps),
        _safe_ratio(ay_mps2, row.envelope_abs_ay_mps2),
    )


def _sample_for_plot(samples: Sequence[Sample], summary: Sequence[SummaryRow], max_points: int) -> List[Sample]:
    if max_points <= 0 or len(samples) <= max_points:
        return list(samples)

    # Keep a sparse uniform background so the cloud shape near zero is still visible,
    # then spend most points on samples close to any envelope.
    uniform_count = min(len(samples), max(1, int(max_points * 0.2)))
    step = max(1, int(math.floor(len(samples) / uniform_count)))
    selected_indices = set(range(0, len(samples), step))
    if len(selected_indices) > uniform_count:
        selected_indices = set(sorted(selected_indices)[:uniform_count])

    remaining_count = max_points - len(selected_indices)
    ranked = []
    for idx, sample in enumerate(samples):
        if idx in selected_indices:
            continue
        priority = _envelope_priority(sample, summary)
        # Deterministic tie breaker keeps repeated runs stable.
        tie_breaker = (idx * 2654435761 % 1000003) * 1e-12
        ranked.append((priority + tie_breaker, idx))
    ranked.sort(reverse=True)
    selected_indices.update(idx for _priority, idx in ranked[:remaining_count])
    return [samples[idx] for idx in sorted(selected_indices)]


def _draw_plot(
    samples: Sequence[Sample],
    csv_files: Sequence[Path],
    summary: Sequence[SummaryRow],
    limit_curves: Sequence[LimitCurve],
    bin_size_kph: float,
    min_count: int,
    max_points: int,
    save_path: Optional[Path],
    envelope_percentile: float,
) -> None:
    try:
        import matplotlib.pyplot as plt
        import numpy as np
        from matplotlib.widgets import Button, CheckButtons, TextBox
    except Exception as exc:  # pragma: no cover
        raise RuntimeError(f"matplotlib import failed: {exc}") from exc

    fig, axes = plt.subplots(2, 2, figsize=(16, 10))
    fig.suptitle("Manual Steering / Yawrate Analysis", fontsize=14)

    sample_sources = {sample.source for sample in samples}
    source_paths = [str(path) for path in csv_files]
    source_labels = []
    used_labels: Dict[str, int] = {}
    for source in source_paths:
        label = Path(source).name
        used_labels[label] = used_labels.get(label, 0) + 1
        if used_labels[label] > 1:
            label = f"{label}#{used_labels[label]}"
        if source not in sample_sources:
            label = f"{label} (no valid samples)"
        wrapped = textwrap.wrap(label, width=36, break_long_words=False, break_on_hyphens=False) or [label]
        source_labels.append(
            f"{len(source_labels) + 1}. {wrapped[0]}"
            + "".join(f"\n   {part}" for part in wrapped[1:])
        )
    selected_sources = set(source_paths)
    all_speed_kph = [_speed_kph(sample.speed_mps) for sample in samples]
    default_speed_min_kph = math.floor(min(all_speed_kph)) if all_speed_kph else 0.0
    default_speed_max_kph = math.ceil(max(all_speed_kph)) if all_speed_kph else 0.0

    def plot_arrays(plot_source_samples: Sequence[Sample], plot_summary: Sequence[SummaryRow]) -> Dict[str, List[float]]:
        plot_samples = _sample_for_plot(plot_source_samples, plot_summary, max_points)
        plot_speed = [_speed_kph(s.speed_mps) for s in plot_samples]
        plot_yawrate = [_yawrate_degps(s.yawrate_radps) for s in plot_samples]
        plot_ay = [_ay_mps2(s) for s in plot_samples]
        plot_steer = [math.degrees(s.steering_wheel_rad) for s in plot_samples]
        plot_rate = [math.degrees(s.steering_wheel_rate_radps) for s in plot_samples]
        return {
            "speed": plot_speed,
            "yawrate": plot_yawrate,
            "abs_yawrate": [abs(v) for v in plot_yawrate],
            "ay": plot_ay,
            "steer": plot_steer,
            "abs_steer": [abs(v) for v in plot_steer],
            "rate": plot_rate,
        }

    plot_data = plot_arrays(samples, summary)

    current_summary = {"rows": list(summary), "percentile": envelope_percentile}
    label = f"P{current_summary['percentile']:g}"
    centers = [(r.speed_low_kph + r.speed_high_kph) * 0.5 for r in current_summary["rows"]]
    env_steer = [r.envelope_abs_steering_wheel_deg for r in current_summary["rows"]]
    env_rate = [r.envelope_abs_steering_wheel_rate_degps for r in current_summary["rows"]]
    env_yawrate = [r.envelope_abs_yawrate_degps for r in current_summary["rows"]]
    env_ay = [r.envelope_abs_ay_mps2 for r in current_summary["rows"]]
    scatter_artists = []
    envelope_artists = []
    colorbar_specs = []
    colorbar_artists = []

    limit_colors = ["#ff1744", "#ff9100", "#7c4dff", "#00b8d4"]

    def curves_for_kind(kind: str) -> List[LimitCurve]:
        return [curve for curve in limit_curves if curve.kind == kind]

    def add_hover(ax, hover_data: Dict[str, object], unit: str) -> None:
        vline = ax.axvline(0.0, color="#111111", linestyle="--", linewidth=1.2, alpha=0.85)
        vline.set_visible(False)
        ann = ax.annotate(
            "",
            xy=(0.0, 0.0),
            xytext=(12, 12),
            textcoords="offset points",
            bbox={"boxstyle": "round,pad=0.35", "fc": "#fff7cc", "ec": "#333333", "alpha": 0.95},
            arrowprops={"arrowstyle": "->", "color": "#333333"},
        )
        ann.set_visible(False)
        state = {"idx": None, "last_update_s": 0.0}

        def on_move(event) -> None:
            xs = hover_data["xs"]
            ys = hover_data["ys"]
            name = hover_data["name"]
            if event.inaxes != ax or event.xdata is None or event.ydata is None or not xs:
                if ann.get_visible() or vline.get_visible():
                    ann.set_visible(False)
                    vline.set_visible(False)
                    fig.canvas.draw_idle()
                return
            now = time.monotonic()
            if now - state["last_update_s"] < 0.05:
                return
            idx = min(range(len(xs)), key=lambda i: abs(xs[i] - event.xdata))
            if state["idx"] == idx and ann.get_visible() and vline.get_visible():
                return
            state["idx"] = idx
            state["last_update_s"] = now
            y_abs = ys[idx]
            y_value = y_abs if event.ydata >= 0.0 else -y_abs
            vline.set_xdata([xs[idx], xs[idx]])
            vline.set_visible(True)
            ann.xy = (xs[idx], y_value)
            ann.set_text(f"{name}\nspeed: {xs[idx]:.1f} kph\n+{y_abs:.3f} {unit}\n-{y_abs:.3f} {unit}")
            ann.set_visible(True)
            fig.canvas.draw_idle()

        fig.canvas.mpl_connect("motion_notify_event", on_move)

    def set_panel_limits(
        ax,
        data: Mapping[str, List[float]],
        y_key: str,
        env: Sequence[float],
        limit_values: Sequence[float],
    ) -> None:
        xs = data["speed"]
        ys = data[y_key]
        if xs:
            x_min = min(xs)
            x_max = max(xs)
            x_pad = max(1.0, (x_max - x_min) * 0.04)
            ax.set_xlim(x_min - x_pad, x_max + x_pad)
        y_values = list(ys)
        y_values.extend(env)
        y_values.extend(-v for v in env)
        y_values.extend(limit_values)
        y_values.extend(-v for v in limit_values)
        y_values = [v for v in y_values if _is_finite(v)]
        if y_values:
            y_min = min(y_values)
            y_max = max(y_values)
            y_pad = max(1.0, (y_max - y_min) * 0.08)
            ax.set_ylim(y_min - y_pad, y_max + y_pad)

    panel_states = []

    def draw_panel(ax, y_key, color_key, cmap, env, env_attr, title, ylabel, cbar_label, marker, unit, name, envelope_color, limit_kind):
        sc = ax.scatter(plot_data["speed"], plot_data[y_key], c=plot_data[color_key], s=5, alpha=0.55, cmap=cmap)
        scatter_artists.append(sc)
        panel_label = f"{label} envelope |{name}|"
        pos_line = ax.plot(
            centers,
            env,
            "-",
            color=envelope_color,
            linewidth=3.0,
            label=panel_label,
            zorder=5,
        )[0]
        neg_line = ax.plot(
            centers,
            [-v for v in env],
            "-",
            color=envelope_color,
            linewidth=3.0,
            label="_nolegend_",
            zorder=5,
        )[0]
        envelope_artists.extend([pos_line, neg_line])
        limit_lines = []
        limit_values: List[float] = []
        for curve_idx, curve in enumerate(curves_for_kind(limit_kind)):
            color = limit_colors[curve_idx % len(limit_colors)]
            limit_values.extend(curve.values)
            upper = ax.plot(
                curve.speeds_kph,
                curve.values,
                "-",
                color=color,
                linewidth=2.2,
                label=curve.name,
                zorder=6,
            )[0]
            lower = ax.plot(
                curve.speeds_kph,
                [-v for v in curve.values],
                "-",
                color=color,
                linewidth=2.2,
                label="_nolegend_",
                zorder=6,
            )[0]
            limit_lines.extend([upper, lower])
        hover_data: Dict[str, object] = {"xs": centers, "ys": env, "name": f"{label} {name}"}
        add_hover(ax, hover_data, unit)
        ax.set_title(title)
        ax.set_xlabel("speed [kph]")
        ax.set_ylabel(ylabel)
        ax.grid(True, alpha=0.3)
        legend = ax.legend(loc="upper right")
        colorbar_specs.append((sc, ax, cbar_label))
        set_panel_limits(ax, plot_data, y_key, env, limit_values)
        panel_states.append(
            {
                "name": name,
                "scatter": sc,
                "y_key": y_key,
                "color_key": color_key,
                "pos_line": pos_line,
                "neg_line": neg_line,
                "env_attr": env_attr,
                "hover": hover_data,
                "legend": legend,
                "ax": ax,
                "limit_values": limit_values,
                "limit_lines": limit_lines,
            }
        )

    draw_panel(axes[0][0], "steer", "yawrate", "coolwarm", env_steer, "envelope_abs_steering_wheel_deg", "Steering wheel angle vs speed", "steering wheel angle [deg]", "yawrate [deg/s]", "o", "deg", "steering angle", "#00e5ff", "angle")
    draw_panel(axes[0][1], "rate", "abs_yawrate", "viridis", env_rate, "envelope_abs_steering_wheel_rate_degps", "Steering wheel rate vs speed", "steering wheel rate [deg/s]", "abs yawrate [deg/s]", "s", "deg/s", "steering rate", "#ffea00", "rate")
    draw_panel(axes[1][0], "yawrate", "abs_steer", "plasma", env_yawrate, "envelope_abs_yawrate_degps", "Yawrate vs speed", "yawrate [deg/s]", "abs steering wheel angle [deg]", "d", "deg/s", "yawrate", "#00ff6a", "")
    draw_panel(axes[1][1], "ay", "abs_steer", "magma", env_ay, "envelope_abs_ay_mps2", "Lateral acceleration vs speed", "ay = yawrate * v [m/s^2]", "abs steering wheel angle [deg]", "^", "m/s^2", "ay", "#ff4fd8", "")

    show_source_selector = len(source_paths) > 1
    fig.tight_layout(rect=[0, 0.175, 0.76 if show_source_selector else 1, 0.96])
    speed_min_box_ax = fig.add_axes([0.18, 0.095, 0.10, 0.045])
    speed_max_box_ax = fig.add_axes([0.36, 0.095, 0.10, 0.045])
    pct_box_ax = fig.add_axes([0.18, 0.026, 0.11, 0.05])
    apply_pct_button_ax = fig.add_axes([0.305, 0.026, 0.12, 0.05])
    scatter_button_ax = fig.add_axes([0.445, 0.026, 0.13, 0.05])
    envelope_button_ax = fig.add_axes([0.595, 0.026, 0.13, 0.05])
    colorbar_button_ax = fig.add_axes([0.745, 0.026, 0.13, 0.05])
    speed_min_box = TextBox(speed_min_box_ax, "Speed Min kph", initial=f"{default_speed_min_kph:g}")
    speed_max_box = TextBox(speed_max_box_ax, "Speed Max kph", initial=f"{default_speed_max_kph:g}")
    pct_box = TextBox(pct_box_ax, "Envelope Pct", initial=f"{envelope_percentile:g}")
    apply_pct_button = Button(apply_pct_button_ax, "Draw Plot", color="#ff8c00", hovercolor="#ffb347")
    scatter_button = Button(scatter_button_ax, "Hide Scatter", color="#eef3ff", hovercolor="#d9e7ff")
    envelope_button = Button(envelope_button_ax, "Hide Envelope", color="#fff3df", hovercolor="#ffe0aa")
    colorbar_button = Button(colorbar_button_ax, "Show Colorbar", color="#f1efff", hovercolor="#dfd8ff")
    scatter_state = {"visible": True}
    envelope_state = {"visible": True}
    colorbar_state = {"visible": False}

    def set_button_style(button, visible: bool) -> None:
        if visible:
            button.color = "#dff7df"
            button.hovercolor = "#bdf0bd"
            button.ax.set_facecolor(button.color)
        else:
            button.color = "#eeeeee"
            button.hovercolor = "#ffd6d6"
            button.ax.set_facecolor(button.color)

    set_button_style(scatter_button, True)
    set_button_style(envelope_button, True)
    set_button_style(colorbar_button, False)
    apply_pct_button.ax.set_facecolor(apply_pct_button.color)

    def toggle_scatter(_event) -> None:
        scatter_state["visible"] = not scatter_state["visible"]
        for artist in scatter_artists:
            artist.set_visible(scatter_state["visible"])
        scatter_button.label.set_text("Hide Scatter" if scatter_state["visible"] else "Show Scatter")
        set_button_style(scatter_button, scatter_state["visible"])
        fig.canvas.draw_idle()

    scatter_button.on_clicked(toggle_scatter)

    def toggle_envelope(_event) -> None:
        envelope_state["visible"] = not envelope_state["visible"]
        for artist in envelope_artists:
            artist.set_visible(envelope_state["visible"])
        envelope_button.label.set_text("Hide Envelope" if envelope_state["visible"] else "Show Envelope")
        set_button_style(envelope_button, envelope_state["visible"])
        fig.canvas.draw_idle()

    envelope_button.on_clicked(toggle_envelope)

    def toggle_colorbar(_event) -> None:
        colorbar_state["visible"] = not colorbar_state["visible"]
        if colorbar_state["visible"]:
            if not colorbar_artists:
                for sc, ax, cbar_label in colorbar_specs:
                    colorbar_artists.append(fig.colorbar(sc, ax=ax, label=cbar_label))
            for cbar in colorbar_artists:
                cbar.ax.set_visible(True)
        else:
            for cbar in colorbar_artists:
                cbar.ax.set_visible(False)
        colorbar_button.label.set_text("Hide Colorbar" if colorbar_state["visible"] else "Show Colorbar")
        set_button_style(colorbar_button, colorbar_state["visible"])
        fig.canvas.draw_idle()

    colorbar_button.on_clicked(toggle_colorbar)

    def active_samples(speed_min_kph: float, speed_max_kph: float) -> List[Sample]:
        return [
            sample
            for sample in samples
            if sample.source in selected_sources
            and speed_min_kph <= _speed_kph(sample.speed_mps) <= speed_max_kph
        ]

    def redraw_plot(pct: float, speed_min_kph: float, speed_max_kph: float, reason: str) -> bool:
        nonlocal plot_data
        plot_source_samples = active_samples(speed_min_kph, speed_max_kph)
        if not plot_source_samples:
            print("[WARN] no samples selected by current CSV/speed range; keep current plot", file=sys.stderr)
            return False

        new_rows = _summarize(plot_source_samples, bin_size_kph, min_count, pct)
        if not new_rows:
            print("[WARN] no speed bins have enough samples for current CSV selection", file=sys.stderr)
            return False

        current_summary["rows"] = list(new_rows)
        current_summary["percentile"] = pct
        plot_data = plot_arrays(plot_source_samples, new_rows)
        new_label = f"P{pct:g}"
        new_centers = [(r.speed_low_kph + r.speed_high_kph) * 0.5 for r in new_rows]
        for idx, state in enumerate(panel_states):
            env_attr = state["env_attr"]
            env = [getattr(r, env_attr) for r in new_rows]
            y_key = state["y_key"]
            color_key = state["color_key"]
            sc = state["scatter"]
            offsets = (
                np.column_stack((plot_data["speed"], plot_data[y_key]))
                if plot_data["speed"]
                else np.empty((0, 2))
            )
            sc.set_offsets(offsets)
            color_values = np.asarray(plot_data[color_key], dtype=float)
            sc.set_array(color_values)
            if len(color_values):
                sc.set_clim(float(np.nanmin(color_values)), float(np.nanmax(color_values)))
            sc.set_visible(scatter_state["visible"])
            if idx < len(colorbar_artists):
                colorbar_artists[idx].update_normal(sc)

            pos_line = state["pos_line"]
            neg_line = state["neg_line"]
            name = state["name"]
            pos_line.set_data(new_centers, env)
            neg_line.set_data(new_centers, [-v for v in env])
            pos_line.set_label(f"{new_label} envelope |{name}|")
            pos_line.set_visible(envelope_state["visible"])
            neg_line.set_visible(envelope_state["visible"])
            hover = state["hover"]
            hover["xs"] = new_centers
            hover["ys"] = env
            hover["name"] = f"{new_label} {name}"
            ax = state["ax"]
            set_panel_limits(ax, plot_data, y_key, env, state["limit_values"])
            ax.legend(loc="upper right")

        fig.suptitle(
            f"Manual Steering / Yawrate Analysis    CSV: {len(selected_sources)}/{len(source_paths)}    "
            f"speed: {speed_min_kph:g}-{speed_max_kph:g} kph    samples: {len(plot_source_samples)}",
            fontsize=14,
        )
        print(
            f"[INFO] redraw plot: {reason}, csv={len(selected_sources)}/{len(source_paths)}, "
            f"speed={speed_min_kph:g}-{speed_max_kph:g} kph, samples={len(plot_source_samples)}, {new_label}"
        )
        fig.canvas.draw_idle()
        return True

    def apply_percentile(_event) -> None:
        apply_pct_button.label.set_text("Drawing...")
        apply_pct_button.color = "#ffcc66"
        apply_pct_button.hovercolor = "#ffcc66"
        apply_pct_button.ax.set_facecolor(apply_pct_button.color)
        fig.canvas.draw_idle()
        fig.canvas.flush_events()
        text = pct_box.text.strip()
        try:
            try:
                pct = float(text)
            except ValueError:
                print(f"[WARN] invalid envelope percentile: {text}", file=sys.stderr)
                return
            if not 0.0 < pct <= 100.0:
                print("[WARN] envelope percentile must be in (0, 100]", file=sys.stderr)
                return

            try:
                speed_min_kph = float(speed_min_box.text.strip())
                speed_max_kph = float(speed_max_box.text.strip())
            except ValueError:
                print("[WARN] invalid speed range; Speed Min/Max must be numbers", file=sys.stderr)
                return
            if speed_min_kph > speed_max_kph:
                print("[WARN] invalid speed range; Speed Min must be <= Speed Max", file=sys.stderr)
                return

            redraw_plot(pct, speed_min_kph, speed_max_kph, "draw")
        finally:
            apply_pct_button.label.set_text("Draw Plot")
            apply_pct_button.color = "#ff8c00"
            apply_pct_button.hovercolor = "#ffb347"
            apply_pct_button.ax.set_facecolor(apply_pct_button.color)
            fig.canvas.draw_idle()

    apply_pct_button.on_clicked(apply_percentile)
    pct_box.on_submit(apply_percentile)
    speed_min_box.on_submit(apply_percentile)
    speed_max_box.on_submit(apply_percentile)
    if show_source_selector:
        source_ax = fig.add_axes([0.775, 0.16, 0.215, 0.74])
        source_ax.set_title("CSV files\n(click Draw Plot)", fontsize=11, pad=8)
        source_checks = CheckButtons(source_ax, source_labels, [True] * len(source_labels))
        for label in source_checks.labels:
            label.set_fontsize(9.5)
            label.set_clip_on(False)

        # CheckButtons draws boxes in axes coordinates; in a tall side panel the
        # default "square" becomes a skinny rectangle in screen pixels.
        # Shrink and reshape them into small, readable checkboxes.
        box_w = 0.022
        box_h = 0.022
        for rect in getattr(source_checks, "rectangles", []):
            cx = rect.get_x() + rect.get_width() * 0.5
            cy = rect.get_y() + rect.get_height() * 0.5
            rect.set_width(box_w)
            rect.set_height(box_h)
            rect.set_x(cx - box_w * 0.5)
            rect.set_y(cy - box_h * 0.5)
            rect.set_linewidth(1.0)
        for lines in getattr(source_checks, "lines", []):
            for line in lines:
                xdata = line.get_xdata()
                ydata = line.get_ydata()
                if len(xdata) >= 2 and len(ydata) >= 2:
                    cx = (min(xdata) + max(xdata)) * 0.5
                    cy = (min(ydata) + max(ydata)) * 0.5
                    line.set_xdata([cx - box_w * 0.35, cx + box_w * 0.35])
                    line.set_ydata([cy - box_h * 0.35, cy + box_h * 0.35])
                    line.set_linewidth(1.2)

        def toggle_source(label: str) -> None:
            idx = source_labels.index(label)
            is_selected = source_checks.get_status()[idx]
            source = source_paths[idx]
            if is_selected:
                selected_sources.add(source)
            else:
                selected_sources.discard(source)
            fig.suptitle(
                f"Manual Steering / Yawrate Analysis    pending CSV: {len(selected_sources)}/{len(source_paths)}    "
                "edit speed range if needed, click Draw Plot",
                fontsize=14,
            )
            print(
                f"[INFO] csv selection changed: {len(selected_sources)}/{len(source_paths)}; "
                "click Draw Plot to redraw"
            )
            fig.canvas.draw_idle()

        source_checks.on_clicked(toggle_source)
        fig._source_check_buttons = source_checks  # type: ignore[attr-defined]
    fig._percentile_text_box = pct_box  # type: ignore[attr-defined]
    fig._speed_min_text_box = speed_min_box  # type: ignore[attr-defined]
    fig._speed_max_text_box = speed_max_box  # type: ignore[attr-defined]
    fig._percentile_apply_button = apply_pct_button  # type: ignore[attr-defined]
    fig._scatter_toggle_button = scatter_button  # type: ignore[attr-defined]
    fig._envelope_toggle_button = envelope_button  # type: ignore[attr-defined]
    fig._colorbar_toggle_button = colorbar_button  # type: ignore[attr-defined]

    if save_path is not None:
        save_path.parent.mkdir(parents=True, exist_ok=True)
        fig.savefig(save_path, dpi=160)
        print(f"[INFO] plot saved: {save_path}")
    print("[INFO] show interactive plot; use matplotlib toolbar to zoom/pan")
    plt.show()


def _default_output_dir(input_path: Path) -> Path:
    return input_path if input_path.is_dir() else input_path.parent


def _parse_args() -> argparse.Namespace:
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--csv", required=True, help="CSV file or directory containing extracted CSV files")
    parser.add_argument("--output-dir", default="", help="directory for summary CSV and plot")
    parser.add_argument("--prefix", default="manual_steering", help="output file prefix")
    parser.add_argument("--speed-bin", type=float, default=1.0, help="speed bin size [kph]")
    parser.add_argument("--min-speed", type=float, default=2.0, help="ignore samples below this speed [kph]")
    parser.add_argument("--min-count", type=int, default=20, help="minimum samples required for one speed bin")
    parser.add_argument("--envelope-percentile", type=float, default=100.0, help="percentile used for symmetric envelope")
    parser.add_argument("--steering-ratio", type=float, default=24.8, help="steering wheel / front wheel ratio")
    parser.add_argument("--manual-hnp-status", default="3", help="hnp_work_status value used by --manual-hnp-op; use 'any' to disable this filter")
    parser.add_argument("--manual-hnp-op", choices=["ne", "eq"], default="ne", help="manual-driving filter operator for hnp_work_status")
    parser.add_argument("--max-abs-yawrate", type=float, default=120.0, help="outlier limit [deg/s]")
    parser.add_argument("--max-abs-steering-rate", type=float, default=800.0, help="outlier limit for steering wheel rate [deg/s]")
    parser.add_argument("--steer-filter-window", type=int, default=5, help="moving-average window applied to steering angle before derivative")
    parser.add_argument("--rate-filter-window", type=int, default=5, help="moving-average window applied to steering rate after derivative")
    parser.add_argument("--max-plot-points", type=int, default=80000, help="max scatter points to draw; 0 means draw all samples")
    parser.add_argument("--limit-config", default=str(_default_limit_config_path()), help="pbtxt config used to overlay steering angle/rate limit curves")
    parser.add_argument("--no-config-limits", action="store_true", help="do not overlay steering angle/rate limit curves from pbtxt config")
    parser.add_argument("--no-plot", action="store_true", help="only write summary CSV, do not show plot")
    parser.add_argument("--save-plot", action="store_true", help="also save the interactive plot as PNG")
    return parser.parse_args()


def main() -> int:
    args = _parse_args()
    input_path = Path(args.csv)
    output_dir = Path(args.output_dir) if args.output_dir else _default_output_dir(input_path)
    manual_hnp_status = None if str(args.manual_hnp_status).lower() == "any" else _to_float(args.manual_hnp_status)

    if args.speed_bin <= 0.0:
        print("[ERROR] --speed-bin must be positive", file=sys.stderr)
        return 2
    if args.steering_ratio <= 0.0:
        print("[ERROR] --steering-ratio must be positive", file=sys.stderr)
        return 2
    if not 0.0 < args.envelope_percentile <= 100.0:
        print("[ERROR] --envelope-percentile must be in (0, 100]", file=sys.stderr)
        return 2
    if args.steer_filter_window <= 0 or args.rate_filter_window <= 0:
        print("[ERROR] filter windows must be positive", file=sys.stderr)
        return 2

    try:
        csv_files = _discover_csv_files(input_path)
        if not csv_files:
            raise RuntimeError(f"no CSV files found under: {input_path}")
        print(f"[INFO] csv files: {len(csv_files)}")
        raw_rows = _load_raw_rows(
            csv_files=csv_files,
            manual_hnp_status=manual_hnp_status,
            manual_hnp_op=args.manual_hnp_op,
            min_speed_mps=args.min_speed / 3.6,
            max_abs_yawrate_radps=math.radians(args.max_abs_yawrate),
            steering_ratio=args.steering_ratio,
        )
        samples = _build_samples(
            raw_rows=raw_rows,
            steering_ratio=args.steering_ratio,
            max_abs_steering_rate_degps=args.max_abs_steering_rate,
            steer_filter_window=args.steer_filter_window,
            rate_filter_window=args.rate_filter_window,
        )
        if not samples:
            raise RuntimeError("no valid samples after filtering")
        summary = _summarize(samples, args.speed_bin, args.min_count, args.envelope_percentile)
        if not summary:
            raise RuntimeError("no speed bins have enough samples; reduce --min-count or --speed-bin")

        summary_path = output_dir / f"{args.prefix}_summary.csv"
        _write_summary(summary_path, summary)
        print(f"[INFO] samples: {len(samples)}")
        print(f"[INFO] speed bins: {len(summary)}")
        print(f"[INFO] summary: {summary_path}")
        limit_curves = [] if args.no_config_limits else _load_limit_curves(Path(args.limit_config))
        if limit_curves:
            print(f"[INFO] config limit curves: {len(limit_curves)}")

        if not args.no_plot:
            _draw_plot(
                samples=samples,
                csv_files=csv_files,
                summary=summary,
                limit_curves=limit_curves,
                bin_size_kph=args.speed_bin,
                min_count=args.min_count,
                max_points=args.max_plot_points,
                save_path=output_dir / f"{args.prefix}_overview.png" if args.save_plot else None,
                envelope_percentile=args.envelope_percentile,
            )
    except Exception as exc:
        print(f"[ERROR] analysis failed: {exc}", file=sys.stderr)
        return 1
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
