#!/usr/bin/env python3
"""Analyze planning trajectory curvature/dkappa during autonomous driving."""

from __future__ import annotations

import argparse
import csv
from dataclasses import dataclass
import math
from pathlib import Path
import sys
import textwrap
import time
from typing import Dict, List, Optional, Sequence


@dataclass
class Sample:
    source: str
    speed_kph: float
    kappa: float
    dkappa: float


@dataclass
class SummaryRow:
    speed_bin: str
    speed_low_kph: float
    speed_high_kph: float
    count: int
    envelope_abs_kappa: float
    envelope_abs_dkappa: float
    envelope_abs_steering_wheel_deg: float
    envelope_abs_steering_wheel_rate_degps: float
    envelope_abs_yawrate_degps: float
    envelope_abs_ay_mps2: float


def _to_float(value: object, default: float = float("nan")) -> float:
    try:
        return float(value)  # type: ignore[arg-type]
    except Exception:
        return default


def _is_finite(value: float) -> bool:
    return math.isfinite(value)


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


def _effective_wheel_base(wheel_base: float, speed_kph: float) -> float:
    speed_mps = speed_kph / 3.6
    return wheel_base + 0.01 * speed_mps * speed_mps


def _steering_wheel_deg(kappa: float, speed_kph: float, wheel_base: float, steering_ratio: float) -> float:
    effective_wheel_base = _effective_wheel_base(wheel_base, speed_kph)
    return math.degrees(math.atan(effective_wheel_base * kappa) * steering_ratio)


def _steering_wheel_rate_degps(kappa: float, dkappa: float, speed_kph: float, wheel_base: float, steering_ratio: float) -> float:
    speed_mps = speed_kph / 3.6
    effective_wheel_base = _effective_wheel_base(wheel_base, speed_kph)
    front_wheel_rate = (
        effective_wheel_base
        * dkappa
        * speed_mps
        / (1.0 + (effective_wheel_base * kappa) ** 2)
    )
    return math.degrees(front_wheel_rate * steering_ratio)


def _yawrate_degps(kappa: float, speed_kph: float) -> float:
    speed_mps = speed_kph / 3.6
    return math.degrees(kappa * speed_mps)


def _ay_mps2(kappa: float, speed_kph: float) -> float:
    speed_mps = speed_kph / 3.6
    return kappa * speed_mps * speed_mps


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
        if not csv_path.name.endswith("_summary.csv")
    )


def _load_samples(csv_files: Sequence[Path], min_speed_kph: float, auto_hnp_status: float) -> List[Sample]:
    samples: List[Sample] = []
    for csv_path in csv_files:
        with csv_path.open("r", newline="", encoding="utf-8") as f:
            reader = csv.DictReader(f)
            fieldnames = reader.fieldnames or []
            hnp_col = _find_column(fieldnames, ["hnp_work_status"])
            rt0_v_col = _find_column(fieldnames, ["planning_rt0_v_mps", "planning_first_v_mps"])
            rt0_kappa_col = _find_column(fieldnames, ["planning_rt0_kappa", "planning_first_kappa"])
            rt0_dkappa_col = _find_column(fieldnames, ["planning_rt0_dkappa", "planning_first_dkappa"])
            traj_size_col = _find_column(fieldnames, ["planning_trajectory_size"])

            missing = []
            if hnp_col is None:
                missing.append("hnp_work_status")
            if rt0_v_col is None:
                missing.append("planning_rt0_v_mps")
            if rt0_kappa_col is None:
                missing.append("planning_rt0_kappa")
            if rt0_dkappa_col is None:
                missing.append("planning_rt0_dkappa")
            if missing:
                print(f"[WARN] skip {csv_path}, missing columns: {', '.join(missing)}", file=sys.stderr)
                continue

            for row in reader:
                if _to_float(row.get(hnp_col, "nan")) != auto_hnp_status:
                    continue
                if traj_size_col is not None and _to_float(row.get(traj_size_col, "0"), 0.0) <= 0.0:
                    continue
                speed_kph = abs(_to_float(row.get(rt0_v_col, "nan"))) * 3.6
                if speed_kph < min_speed_kph:
                    continue
                sample = Sample(
                    source=str(csv_path),
                    speed_kph=speed_kph,
                    kappa=_to_float(row.get(rt0_kappa_col, "nan")),
                    dkappa=_to_float(row.get(rt0_dkappa_col, "nan")),
                )
                if all(_is_finite(v) for v in [sample.speed_kph, sample.kappa, sample.dkappa]):
                    samples.append(sample)
    return samples


def _summarize(
    samples: Sequence[Sample],
    speed_bin_kph: float,
    min_count: int,
    pct: float,
    wheel_base: float,
    steering_ratio: float,
) -> List[SummaryRow]:
    grouped: Dict[int, List[Sample]] = {}
    for sample in samples:
        idx = int(math.floor(sample.speed_kph / speed_bin_kph))
        grouped.setdefault(idx, []).append(sample)

    rows: List[SummaryRow] = []
    for idx in sorted(grouped):
        group = grouped[idx]
        if len(group) < min_count:
            continue
        low = idx * speed_bin_kph
        high = (idx + 1) * speed_bin_kph
        rows.append(
            SummaryRow(
                speed_bin=f"[{low:.1f},{high:.1f})",
                speed_low_kph=low,
                speed_high_kph=high,
                count=len(group),
                envelope_abs_kappa=_percentile([abs(s.kappa) for s in group], pct),
                envelope_abs_dkappa=_percentile([abs(s.dkappa) for s in group], pct),
                envelope_abs_steering_wheel_deg=_percentile(
                    [abs(_steering_wheel_deg(s.kappa, s.speed_kph, wheel_base, steering_ratio)) for s in group],
                    pct,
                ),
                envelope_abs_steering_wheel_rate_degps=_percentile(
                    [
                        abs(_steering_wheel_rate_degps(s.kappa, s.dkappa, s.speed_kph, wheel_base, steering_ratio))
                        for s in group
                    ],
                    pct,
                ),
                envelope_abs_yawrate_degps=_percentile(
                    [abs(_yawrate_degps(s.kappa, s.speed_kph)) for s in group],
                    pct,
                ),
                envelope_abs_ay_mps2=_percentile(
                    [abs(_ay_mps2(s.kappa, s.speed_kph)) for s in group],
                    pct,
                ),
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


def _safe_ratio(value: float, envelope: float) -> float:
    if not _is_finite(value) or not _is_finite(envelope) or envelope <= 1e-12:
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


def _envelope_priority(sample: Sample, summary: Sequence[SummaryRow], wheel_base: float, steering_ratio: float) -> float:
    row = _summary_for_speed(summary, sample.speed_kph)
    if row is None:
        return 0.0
    steering = _steering_wheel_deg(sample.kappa, sample.speed_kph, wheel_base, steering_ratio)
    steering_rate = _steering_wheel_rate_degps(
        sample.kappa,
        sample.dkappa,
        sample.speed_kph,
        wheel_base,
        steering_ratio,
    )
    yawrate = _yawrate_degps(sample.kappa, sample.speed_kph)
    ay = _ay_mps2(sample.kappa, sample.speed_kph)
    return max(
        _safe_ratio(sample.kappa, row.envelope_abs_kappa),
        _safe_ratio(sample.dkappa, row.envelope_abs_dkappa),
        _safe_ratio(steering, row.envelope_abs_steering_wheel_deg),
        _safe_ratio(steering_rate, row.envelope_abs_steering_wheel_rate_degps),
        _safe_ratio(yawrate, row.envelope_abs_yawrate_degps),
        _safe_ratio(ay, row.envelope_abs_ay_mps2),
    )


def _sample_for_plot(
    samples: Sequence[Sample],
    summary: Sequence[SummaryRow],
    max_points: int,
    wheel_base: float,
    steering_ratio: float,
) -> List[Sample]:
    if max_points <= 0 or len(samples) <= max_points:
        return list(samples)

    # Same strategy as analyze_manual_steering.py: keep a sparse background,
    # then spend most plotted points near the current envelopes.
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
        priority = _envelope_priority(sample, summary, wheel_base, steering_ratio)
        tie_breaker = (idx * 2654435761 % 1000003) * 1e-12
        ranked.append((priority + tie_breaker, idx))
    ranked.sort(reverse=True)
    selected_indices.update(idx for _priority, idx in ranked[:remaining_count])
    return [samples[idx] for idx in sorted(selected_indices)]


def _draw_plot(
    samples: Sequence[Sample],
    csv_files: Sequence[Path],
    summary: Sequence[SummaryRow],
    speed_bin_kph: float,
    min_count: int,
    max_points: int,
    pct: float,
    wheel_base: float,
    steering_ratio: float,
    save_path: Optional[Path],
) -> None:
    try:
        import matplotlib.pyplot as plt
        import numpy as np
        from matplotlib.widgets import Button, CheckButtons, TextBox
    except Exception as exc:  # pragma: no cover
        raise RuntimeError(f"matplotlib import failed: {exc}") from exc

    fig, axes = plt.subplots(3, 2, figsize=(15, 11))
    fig.suptitle("Autonomous Planning RT0 Curvature Analysis", fontsize=14)

    source_paths = [str(path) for path in csv_files]
    sample_sources = {sample.source for sample in samples}
    source_labels = []
    used_labels: Dict[str, int] = {}
    for source in source_paths:
        label = Path(source).name
        used_labels[label] = used_labels.get(label, 0) + 1
        if used_labels[label] > 1:
            label = f"{label}#{used_labels[label]}"
        if source not in sample_sources:
            label = f"{label} (no valid samples)"
        wrapped = textwrap.wrap(label, width=34, break_long_words=False, break_on_hyphens=False) or [label]
        source_labels.append(
            f"{len(source_labels) + 1}. {wrapped[0]}"
            + "".join(f"\n   {part}" for part in wrapped[1:])
        )
    selected_sources = set(source_paths)
    all_speed_kph = [sample.speed_kph for sample in samples]
    default_speed_min_kph = math.floor(min(all_speed_kph)) if all_speed_kph else 0.0
    default_speed_max_kph = math.ceil(max(all_speed_kph)) if all_speed_kph else 0.0

    def active_samples(speed_min_kph: float, speed_max_kph: float) -> List[Sample]:
        return [
            sample
            for sample in samples
            if sample.source in selected_sources
            and speed_min_kph <= sample.speed_kph <= speed_max_kph
        ]

    def plot_arrays(plot_source_samples: Sequence[Sample], plot_summary: Sequence[SummaryRow]) -> Dict[str, List[float]]:
        plot_samples = _sample_for_plot(
            plot_source_samples,
            plot_summary,
            max_points,
            wheel_base,
            steering_ratio,
        )
        speeds = [s.speed_kph for s in plot_samples]
        kappas = [s.kappa for s in plot_samples]
        dkappas = [s.dkappa for s in plot_samples]
        steering = [_steering_wheel_deg(s.kappa, s.speed_kph, wheel_base, steering_ratio) for s in plot_samples]
        steering_rate = [
            _steering_wheel_rate_degps(s.kappa, s.dkappa, s.speed_kph, wheel_base, steering_ratio)
            for s in plot_samples
        ]
        yawrate = [_yawrate_degps(s.kappa, s.speed_kph) for s in plot_samples]
        ay = [_ay_mps2(s.kappa, s.speed_kph) for s in plot_samples]
        return {
            "speed": speeds,
            "kappa": kappas,
            "dkappa": dkappas,
            "steering": steering,
            "steering_rate": steering_rate,
            "yawrate": yawrate,
            "ay": ay,
            "abs_kappa": [abs(v) for v in kappas],
            "abs_dkappa": [abs(v) for v in dkappas],
            "abs_steering": [abs(v) for v in steering],
            "abs_yawrate": [abs(v) for v in yawrate],
        }

    plot_data = plot_arrays(samples, summary)
    current_summary = {"rows": list(summary), "percentile": pct}
    centers = [(r.speed_low_kph + r.speed_high_kph) * 0.5 for r in current_summary["rows"]]
    scatter_artists = []
    envelope_artists = []
    colorbar_specs = []
    colorbar_artists = []
    panel_states = []

    def set_panel_limits(ax, data: Dict[str, List[float]], y_key: str, env: Sequence[float]) -> None:
        xs = data["speed"]
        ys = data[y_key]
        if xs:
            x_min = min(xs)
            x_max = max(xs)
            x_pad = max(1.0, (x_max - x_min) * 0.04)
            ax.set_xlim(x_min - x_pad, x_max + x_pad)
        y_values = [v for v in list(ys) + list(env) + [-v for v in env] if _is_finite(v)]
        if y_values:
            y_min = min(y_values)
            y_max = max(y_values)
            y_pad = max(1.0 if "steering" in y_key else 1e-4, (y_max - y_min) * 0.08)
            ax.set_ylim(y_min - y_pad, y_max + y_pad)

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
            ann.set_text(f"{name}\nspeed: {xs[idx]:.1f} kph\n+{y_abs:.6g} {unit}\n-{y_abs:.6g} {unit}")
            ann.set_visible(True)
            fig.canvas.draw_idle()

        fig.canvas.mpl_connect("motion_notify_event", on_move)

    def draw_panel(ax, y_key, color_key, cmap, env, env_attr, title, ylabel, cbar_label, unit, name, envelope_color):
        sc = ax.scatter(plot_data["speed"], plot_data[y_key], c=plot_data[color_key], s=5, alpha=0.55, cmap=cmap)
        scatter_artists.append(sc)
        label = f"P{pct:g} envelope |{name}|"
        pos_line = ax.plot(centers, env, "-", color=envelope_color, linewidth=3.0, label=label, zorder=5)[0]
        neg_line = ax.plot(centers, [-v for v in env], "-", color=envelope_color, linewidth=3.0, label="_nolegend_", zorder=5)[0]
        envelope_artists.extend([pos_line, neg_line])
        hover_data: Dict[str, object] = {"xs": centers, "ys": env, "name": f"P{pct:g} {name}"}
        add_hover(ax, hover_data, unit)
        ax.set_title(title)
        ax.set_xlabel("speed [kph]")
        ax.set_ylabel(ylabel)
        ax.grid(True, alpha=0.3)
        ax.legend(loc="upper right")
        colorbar_specs.append((sc, ax, cbar_label))
        set_panel_limits(ax, plot_data, y_key, env)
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
                "ax": ax,
            }
        )

    draw_panel(axes[0][0], "kappa", "speed", "viridis", [r.envelope_abs_kappa for r in summary], "envelope_abs_kappa", "Planning rt=0 kappa vs rt=0 speed", "kappa [1/m]", "speed [kph]", "1/m", "kappa", "#00d4ff")
    draw_panel(axes[0][1], "dkappa", "speed", "viridis", [r.envelope_abs_dkappa for r in summary], "envelope_abs_dkappa", "Planning rt=0 dkappa vs rt=0 speed", "dkappa [1/m^2]", "speed [kph]", "1/m^2", "dkappa", "#ff8c00")
    draw_panel(axes[1][0], "steering", "abs_kappa", "plasma", [r.envelope_abs_steering_wheel_deg for r in summary], "envelope_abs_steering_wheel_deg", "Converted steering wheel angle vs rt=0 speed", "steering wheel angle [deg]", "abs kappa [1/m]", "deg", "steering angle", "#00cc66")
    draw_panel(axes[1][1], "steering_rate", "abs_dkappa", "magma", [r.envelope_abs_steering_wheel_rate_degps for r in summary], "envelope_abs_steering_wheel_rate_degps", "Converted steering wheel rate vs rt=0 speed", "steering wheel rate [deg/s]", "abs dkappa [1/m^2]", "deg/s", "steering rate", "#ff4fd8")
    draw_panel(axes[2][0], "yawrate", "abs_steering", "cividis", [r.envelope_abs_yawrate_degps for r in summary], "envelope_abs_yawrate_degps", "Converted yawrate vs rt=0 speed", "yawrate [deg/s]", "abs steering wheel angle [deg]", "deg/s", "yawrate", "#8a5cff")
    draw_panel(axes[2][1], "ay", "abs_yawrate", "coolwarm", [r.envelope_abs_ay_mps2 for r in summary], "envelope_abs_ay_mps2", "Converted lateral acceleration vs rt=0 speed", "ay = yawrate * v [m/s^2]", "abs yawrate [deg/s]", "m/s^2", "ay", "#ff3b30")

    show_source_selector = len(source_paths) > 1
    fig.tight_layout(rect=[0, 0.175, 0.76 if show_source_selector else 1, 0.96])
    speed_min_box_ax = fig.add_axes([0.18, 0.095, 0.10, 0.045])
    speed_max_box_ax = fig.add_axes([0.36, 0.095, 0.10, 0.045])
    pct_box_ax = fig.add_axes([0.18, 0.026, 0.11, 0.05])
    draw_button_ax = fig.add_axes([0.305, 0.026, 0.12, 0.05])
    scatter_button_ax = fig.add_axes([0.445, 0.026, 0.13, 0.05])
    envelope_button_ax = fig.add_axes([0.595, 0.026, 0.13, 0.05])
    colorbar_button_ax = fig.add_axes([0.745, 0.026, 0.13, 0.05])
    speed_min_box = TextBox(speed_min_box_ax, "Speed Min kph", initial=f"{default_speed_min_kph:g}")
    speed_max_box = TextBox(speed_max_box_ax, "Speed Max kph", initial=f"{default_speed_max_kph:g}")
    pct_box = TextBox(pct_box_ax, "Envelope Pct", initial=f"{pct:g}")
    draw_button = Button(draw_button_ax, "Draw Plot", color="#ff8c00", hovercolor="#ffb347")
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
        else:
            button.color = "#eeeeee"
            button.hovercolor = "#ffd6d6"
        button.ax.set_facecolor(button.color)

    set_button_style(scatter_button, True)
    set_button_style(envelope_button, True)
    set_button_style(colorbar_button, False)
    draw_button.ax.set_facecolor(draw_button.color)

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

    def redraw_plot(new_pct: float, speed_min_kph: float, speed_max_kph: float, reason: str) -> bool:
        nonlocal plot_data
        plot_source_samples = active_samples(speed_min_kph, speed_max_kph)
        if not plot_source_samples:
            print("[WARN] no samples selected by current CSV/speed range; keep current plot", file=sys.stderr)
            return False
        new_rows = _summarize(plot_source_samples, speed_bin_kph, min_count, new_pct, wheel_base, steering_ratio)
        if not new_rows:
            print("[WARN] no speed bins have enough samples for current selection", file=sys.stderr)
            return False
        current_summary["rows"] = list(new_rows)
        current_summary["percentile"] = new_pct
        plot_data = plot_arrays(plot_source_samples, new_rows)
        new_centers = [(r.speed_low_kph + r.speed_high_kph) * 0.5 for r in new_rows]
        new_label = f"P{new_pct:g}"
        for idx, state in enumerate(panel_states):
            env = [getattr(r, state["env_attr"]) for r in new_rows]
            y_key = state["y_key"]
            color_key = state["color_key"]
            sc = state["scatter"]
            offsets = np.column_stack((plot_data["speed"], plot_data[y_key])) if plot_data["speed"] else np.empty((0, 2))
            sc.set_offsets(offsets)
            color_values = np.asarray(plot_data[color_key], dtype=float)
            sc.set_array(color_values)
            if len(color_values):
                sc.set_clim(float(np.nanmin(color_values)), float(np.nanmax(color_values)))
            sc.set_visible(scatter_state["visible"])
            if idx < len(colorbar_artists):
                colorbar_artists[idx].update_normal(sc)

            state["pos_line"].set_data(new_centers, env)
            state["neg_line"].set_data(new_centers, [-v for v in env])
            state["pos_line"].set_label(f"{new_label} envelope |{state['name']}|")
            state["pos_line"].set_visible(envelope_state["visible"])
            state["neg_line"].set_visible(envelope_state["visible"])
            state["hover"]["xs"] = new_centers
            state["hover"]["ys"] = env
            state["hover"]["name"] = f"{new_label} {state['name']}"
            ax = state["ax"]
            set_panel_limits(ax, plot_data, y_key, env)
            ax.legend(loc="upper right")

        fig.suptitle(
            f"Autonomous Planning RT0 Curvature Analysis    CSV: {len(selected_sources)}/{len(source_paths)}    "
            f"speed: {speed_min_kph:g}-{speed_max_kph:g} kph    samples: {len(plot_source_samples)}",
            fontsize=14,
        )
        print(
            f"[INFO] redraw plot: {reason}, csv={len(selected_sources)}/{len(source_paths)}, "
            f"speed={speed_min_kph:g}-{speed_max_kph:g} kph, samples={len(plot_source_samples)}, {new_label}"
        )
        fig.canvas.draw_idle()
        return True

    def draw_plot(_event) -> None:
        draw_button.label.set_text("Drawing...")
        draw_button.color = "#ffcc66"
        draw_button.hovercolor = "#ffcc66"
        draw_button.ax.set_facecolor(draw_button.color)
        fig.canvas.draw_idle()
        fig.canvas.flush_events()
        try:
            try:
                new_pct = float(pct_box.text.strip())
                speed_min_kph = float(speed_min_box.text.strip())
                speed_max_kph = float(speed_max_box.text.strip())
            except ValueError:
                print("[WARN] invalid draw parameters; percentile and speed range must be numbers", file=sys.stderr)
                return
            if not 0.0 < new_pct <= 100.0:
                print("[WARN] envelope percentile must be in (0, 100]", file=sys.stderr)
                return
            if speed_min_kph > speed_max_kph:
                print("[WARN] invalid speed range; Speed Min must be <= Speed Max", file=sys.stderr)
                return
            redraw_plot(new_pct, speed_min_kph, speed_max_kph, "draw")
        finally:
            draw_button.label.set_text("Draw Plot")
            draw_button.color = "#ff8c00"
            draw_button.hovercolor = "#ffb347"
            draw_button.ax.set_facecolor(draw_button.color)
            fig.canvas.draw_idle()

    draw_button.on_clicked(draw_plot)
    pct_box.on_submit(draw_plot)
    speed_min_box.on_submit(draw_plot)
    speed_max_box.on_submit(draw_plot)

    if show_source_selector:
        source_ax = fig.add_axes([0.775, 0.16, 0.215, 0.74])
        source_ax.set_title("CSV files\n(click Draw Plot)", fontsize=11, pad=8)
        source_checks = CheckButtons(source_ax, source_labels, [True] * len(source_labels))
        for label_artist in source_checks.labels:
            label_artist.set_fontsize(9.5)
            label_artist.set_clip_on(False)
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
            source = source_paths[idx]
            if source_checks.get_status()[idx]:
                selected_sources.add(source)
            else:
                selected_sources.discard(source)
            fig.suptitle(
                f"Autonomous Planning RT0 Curvature Analysis    pending CSV: {len(selected_sources)}/{len(source_paths)}    "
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

    fig._speed_min_text_box = speed_min_box  # type: ignore[attr-defined]
    fig._speed_max_text_box = speed_max_box  # type: ignore[attr-defined]
    fig._percentile_text_box = pct_box  # type: ignore[attr-defined]
    fig._draw_button = draw_button  # type: ignore[attr-defined]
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
    parser.add_argument("--prefix", default="auto_planning_curvature", help="output file prefix")
    parser.add_argument("--speed-bin", type=float, default=1.0, help="speed bin size [kph]")
    parser.add_argument("--min-speed", type=float, default=2.0, help="ignore samples below this speed [kph]")
    parser.add_argument("--min-count", type=int, default=20, help="minimum samples required for one speed bin")
    parser.add_argument("--envelope-percentile", type=float, default=100.0, help="percentile used for symmetric envelope")
    parser.add_argument("--auto-hnp-status", type=float, default=3.0, help="hnp_work_status value for autonomous driving")
    parser.add_argument("--wheel-base", type=float, default=5.9, help="wheel base used to convert kappa to steering [m]")
    parser.add_argument("--steering-ratio", type=float, default=24.85, help="steering wheel / front wheel ratio")
    parser.add_argument("--max-plot-points", type=int, default=80000, help="max scatter points to draw; 0 means draw all samples")
    parser.add_argument("--no-plot", action="store_true", help="only write summary CSV, do not show plot")
    parser.add_argument("--save-plot", action="store_true", help="also save plot as PNG")
    return parser.parse_args()


def main() -> int:
    args = _parse_args()
    input_path = Path(args.csv)
    output_dir = Path(args.output_dir) if args.output_dir else _default_output_dir(input_path)

    if args.speed_bin <= 0.0:
        print("[ERROR] --speed-bin must be positive", file=sys.stderr)
        return 2
    if not 0.0 < args.envelope_percentile <= 100.0:
        print("[ERROR] --envelope-percentile must be in (0, 100]", file=sys.stderr)
        return 2
    if args.wheel_base <= 0.0:
        print("[ERROR] --wheel-base must be positive", file=sys.stderr)
        return 2
    if args.steering_ratio <= 0.0:
        print("[ERROR] --steering-ratio must be positive", file=sys.stderr)
        return 2

    try:
        csv_files = _discover_csv_files(input_path)
        if not csv_files:
            raise RuntimeError(f"no CSV files found under: {input_path}")
        samples = _load_samples(csv_files, args.min_speed, args.auto_hnp_status)
        if not samples:
            raise RuntimeError("no valid autonomous planning samples after filtering")
        summary = _summarize(
            samples,
            args.speed_bin,
            args.min_count,
            args.envelope_percentile,
            args.wheel_base,
            args.steering_ratio,
        )
        if not summary:
            raise RuntimeError("no speed bins have enough samples; reduce --min-count or --speed-bin")

        summary_path = output_dir / f"{args.prefix}_summary.csv"
        _write_summary(summary_path, summary)
        print(f"[INFO] csv files: {len(csv_files)}")
        print(f"[INFO] samples: {len(samples)}")
        print(f"[INFO] speed bins: {len(summary)}")
        print(f"[INFO] summary: {summary_path}")

        if not args.no_plot:
            _draw_plot(
                samples=samples,
                csv_files=csv_files,
                summary=summary,
                speed_bin_kph=args.speed_bin,
                min_count=args.min_count,
                max_points=args.max_plot_points,
                pct=args.envelope_percentile,
                wheel_base=args.wheel_base,
                steering_ratio=args.steering_ratio,
                save_path=output_dir / f"{args.prefix}_overview.png" if args.save_plot else None,
            )
    except Exception as exc:
        print(f"[ERROR] analysis failed: {exc}", file=sys.stderr)
        return 1
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
