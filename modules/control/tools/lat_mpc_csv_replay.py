#!/usr/bin/env python3
"""LatController CSV replay tool.

Features:
- Time-based playback with speed multiplier
- Pause / resume
- Previous / next frame stepping
- Slider seek
- Plot planning/reference/predicted trajectories frame-by-frame
- Plot error model MPC predicted trajectory vs cartesian MPC predicted trajectory
- Plot control sequences (error-model and cartesian)
- Plot MPC steer (blended), LatController command, and final command history
"""

from __future__ import annotations

import argparse
from bisect import bisect_left
import csv
import math
import sys
import time
from dataclasses import dataclass
from pathlib import Path
from typing import List, Tuple

try:
    import matplotlib.pyplot as plt
    from matplotlib.transforms import Bbox
    from matplotlib.widgets import Button, RectangleSelector, Slider
except Exception as exc:  # pragma: no cover
    print(f"[ERROR] matplotlib import failed: {exc}")
    print("Please install matplotlib first, e.g. `pip3 install matplotlib`.")
    sys.exit(1)

# Fixed color palette:
# - Cartesian MPC related curves: red
# - Error-model MPC related curves: purple
COLOR_PLANNING = "#7f7f7f"
COLOR_XY_REF = "#1f77b4"
COLOR_ERROR_REF = "#2ca25f"
COLOR_CARTESIAN = "#d62728"
COLOR_XY_PRED_ITER = "#ff7f0e"
COLOR_ERROR_MODEL = "#9467bd"
COLOR_ERROR2XY = "#8c564b"
COLOR_EGO = "#000000"
COLOR_E_Y = "#2ca02c"
COLOR_E_Y_RAW = "#1f77b4"
COLOR_E_THETA = "#ff7f0e"
COLOR_E_THETA_RAW = "#d62728"
COLOR_THETA_BIAS = "#2ca02c"
COLOR_THETA_BIAS_COMP = "#9467bd"
COLOR_SPEED = "#17becf"
COLOR_MPC_TOTAL = "#0072b2"
COLOR_STEER_REAL = "#bcbd22"
COLOR_STEER_YAWRATE = "#e377c2"
COLOR_STEER_HEADING = "#2ca25f"
COLOR_STEER_FROM_KAPPA = "#8c564b"
COLOR_HNP = "#7f7f7f"
COMPARE_LINESTYLE = "--"
COMPARE_MARKER = "s"
COMPARE_ALPHA = 0.85

STEER_DEG_PER_RAD = 57.3 * 24.8
RAD_PER_STEER_DEG = 1.0 / STEER_DEG_PER_RAD
DEFAULT_WHEEL_BASE_M = 5.0
DEFAULT_MPC_TS_S = 0.01
DEFAULT_STEERING_TAU_S = 0.2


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


def _row_steer_cmd_final_deg(row: dict[str, str]) -> float:
    """Read final published steering command if the CSV provides one."""
    for key in (
        "steer_cmd_final_deg",
        "control_steering_deg",
        "published_steering_deg",
        "post_steer_cmd_deg",
    ):
        value = _to_float(row.get(key, "nan"))
        if math.isfinite(value):
            return value

    wheel_cmd_rad = _to_float(row.get("wheel_cmd_rad", "nan"))
    if math.isfinite(wheel_cmd_rad):
        return wheel_cmd_rad * STEER_DEG_PER_RAD
    return float("nan")


def _load_final_steer_sidecar(
    csv_path: Path,
) -> Tuple[List[Tuple[float, float]], List[float]]:
    sidecar_path = csv_path.with_name("control_final_log.csv")
    if not sidecar_path.exists():
        return [], []

    timed_samples: List[Tuple[float, float]] = []
    final_cmd_deg: List[float] = []
    with sidecar_path.open("r", newline="") as f:
        reader = csv.DictReader(f)
        for row in reader:
            steer_cmd_deg = _row_steer_cmd_final_deg(row)
            final_cmd_deg.append(steer_cmd_deg)
            wall_time_s = _to_float(
                row.get("wall_time_s", row.get("timestamp", "nan"))
            )
            if math.isfinite(wall_time_s) and math.isfinite(steer_cmd_deg):
                timed_samples.append((wall_time_s, steer_cmd_deg))
    timed_samples.sort(key=lambda sample: sample[0])
    return timed_samples, final_cmd_deg


def _match_final_steer_deg(
    timed_samples: List[Tuple[float, float]],
    timestamps: List[float],
    fallback_values: List[float],
    wall_time_s: float,
    row_idx: int,
) -> float:
    """Match final steering by timestamp; use row index only for legacy logs."""
    if timed_samples and math.isfinite(wall_time_s):
        idx = bisect_left(timestamps, wall_time_s)
        candidates = []
        if idx < len(timed_samples):
            candidates.append(timed_samples[idx])
        if idx > 0:
            candidates.append(timed_samples[idx - 1])
        if candidates:
            matched_time_s, matched_steer_deg = min(
                candidates, key=lambda sample: abs(sample[0] - wall_time_s)
            )
            if abs(matched_time_s - wall_time_s) <= 0.05:
                return matched_steer_deg
            return float("nan")

    if row_idx < len(fallback_values):
        return fallback_values[row_idx]
    return float("nan")


def _parse_points(cell: str) -> List[Tuple[float, float]]:
    """Parse point list from format: x|y|...;x|y|..."""
    if not cell:
        return []
    points: List[Tuple[float, float]] = []
    for token in cell.split(";"):
        token = token.strip()
        if not token:
            continue
        parts = token.split("|")
        if len(parts) < 2:
            continue
        x = _to_float(parts[0])
        y = _to_float(parts[1])
        if math.isnan(x) or math.isnan(y):
            continue
        points.append((x, y))
    return points


def _parse_series(cell: str) -> List[float]:
    """Parse scalar list from format: v1;v2;v3"""
    if not cell:
        return []
    out: List[float] = []
    for token in cell.split(";"):
        token = token.strip()
        if not token:
            continue
        v = _to_float(token)
        if not math.isnan(v):
            out.append(v)
    return out


def _normalize_angle(angle: float) -> float:
    return math.atan2(math.sin(angle), math.cos(angle))


def _parse_xy_ref_states(
    cell: str,
) -> List[Tuple[float, float, float, float, float, float]]:
    """Parse xy_ref trajectory from format: x|y|theta|kappa|v|relative_time;..."""
    if not cell:
        return []
    states: List[Tuple[float, float, float, float, float, float]] = []
    for token in cell.split(";"):
        token = token.strip()
        if not token:
            continue
        parts = token.split("|")
        if len(parts) < 2:
            continue
        x = _to_float(parts[0])
        y = _to_float(parts[1])
        if not (math.isfinite(x) and math.isfinite(y)):
            continue
        theta = _to_float(parts[2], float("nan")) if len(parts) > 2 else float("nan")
        kappa = _to_float(parts[3], float("nan")) if len(parts) > 3 else float("nan")
        v = _to_float(parts[4], float("nan")) if len(parts) > 4 else float("nan")
        rel_t = _to_float(parts[5], float("nan")) if len(parts) > 5 else float("nan")
        states.append((x, y, theta, kappa, v, rel_t))
    return states


def _estimate_wheel_base_m(
    xy_ref_states: List[Tuple[float, float, float, float, float, float]],
    cart_u_ref_seq_deg: List[float],
) -> float:
    if not xy_ref_states or not cart_u_ref_seq_deg:
        return DEFAULT_WHEEL_BASE_M

    wb_candidates: List[float] = []
    n = min(len(xy_ref_states), len(cart_u_ref_seq_deg))
    for i in range(n):
        kappa = xy_ref_states[i][3]
        if not math.isfinite(kappa) or abs(kappa) < 1e-5:
            continue
        delta_ref_rad = cart_u_ref_seq_deg[i] * RAD_PER_STEER_DEG
        wb = math.tan(delta_ref_rad) / kappa
        wb_abs = abs(wb)
        if math.isfinite(wb_abs) and 1.0 <= wb_abs <= 20.0:
            wb_candidates.append(wb_abs)

    if not wb_candidates:
        return DEFAULT_WHEEL_BASE_M
    wb_candidates.sort()
    return wb_candidates[len(wb_candidates) // 2]


def _kappa_to_steer_deg(kappa: float, wheel_base_m: float) -> float:
    if not math.isfinite(kappa) or not math.isfinite(wheel_base_m) or wheel_base_m <= 0.0:
        return float("nan")
    return math.atan(wheel_base_m * kappa) * STEER_DEG_PER_RAD


def _rollout_xy_pred_iter(
    xy_ref_states: List[Tuple[float, float, float, float, float, float]],
    cart_ctrl_seq_deg: List[float],
    cart_u_ref_seq_deg: List[float],
    mpc_ts_s: float,
    steer_real_deg: float,
    steering_tau_s: float,
) -> List[Tuple[float, float]]:
    if not xy_ref_states:
        return []

    # Keep iterative rollout in the same local frame convention as non-UTM
    # Cartesian MPC debug output: initial state starts at (0, 0, 0).
    x = 0.0
    y = 0.0
    phi = 0.0

    wheel_base_m = _estimate_wheel_base_m(xy_ref_states, cart_u_ref_seq_deg)
    if math.isfinite(steering_tau_s) and steering_tau_s > 1e-4:
        steering_tau = steering_tau_s
    else:
        steering_tau = DEFAULT_STEERING_TAU_S

    if math.isfinite(steer_real_deg):
        delta_rad = steer_real_deg * RAD_PER_STEER_DEG
    elif cart_u_ref_seq_deg:
        delta_rad = cart_u_ref_seq_deg[0] * RAD_PER_STEER_DEG
    else:
        delta_rad = 0.0
    v_state = xy_ref_states[0][4] if math.isfinite(xy_ref_states[0][4]) else 0.0

    points: List[Tuple[float, float]] = [(x, y)]
    if not cart_ctrl_seq_deg:
        return points

    step_count = min(len(cart_ctrl_seq_deg), max(0, len(xy_ref_states) - 1))
    for i in range(step_count):
        v_ref = xy_ref_states[i][4]
        if not math.isfinite(v_ref):
            v_ref = 0.0
        phi_ref = xy_ref_states[i][2] if math.isfinite(xy_ref_states[i][2]) else 0.0

        # Align rollout step with controller's MPC integration step.
        if math.isfinite(mpc_ts_s) and mpc_ts_s > 1e-4:
            dt = mpc_ts_s
        else:
            t0 = xy_ref_states[i][5]
            t1 = xy_ref_states[i + 1][5]
            dt = t1 - t0 if math.isfinite(t0) and math.isfinite(t1) else float("nan")
            if not math.isfinite(dt) or dt <= 1e-4:
                dt = DEFAULT_MPC_TS_S

        if i + 1 < len(xy_ref_states):
            v_ref_next = xy_ref_states[i + 1][4]
            if not math.isfinite(v_ref_next):
                v_ref_next = v_ref
            a_ref = (v_ref_next - v_ref) / dt if dt > 1e-4 else 0.0
        else:
            a_ref = 0.0

        if i < len(cart_u_ref_seq_deg):
            delta_ref = cart_u_ref_seq_deg[i] * RAD_PER_STEER_DEG
        else:
            kappa_ref = xy_ref_states[i][3] if math.isfinite(xy_ref_states[i][3]) else 0.0
            delta_ref = math.atan(wheel_base_m * kappa_ref)

        cos_delta_ref = math.cos(delta_ref)
        cos_delta_ref_sq = max(1e-6, cos_delta_ref * cos_delta_ref)
        sec_delta_ref_sq = 1.0 / cos_delta_ref_sq

        u_cmd_rad = cart_ctrl_seq_deg[i] * RAD_PER_STEER_DEG
        x += (
            dt * math.cos(phi_ref) * v_state
            + (-dt * v_ref * math.sin(phi_ref)) * phi
            + dt * v_ref * math.sin(phi_ref) * phi_ref
        )
        y += (
            dt * math.sin(phi_ref) * v_state
            + (dt * v_ref * math.cos(phi_ref)) * phi
            - dt * v_ref * math.cos(phi_ref) * phi_ref
        )
        v_curr = v_state
        v_state += dt * a_ref
        phi += (
            dt * math.tan(delta_ref) / wheel_base_m * v_curr
            + dt * v_ref * sec_delta_ref_sq / wheel_base_m * delta_rad
            - dt * v_ref * sec_delta_ref_sq / wheel_base_m * delta_ref
        )
        phi = _normalize_angle(phi)
        delta_rad += (u_cmd_rad - delta_rad) * dt / steering_tau
        points.append((x, y))

    return points


@dataclass
class FrameData:
    frame_id: int
    hnp_status: int
    wall_time_s: float
    e_y: float
    e_y_raw: float
    e_theta_deg: float
    e_theta_raw_deg: float
    theta_bias_deg: float
    theta_bias_comp_deg: float
    speed_mps: float
    solve_status: int
    iteration_num: float
    ego_x: float
    ego_y: float
    ego_heading: float

    planning_xy: List[Tuple[float, float]]
    xy_ref_xy: List[Tuple[float, float]]
    error_ref_xy: List[Tuple[float, float]]
    xy_pred_xy: List[Tuple[float, float]]
    xy_pred_iter_xy: List[Tuple[float, float]]
    error_pred_xy: List[Tuple[float, float]]
    error2xy_pred_xy: List[Tuple[float, float]]
    arc_len_xy_ref_m: float
    arc_len_xy_pred_m: float
    arc_len_error2xy_pred_m: float

    mpc_steer_blended_deg: float
    lat_controller_cmd_before_postprocess_deg: float
    steer_cmd_error_deg: float
    steer_cmd_cartesian_deg: float
    steer_yawrate_cmd_deg: float
    mpc_steer_angle_deg: float
    steer_cmd_final_deg: float
    steer_real_deg: float
    steer_heading_error_deg: float
    current_kappa: float
    steer_from_kappa_deg: float

    error_ctrl_seq_deg: List[float]
    cart_ctrl_seq_deg: List[float]
    cart_u_ref_seq_deg: List[float]


class CsvReplayApp:
    def __init__(
        self,
        csv_path: Path,
        fallback_dt: float,
        init_speed: float,
        csv_path_b: Path | None = None,
    ) -> None:
        self.csv_path = csv_path
        self.csv_path_b = csv_path_b
        self.fallback_dt = max(fallback_dt, 1e-3)
        self.play_speed = max(init_speed, 0.1)

        self.frames = self._load_frames(csv_path)
        if not self.frames:
            raise RuntimeError(f"No valid frames in {csv_path}")

        self.time_s = self._build_time_axis(self.frames, self.fallback_dt)
        self.map_xlim, self.map_ylim = self._compute_fixed_map_limits(self.frames)
        self.n = len(self.frames)
        self.idx = 0
        self.frames_b = self._load_frames(csv_path_b) if csv_path_b is not None else []
        self.time_s_b = (
            self._build_time_axis(self.frames_b, self.fallback_dt)
            if self.frames_b
            else []
        )
        self.compare_available = bool(self.frames_b)
        self.compare_mode = False
        self.compare_frame_offset = 0
        if self.compare_available:
            map_xlim_b, map_ylim_b = self._compute_fixed_map_limits(self.frames_b)
            self.map_xlim = (
                min(self.map_xlim[0], map_xlim_b[0]),
                max(self.map_xlim[1], map_xlim_b[1]),
            )
            self.map_ylim = (
                min(self.map_ylim[0], map_ylim_b[0]),
                max(self.map_ylim[1], map_ylim_b[1]),
            )
            self.compare_frame_offset = self._estimate_compare_frame_offset(
                self.frames, self.frames_b
            )

        self.playing = False
        self.hold_direction = 0  # -1: hold prev, +1: hold next
        self.hold_source = None  # "mouse" | "key" | None
        self.prev_next_press_ax = None
        self.prev_next_press_time = None
        self.key_prev_next_press_dir = 0
        self.key_prev_next_press_time = None
        self.prev_next_hold_threshold_s = 0.5
        self.last_tick_wall: float | None = None
        self.playhead_sim_time = self.time_s[0]
        self.updating_slider = False
        self.layer_visible = {
            "planning": True,
            "xy_ref": True,
            "error_ref": True,
            "xy_pred": True,
            "xy_pred_iter": True,
            "error_pred": True,
            "error2xy_pred": True,
            "ego": True,
        }
        self.map_layer_labels = [
            "planning",
            "xy_ref",
            "error_ref",
            "xy_pred",
            "xy_pred_iter",
            "error_pred",
            "error2xy_pred",
            "ego",
        ]
        self.map_legend = None
        self.map_user_zoomed = False
        self.map_equal_aspect = True
        self.map_current_free_xlim = None
        self.map_legend_loc = "upper right"
        self.map_width_scale = 2.0 / 3.0
        self.panel_divider_gap = 0.012
        self.right_panel_gap = 0.030
        self.left_controls_base_x0 = 0.06
        self.left_controls_base_x1 = 0.59
        self.panel_divider_x = 0.60
        self.right_line_visible = {
            "ctrl": {
                "e_y": True,
                "e_y_raw": True,
                "error_ctrl_seq_deg": True,
                "cartesian_ctrl_seq_deg": True,
                "cartesian_u_ref_seq_deg": True,
            },
            "err": {
                "e_theta_deg": True,
                "e_theta_raw_deg": True,
                "theta_bias_deg": False,
                "theta_bias_comp_deg": True,
            },
            "steer": {
                "steer_cmd_error_deg": False,
                "steer_cmd_cartesian_deg": False,
                "steer_yawrate_cmd_deg": True,
                "mpc_steer_angle_deg": True,
                "lat_controller_cmd_before_postprocess_deg": False,
                "steer_cmd_final_deg": True,
                "steer_real_deg": False,
                "steer_heading_error_deg": True,
                "steer_from_kappa_deg": True,
            },
            "speed": {
                "speed_mps": True,
                "HNPStatus": True,
            },
        }
        self.legend_pick_map = {}
        self.right_zoom_limits = {
            "ctrl": None,
            "err": None,
            "steer": None,
            "speed": None,
        }
        self.axis_zoom_keys = {}
        self.rect_selectors = []
        self.pan_active = False
        self.pan_ax = None
        self.pan_last_xy = (None, None)
        self.left_press_xy = (None, None)
        self.left_mouse_down = False
        self.pending_legend_pick = None
        self.suppress_pick_until = 0.0
        self.max_map_points = 800
        self.max_hist_points = 1500
        self.seq_view_mode = False
        self.map_axes_target_pos = None
        self.right_positions_default = {}
        self.right_positions_compact = {}
        self.speed_buttons = {}
        self.map_points_visible = False
        self.map_marker_sizes = {}
        self.compare_button = None
        self.aspect_button = None
        self.right_hover_x = None
        self.right_hover_source_key = None
        self.right_hover_vlines = {}
        self.right_hover_texts = {}

        self._build_figure()
        self._update_all()

        self.timer = self.fig.canvas.new_timer(interval=30)
        self.timer.add_callback(self._on_timer)
        self.timer.start()

    @staticmethod
    def _build_time_axis(frames: List[FrameData], fallback_dt: float) -> List[float]:
        out: List[float] = []
        finite_times = [
            fr.wall_time_s for fr in frames if math.isfinite(fr.wall_time_s)
        ]
        absolute_time_mode = False
        if finite_times:
            finite_times_sorted = sorted(finite_times)
            median_time = finite_times_sorted[len(finite_times_sorted) // 2]
            absolute_time_mode = median_time > 1e6

        t_prev: float | None = None
        t_acc = 0.0
        for fr in frames:
            t = fr.wall_time_s
            if absolute_time_mode:
                # Some logs write an initial placeholder 0 before real Unix timestamps.
                # Treat those placeholders as invalid so the time axis stays relative.
                t_valid = math.isfinite(t) and t > 1e6
            else:
                t_valid = math.isfinite(t)

            if t_prev is None:
                t_acc = 0.0
                if t_valid:
                    t_prev = t
            elif not t_valid or t <= t_prev:
                t_acc += fallback_dt
            else:
                t_acc += (t - t_prev)
                t_prev = t
            out.append(t_acc)
        return out

    @staticmethod
    def _load_frames(path: Path) -> List[FrameData]:
        frames: List[FrameData] = []
        final_steer_timed, final_steer_fallback = _load_final_steer_sidecar(path)
        final_steer_timestamps = [sample[0] for sample in final_steer_timed]
        with path.open("r", newline="") as f:
            reader = csv.DictReader(f)
            for row_idx, row in enumerate(reader):
                steer_cmd_final_deg = _row_steer_cmd_final_deg(row)
                wall_time_s = _to_float(
                    row.get("wall_time_s", row.get("timestamp", "nan"))
                )
                if not math.isfinite(steer_cmd_final_deg):
                    steer_cmd_final_deg = _match_final_steer_deg(
                        final_steer_timed,
                        final_steer_timestamps,
                        final_steer_fallback,
                        wall_time_s,
                        row_idx,
                    )
                xy_ref_cell = row.get("xy_ref_traj_xy", "")
                xy_ref_states = _parse_xy_ref_states(xy_ref_cell)
                cart_ctrl_seq_deg = _parse_series(row.get("cartesian_ctrl_seq_deg", ""))
                cart_u_ref_seq_deg = _parse_series(row.get("cartesian_u_ref_seq_deg", ""))
                mpc_ts_s = _to_float(row.get("mpc_ts_s", "nan"))
                steer_real_deg = _to_float(row.get("delta_real(deg)", "nan"))
                steering_tau_s = _to_float(
                    row.get("steering_tau_s", row.get("steering_tau", "nan"))
                )
                wheel_base_m = _estimate_wheel_base_m(xy_ref_states, cart_u_ref_seq_deg)
                current_kappa = _to_float(row.get("kappa", "nan"))
                xy_pred_iter_xy = _rollout_xy_pred_iter(
                    xy_ref_states,
                    cart_ctrl_seq_deg,
                    cart_u_ref_seq_deg,
                    mpc_ts_s,
                    steer_real_deg,
                    steering_tau_s,
                )

                frames.append(
                    FrameData(
                        frame_id=_to_int(row.get("frame_id", ""), row_idx),
                        hnp_status=_to_int(
                            row.get("HNPStatus", row.get("hnp_work_status", "")),
                            -1,
                        ),
                        wall_time_s=wall_time_s,
                        e_y=_to_float(row.get("e_y(m)", "nan")),
                        e_y_raw=_to_float(row.get("e_y_raw(m)", row.get("e_y(m)", "nan"))),
                        e_theta_deg=_to_float(row.get("e_theta(deg)", "nan")),
                        e_theta_raw_deg=_to_float(
                            row.get(
                                "e_theta_raw(deg)",
                                row.get("e_theta_before(deg)", row.get("e_theta(deg)", "nan")),
                            )
                        ),
                        theta_bias_deg=_to_float(row.get("theta_bias(deg)", "nan")),
                        theta_bias_comp_deg=_to_float(
                            row.get("theta_bias_comp_deg", row.get("theta_bias(deg)", "nan"))
                        ),
                        speed_mps=_to_float(row.get("speed_mps", "nan")),
                        solve_status=_to_int(row.get("solve_status", ""), -999),
                        iteration_num=_to_float(row.get("mpc_iteration_number", "nan")),
                        ego_x=_to_float(row.get("ego_x_m", "nan"), 0.0),
                        ego_y=_to_float(row.get("ego_y_m", "nan"), 0.0),
                        ego_heading=_to_float(row.get("ego_heading_rad", "nan"), 0.0),
                        planning_xy=_parse_points(row.get("planning_traj_xy", "")),
                        xy_ref_xy=_parse_points(xy_ref_cell),
                        error_ref_xy=_parse_points(
                            row.get("error_ref_traj_xy", xy_ref_cell)
                        ),
                        xy_pred_xy=_parse_points(row.get("xy_pred_traj_xy", "")),
                        xy_pred_iter_xy=xy_pred_iter_xy,
                        error_pred_xy=_parse_points(row.get("error_pred_traj_xy", "")),
                        error2xy_pred_xy=_parse_points(
                            row.get("error2xy_pred_traj_xy", "")
                        ),
                        arc_len_xy_ref_m=_to_float(row.get("arc_len_xy_ref_m", "nan")),
                        arc_len_xy_pred_m=_to_float(row.get("arc_len_xy_pred_m", "nan")),
                        arc_len_error2xy_pred_m=_to_float(
                            row.get("arc_len_error2xy_pred_m", "nan")
                        ),
                        mpc_steer_blended_deg=_to_float(row.get("mpc_steer_blended_deg", "nan")),
                        lat_controller_cmd_before_postprocess_deg=_to_float(
                            row.get("delta_cmd(deg)", row.get("final_steer_cmd_deg", "nan"))
                        ),
                        steer_cmd_error_deg=_to_float(row.get("steer_cmd_error_deg", "nan")),
                        steer_cmd_cartesian_deg=_to_float(row.get("steer_cmd_cartesian_deg", "nan")),
                        steer_yawrate_cmd_deg=_to_float(
                            row.get("steer_yawrate_cmd_deg", "nan")
                        ),
                        mpc_steer_angle_deg=_to_float(
                            row.get("mpc_steer_angle(deg)", row.get("mpc_steer_blended_deg", "nan"))
                        ),
                        steer_cmd_final_deg=steer_cmd_final_deg,
                        steer_real_deg=_to_float(row.get("delta_real(deg)", "nan")),
                        steer_heading_error_deg=_to_float(
                            row.get("steer_heading_error_deg", "nan")
                        ),
                        current_kappa=current_kappa,
                        steer_from_kappa_deg=_kappa_to_steer_deg(current_kappa, wheel_base_m),
                        error_ctrl_seq_deg=_parse_series(row.get("error_ctrl_seq_deg", "")),
                        cart_ctrl_seq_deg=cart_ctrl_seq_deg,
                        cart_u_ref_seq_deg=cart_u_ref_seq_deg,
                    )
                )
        return frames

    @staticmethod
    def _compute_fixed_map_limits(frames: List[FrameData]) -> Tuple[Tuple[float, float], Tuple[float, float]]:
        """Compute fixed ego-view map limits from all frames in CSV."""
        all_x: List[float] = [0.0]
        all_y: List[float] = [0.0]

        for fr in frames:
            ex = fr.ego_x if not math.isnan(fr.ego_x) else 0.0
            ey = fr.ego_y if not math.isnan(fr.ego_y) else 0.0
            heading = fr.ego_heading if not math.isnan(fr.ego_heading) else 0.0
            sin_h = math.sin(heading)
            cos_h = math.cos(heading)

            def append_points(points: List[Tuple[float, float]]) -> None:
                for px, py in points:
                    dx = px - ex
                    dy = py - ey
                    x_local = sin_h * dx - cos_h * dy
                    y_local = cos_h * dx + sin_h * dy
                    all_x.append(x_local)
                    all_y.append(y_local)

            append_points(fr.planning_xy)
            append_points(fr.xy_ref_xy)
            append_points(fr.error_ref_xy)
            append_points(fr.xy_pred_xy)
            append_points(fr.xy_pred_iter_xy)
            append_points(fr.error_pred_xy)
            append_points(fr.error2xy_pred_xy)

        xmin, xmax = min(all_x), max(all_x)
        ymin, ymax = min(all_y), max(all_y)
        x_pad = max(3.0, (xmax - xmin) * 0.08)
        y_pad = max(3.0, (ymax - ymin) * 0.08)
        y_min = ymin - y_pad
        y_max = ymax + y_pad

        if y_min >= y_max - 1.0:
            y_min = y_max - 10.0

        return (xmin - x_pad, xmax + x_pad), (y_min, y_max)

    @staticmethod
    def _downsample_points(points: List[Tuple[float, float]], max_points: int) -> List[Tuple[float, float]]:
        if max_points <= 0 or len(points) <= max_points:
            return points
        step = max(1, len(points) // max_points)
        sampled = points[::step]
        if sampled and sampled[-1] != points[-1]:
            sampled.append(points[-1])
        return sampled

    @staticmethod
    def _padded_xlim_from_xs(xs: List[float]) -> Tuple[float, float] | None:
        finite_xs = [x for x in xs if math.isfinite(x)]
        if not finite_xs:
            return None
        xmin = min(finite_xs)
        xmax = max(finite_xs)
        span = xmax - xmin
        if span <= 1e-9:
            center = 0.5 * (xmin + xmax)
            span = 0.1
            xmin = center - 0.5 * span
            xmax = center + 0.5 * span
        pad = span * 0.2
        return xmin - pad, xmax + pad

    @staticmethod
    def _downsample_series(t: List[float], y: List[float], max_points: int) -> Tuple[List[float], List[float]]:
        n = min(len(t), len(y))
        if max_points <= 0 or n <= max_points:
            return t[:n], y[:n]
        step = max(1, n // max_points)
        t2 = t[:n:step]
        y2 = y[:n:step]
        if t2 and t2[-1] != t[n - 1]:
            t2.append(t[n - 1])
            y2.append(y[n - 1])
        return t2, y2

    @staticmethod
    def _frame_index_for_time(time_s: List[float], target_time: float) -> int:
        if not time_s:
            return 0
        idx = bisect_left(time_s, target_time)
        if idx <= 0:
            return 0
        if idx >= len(time_s):
            return len(time_s) - 1
        if abs(time_s[idx] - target_time) < abs(target_time - time_s[idx - 1]):
            return idx
        return idx - 1

    @staticmethod
    def _speed_correlation_score(xs: List[float], ys: List[float]) -> float | None:
        n = min(len(xs), len(ys))
        if n < 2:
            return None
        mean_x = sum(xs[:n]) / n
        mean_y = sum(ys[:n]) / n
        num = 0.0
        den_x = 0.0
        den_y = 0.0
        for i in range(n):
            dx = xs[i] - mean_x
            dy = ys[i] - mean_y
            num += dx * dy
            den_x += dx * dx
            den_y += dy * dy
        if den_x <= 1e-12 or den_y <= 1e-12:
            return None
        return num / math.sqrt(den_x * den_y)

    @classmethod
    def _estimate_compare_frame_offset(
        cls, frames_a: List[FrameData], frames_b: List[FrameData]
    ) -> int:
        if not frames_a or not frames_b:
            return 0

        speed_a = [fr.speed_mps if math.isfinite(fr.speed_mps) else 0.0 for fr in frames_a]
        speed_b = [fr.speed_mps if math.isfinite(fr.speed_mps) else 0.0 for fr in frames_b]
        n_a = len(speed_a)
        n_b = len(speed_b)
        max_lag = min(max(30, min(n_a, n_b) // 4), 2000)
        min_overlap = min(max(20, min(n_a, n_b) // 10), min(n_a, n_b))

        best_offset = 0
        best_score = float("-inf")
        for offset in range(-max_lag, max_lag + 1):
            start_a = max(0, -offset)
            end_a = min(n_a, n_b - offset)
            overlap = end_a - start_a
            if overlap < min_overlap:
                continue

            seg_a = speed_a[start_a:end_a]
            seg_b = speed_b[start_a + offset : end_a + offset]
            corr_speed = cls._speed_correlation_score(seg_a, seg_b)

            diff_a = [seg_a[i + 1] - seg_a[i] for i in range(len(seg_a) - 1)]
            diff_b = [seg_b[i + 1] - seg_b[i] for i in range(len(seg_b) - 1)]
            corr_diff = cls._speed_correlation_score(diff_a, diff_b)

            speed_scale = max(
                1.0,
                max(abs(v) for v in seg_a) if seg_a else 0.0,
                max(abs(v) for v in seg_b) if seg_b else 0.0,
            )
            mean_abs_err = sum(abs(a - b) for a, b in zip(seg_a, seg_b)) / overlap
            score = -(mean_abs_err / speed_scale) - 1e-4 * abs(offset)
            if corr_speed is not None:
                score += 2.0 * corr_speed
            if corr_diff is not None:
                score += 0.6 * corr_diff

            if score > best_score:
                best_score = score
                best_offset = offset
        return best_offset

    def _compare_frame_info(
        self,
    ) -> Tuple[FrameData | None, List[FrameData], List[float], int]:
        if not (self.compare_available and self.compare_mode and self.frames_b):
            return None, [], [], 0

        offset = self.compare_frame_offset
        start_a = max(0, -offset)
        start_b = max(0, offset)
        max_hist_len = min(len(self.frames) - start_a, len(self.frames_b) - start_b)
        if max_hist_len <= 0:
            return None, [], [], 0

        hist_end_a = min(self.idx, start_a + max_hist_len - 1)
        if hist_end_a < start_a:
            return None, [], [], 0

        hist_len = hist_end_a - start_a + 1
        frames_b_hist = self.frames_b[start_b : start_b + hist_len]
        time_hist = self.time_s[start_a : start_a + hist_len]
        idx_b = start_b + hist_len - 1
        return frames_b_hist[-1], frames_b_hist, time_hist, idx_b

    def _set_default_map_limits(self) -> None:
        """Set default map limits for the current aspect mode."""
        y_min, y_max = self.map_ylim
        y_span = max(1e-3, y_max - y_min)

        if self.map_axes_target_pos is not None:
            # Lock map drawing area to the original size/position.
            self.ax_map.set_position(self.map_axes_target_pos)
            pos = self.map_axes_target_pos
        else:
            pos = self.ax_map.get_position()

        if not self.map_equal_aspect:
            xlim = self.map_current_free_xlim or self.map_xlim
            self.ax_map.set_xlim(xlim[0], xlim[1])
            self.ax_map.set_ylim(y_min, y_max)
            return

        # Use real physical width/height ratio instead of normalized figure ratio.
        fig_w, fig_h = self.fig.get_size_inches()
        axes_w = max(1e-6, pos.width * fig_w)
        axes_h = max(1e-6, pos.height * fig_h)
        xy_ratio = axes_w / axes_h

        x_span = y_span * xy_ratio
        x_center = 0.5 * (self.map_xlim[0] + self.map_xlim[1])

        self.ax_map.set_xlim(x_center - 0.5 * x_span, x_center + 0.5 * x_span)
        self.ax_map.set_ylim(y_min, y_max)

    def _apply_map_aspect(self) -> None:
        if self.map_equal_aspect:
            self.ax_map.set_aspect("equal", adjustable="datalim")
        else:
            self.ax_map.set_aspect("auto", adjustable="box")

    def _build_figure(self) -> None:
        self.fig = plt.figure(figsize=(18, 12))
        gs = self.fig.add_gridspec(
            4,
            2,
            width_ratios=[1.85, 1.15],
            height_ratios=[1.0, 1.0, 1.0, 1.0],
            left=0.05,
            right=0.98,
            bottom=0.20,
            top=0.93,
            wspace=0.18,
            hspace=0.32,
        )

        self.ax_map = self.fig.add_subplot(gs[:, 0])
        map_pos = self.ax_map.get_position()
        self.map_axes_target_pos = Bbox.from_bounds(
            map_pos.x0,
            map_pos.y0,
            map_pos.width * self.map_width_scale,
            map_pos.height,
        ).frozen()
        self.ax_map.set_position(self.map_axes_target_pos)
        self.panel_divider_x = self.map_axes_target_pos.x1 + self.panel_divider_gap
        self.fig.add_artist(
            plt.Line2D(
                [self.panel_divider_x, self.panel_divider_x],
                [0.07, 0.93],
                transform=self.fig.transFigure,
                color="#7f7f7f",
                linewidth=1.2,
                alpha=0.9,
            )
        )
        self.ax_ctrl = self.fig.add_subplot(gs[0, 1])
        self.ax_err = self.fig.add_subplot(gs[1, 1])
        self.ax_steer = self.fig.add_subplot(gs[2, 1])
        self.ax_speed = self.fig.add_subplot(gs[3, 1])
        self.ax_speed_right = self.ax_speed.twinx()
        self.ax_ctrl.tick_params(labelbottom=False)
        self.ax_err.tick_params(labelbottom=False)
        self.ax_steer.tick_params(labelbottom=False)
        self.axis_zoom_keys = {
            self.ax_ctrl: "ctrl",
            self.ax_err: "err",
            self.ax_steer: "steer",
            self.ax_speed: "speed",
            self.ax_speed_right: "speed",
        }
        self._configure_right_panel_positions()
        x0 = self.right_positions_default["ctrl"].x0
        x1 = self.right_positions_default["ctrl"].x1
        top_y0 = self.right_positions_default["err"].y0
        top_y1 = self.right_positions_default["ctrl"].y1
        self.right_positions_compact = {
            "ctrl": [x0, top_y0, x1 - x0, top_y1 - top_y0],
            "steer": [
                self.right_positions_default["steer"].x0,
                self.right_positions_default["steer"].y0,
                self.right_positions_default["steer"].x1 - self.right_positions_default["steer"].x0,
                self.right_positions_default["steer"].y1 - self.right_positions_default["steer"].y0,
            ],
            "speed": [
                self.right_positions_default["speed"].x0,
                self.right_positions_default["speed"].y0,
                self.right_positions_default["speed"].x1 - self.right_positions_default["speed"].x0,
                self.right_positions_default["speed"].y1 - self.right_positions_default["speed"].y0,
            ],
        }

        self.ax_map.set_title("Trajectory Replay (Ego View)")
        self.ax_map.set_xlabel("lateral [m]")
        self.ax_map.set_ylabel("forward [m]")
        self.ax_map.grid(True)
        # Keep x/y scale identical while keeping map axes box size fixed.
        self._apply_map_aspect()
        self.ax_map.set_anchor("C")
        self._set_default_map_limits()

        (self.line_plan,) = self.ax_map.plot([], [], lw=1.2, color=COLOR_PLANNING, label="planning")
        (self.line_ref,) = self.ax_map.plot(
            [], [], lw=1.5, color=COLOR_XY_REF, marker="o", ms=5.6, mew=0.0, label="xy_ref"
        )
        (self.line_error_ref,) = self.ax_map.plot(
            [], [], lw=1.4, color=COLOR_ERROR_REF, marker="o", ms=5.6, mew=0.0, label="error_ref"
        )
        (self.line_xy_pred,) = self.ax_map.plot(
            [], [], lw=1.7, color=COLOR_CARTESIAN, marker="o", ms=5.6, mew=0.0, label="xy_pred"
        )
        (self.line_xy_pred_iter,) = self.ax_map.plot(
            [], [], lw=1.7, color=COLOR_XY_PRED_ITER, ls="--", marker="o", ms=5.6, mew=0.0, label="xy_pred_iter"
        )
        (self.line_err_pred,) = self.ax_map.plot(
            [], [], lw=1.7, color=COLOR_ERROR_MODEL, marker="o", ms=5.6, mew=0.0, label="error_pred"
        )
        (self.line_err2xy_pred,) = self.ax_map.plot(
            [], [], lw=1.8, color=COLOR_ERROR2XY, ls="--", marker="o", ms=5.6, mew=0.0, label="error2xy_pred"
        )
        (self.point_ego,) = self.ax_map.plot([], [], "o", color=COLOR_EGO, ms=5, label="ego")
        (self.line_heading,) = self.ax_map.plot([], [], "-", color=COLOR_EGO, lw=1.2)
        (self.line_plan_b,) = self.ax_map.plot(
            [], [], lw=1.2, ls=COMPARE_LINESTYLE, color=COLOR_PLANNING, alpha=COMPARE_ALPHA
        )
        (self.line_ref_b,) = self.ax_map.plot(
            [], [], lw=1.5, ls=COMPARE_LINESTYLE, color=COLOR_XY_REF, marker=COMPARE_MARKER,
            ms=4.8, mew=0.0, alpha=COMPARE_ALPHA
        )
        (self.line_error_ref_b,) = self.ax_map.plot(
            [], [], lw=1.4, ls=COMPARE_LINESTYLE, color=COLOR_ERROR_REF, marker=COMPARE_MARKER,
            ms=4.8, mew=0.0, alpha=COMPARE_ALPHA
        )
        (self.line_xy_pred_b,) = self.ax_map.plot(
            [], [], lw=1.7, ls=COMPARE_LINESTYLE, color=COLOR_CARTESIAN, marker=COMPARE_MARKER,
            ms=4.8, mew=0.0, alpha=COMPARE_ALPHA
        )
        (self.line_xy_pred_iter_b,) = self.ax_map.plot(
            [], [], lw=1.7, ls=":", color=COLOR_XY_PRED_ITER, marker=COMPARE_MARKER,
            ms=4.8, mew=0.0, alpha=COMPARE_ALPHA
        )
        (self.line_err_pred_b,) = self.ax_map.plot(
            [], [], lw=1.7, ls=COMPARE_LINESTYLE, color=COLOR_ERROR_MODEL, marker=COMPARE_MARKER,
            ms=4.8, mew=0.0, alpha=COMPARE_ALPHA
        )
        (self.line_err2xy_pred_b,) = self.ax_map.plot(
            [], [], lw=1.8, ls=":", color=COLOR_ERROR2XY, marker=COMPARE_MARKER,
            ms=4.8, mew=0.0, alpha=COMPARE_ALPHA
        )
        (self.point_ego_b,) = self.ax_map.plot([], [], COMPARE_MARKER, color=COLOR_EGO, ms=4, alpha=COMPARE_ALPHA)
        (self.line_heading_b,) = self.ax_map.plot(
            [], [], COMPARE_LINESTYLE, color=COLOR_EGO, lw=1.1, alpha=COMPARE_ALPHA
        )
        self.compare_map_artists = {
            self.line_plan_b,
            self.line_ref_b,
            self.line_error_ref_b,
            self.line_xy_pred_b,
            self.line_xy_pred_iter_b,
            self.line_err_pred_b,
            self.line_err2xy_pred_b,
            self.point_ego_b,
            self.line_heading_b,
        }
        self.layer_artists = {
            "planning": [self.line_plan, self.line_plan_b],
            "xy_ref": [self.line_ref, self.line_ref_b],
            "error_ref": [self.line_error_ref, self.line_error_ref_b],
            "xy_pred": [self.line_xy_pred, self.line_xy_pred_b],
            "xy_pred_iter": [self.line_xy_pred_iter, self.line_xy_pred_iter_b],
            "error_pred": [self.line_err_pred, self.line_err_pred_b],
            "error2xy_pred": [self.line_err2xy_pred, self.line_err2xy_pred_b],
            "ego": [self.point_ego, self.line_heading, self.point_ego_b, self.line_heading_b],
        }
        self.map_marker_sizes = {
            self.line_ref: 5.6,
            self.line_error_ref: 5.6,
            self.line_xy_pred: 5.6,
            self.line_xy_pred_iter: 5.6,
            self.line_err_pred: 5.6,
            self.line_err2xy_pred: 5.6,
            self.line_ref_b: 4.8,
            self.line_error_ref_b: 4.8,
            self.line_xy_pred_b: 4.8,
            self.line_xy_pred_iter_b: 4.8,
            self.line_err_pred_b: 4.8,
            self.line_err2xy_pred_b: 4.8,
        }
        self._apply_map_marker_visibility()
        self._apply_layer_visibility()
        self._refresh_map_legend()

        self.info_text = self.fig.text(0.02, 0.975, "", fontsize=10, va="top", ha="left")

        # Playback controls are intentionally kept on the left side of divider.
        ax_slider = plt.axes(self._scale_left_control_rect(0.06, 0.028, 0.53, 0.026))
        self.slider = Slider(ax_slider, "frame", 0, self.n - 1, valinit=0, valstep=1)
        self.slider.on_changed(self._on_slider)

        self.btn_prev = Button(plt.axes(self._scale_left_control_rect(0.065, 0.075, 0.055, 0.035)), "Prev")
        self.btn_play = Button(plt.axes(self._scale_left_control_rect(0.125, 0.075, 0.070, 0.035)), "Play")
        self.btn_next = Button(plt.axes(self._scale_left_control_rect(0.200, 0.075, 0.055, 0.035)), "Next")
        self.btn_s05 = Button(plt.axes(self._scale_left_control_rect(0.290, 0.075, 0.032, 0.035)), "x0.5")
        self.btn_s1 = Button(plt.axes(self._scale_left_control_rect(0.326, 0.075, 0.032, 0.035)), "x1")
        self.btn_s2 = Button(plt.axes(self._scale_left_control_rect(0.362, 0.075, 0.032, 0.035)), "x2")
        self.btn_s4 = Button(plt.axes(self._scale_left_control_rect(0.398, 0.075, 0.032, 0.035)), "x4")
        self.btn_fig2 = Button(
            plt.axes(self._scale_left_control_rect(0.434, 0.075, 0.088, 0.035)),
            "ControlSeqView Off",
        )
        self.btn_points = Button(
            plt.axes(self._scale_left_control_rect(0.526, 0.075, 0.028, 0.035)),
            "Pts On",
        )
        self.aspect_button = Button(
            plt.axes(self._scale_left_control_rect(0.558, 0.075, 0.032, 0.035)),
            "XY Eq",
        )
        self.btn_fig2.label.set_fontsize(self.btn_fig2.label.get_fontsize() * (2.0 / 3.0))
        self.btn_points.label.set_fontsize(self.btn_points.label.get_fontsize() * (2.0 / 3.0))
        self.aspect_button.label.set_fontsize(self.aspect_button.label.get_fontsize() * (2.0 / 3.0))
        self.compare_button = Button(plt.axes([0.886, 0.945, 0.090, 0.030]), "Compare A")

        self.btn_play.on_clicked(lambda _e: self.toggle_play())
        self.btn_s05.on_clicked(lambda _e: self.set_speed(0.5))
        self.btn_s1.on_clicked(lambda _e: self.set_speed(1.0))
        self.btn_s2.on_clicked(lambda _e: self.set_speed(2.0))
        self.btn_s4.on_clicked(lambda _e: self.set_speed(4.0))
        self.btn_fig2.on_clicked(lambda _e: self.toggle_right_plot_mode())
        self.btn_points.on_clicked(lambda _e: self.toggle_map_points())
        self.aspect_button.on_clicked(lambda _e: self.toggle_map_aspect())
        self.compare_button.on_clicked(lambda _e: self.toggle_compare_mode())
        self.speed_buttons = {
            0.5: self.btn_s05,
            1.0: self.btn_s1,
            2.0: self.btn_s2,
            4.0: self.btn_s4,
        }
        self._update_speed_button_style()
        self._update_points_button_style()
        self._update_aspect_button_style()
        self._update_compare_button_style()

        self.map_rect_selector = RectangleSelector(
            self.ax_map,
            self._on_map_rect_zoom,
            useblit=True,
            button=[1],
            minspanx=1e-9,
            minspany=1e-9,
            spancoords="data",
            interactive=False,
        )
        self.rect_selectors.append(self.map_rect_selector)

        for ax, key in self.axis_zoom_keys.items():
            selector = RectangleSelector(
                ax,
                lambda eclick, erelease, _ax=ax, _key=key: self._on_axis_rect_zoom(
                    eclick, erelease, _ax, _key
                ),
                useblit=True,
                button=[1],
                minspanx=0.5,
                minspany=0.5,
                spancoords="data",
                interactive=False,
            )
            self.rect_selectors.append(selector)
        for selector in self.rect_selectors:
            selector.set_active(True)

        self.fig.canvas.mpl_connect("key_press_event", self._on_key)
        self.fig.canvas.mpl_connect("key_release_event", self._on_key_release)
        self.fig.canvas.mpl_connect("scroll_event", self._on_scroll_zoom)
        self.fig.canvas.mpl_connect("pick_event", self._on_legend_pick)
        self.fig.canvas.mpl_connect("button_press_event", self._on_mouse_press)
        self.fig.canvas.mpl_connect("button_release_event", self._on_mouse_release)
        self.fig.canvas.mpl_connect("motion_notify_event", self._on_mouse_move)
        self._install_toolbar_home_hook()
        self._apply_right_panel_layout()

    def _scale_left_control_rect(
        self, x0: float, y0: float, width: float, height: float
    ) -> List[float]:
        target_x1 = self.panel_divider_x - 0.01
        base_span = self.left_controls_base_x1 - self.left_controls_base_x0
        target_span = max(1e-3, target_x1 - self.left_controls_base_x0)
        scale = target_span / base_span
        return [
            self.left_controls_base_x0 + (x0 - self.left_controls_base_x0) * scale,
            y0,
            width * scale,
            height,
        ]

    def _configure_right_panel_positions(self) -> None:
        # Use an explicit right-panel layout so the available vertical space is
        # filled more effectively and does not leave a large gap below.
        x0 = self.panel_divider_x + self.right_panel_gap
        width = max(0.10, 0.98 - x0)
        top = 0.950
        bottom = 0.055
        gap = 0.03
        height = (top - bottom - 3 * gap) / 4.0

        positions = {
            "ctrl": [x0, bottom + 3 * (height + gap), width, height],
            "err": [x0, bottom + 2 * (height + gap), width, height],
            "steer": [x0, bottom + 1 * (height + gap), width, height],
            "speed": [x0, bottom, width, height],
        }
        self.right_positions_default = {
            key: Bbox.from_bounds(*pos).frozen() for key, pos in positions.items()
        }
        self.ax_ctrl.set_position(self.right_positions_default["ctrl"])
        self.ax_err.set_position(self.right_positions_default["err"])
        self.ax_steer.set_position(self.right_positions_default["steer"])
        self.ax_speed.set_position(self.right_positions_default["speed"])

    def _on_slider(self, value: float) -> None:
        if self.updating_slider:
            return
        self._set_frame(int(value), keep_play_state=True)

    def _on_key(self, event) -> None:
        if event.key == " ":
            self.toggle_play()
        elif event.key == "left":
            self._on_prev_next_key_press(-1)
        elif event.key == "right":
            self._on_prev_next_key_press(1)
        elif event.key in ["up", "+", "="]:
            self.set_speed(self.play_speed * 2.0)
        elif event.key in ["down", "-"]:
            self.set_speed(self.play_speed * 0.5)
        elif event.key in ["1", "2", "3", "4", "5", "6"]:
            idx = int(event.key) - 1
            if 0 <= idx < len(self.map_layer_labels):
                self._on_layer_toggle(self.map_layer_labels[idx])
        elif event.key in ["r", "R"]:
            self._reset_map_view()
        elif event.key in ["m", "M"]:
            self.toggle_right_plot_mode()
        elif event.key in ["a", "A"]:
            self.toggle_map_aspect()
        elif event.key in ["c", "C"]:
            self.toggle_compare_mode()

    def _on_key_release(self, event) -> None:
        if event.key == "left":
            self._on_prev_next_key_release(-1)
        elif event.key == "right":
            self._on_prev_next_key_release(1)

    def _on_prev_next_key_press(self, direction: int) -> None:
        now = time.perf_counter()
        # Ignore key auto-repeat for the same key while pending/holding.
        if self.key_prev_next_press_dir == direction:
            return
        if self.hold_source == "key" and self.hold_direction == direction:
            return

        self.playing = False
        self.btn_play.label.set_text("Play")
        self.hold_direction = 0
        self.hold_source = None
        self.key_prev_next_press_dir = direction
        self.key_prev_next_press_time = now
        self.last_tick_wall = None
        self.playhead_sim_time = self.time_s[self.idx]
        self._update_info_text()
        self.fig.canvas.draw_idle()

    def _on_prev_next_key_release(self, direction: int) -> None:
        now = time.perf_counter()
        was_pending = self.key_prev_next_press_dir == direction
        was_long_press = self.hold_source == "key" and self.hold_direction == direction
        held_time = now - (self.key_prev_next_press_time or now)

        if was_long_press:
            self.hold_direction = 0
            self.hold_source = None
            self.last_tick_wall = None if not self.playing else now

        if was_pending:
            self.key_prev_next_press_dir = 0
            self.key_prev_next_press_time = None

        if was_pending and (not was_long_press) and held_time < self.prev_next_hold_threshold_s:
            self.step(direction)

    def set_speed(self, speed: float) -> None:
        self.play_speed = max(0.1, min(speed, 16.0))
        self._update_speed_button_style()
        self._update_info_text()
        self.fig.canvas.draw_idle()

    def _update_speed_button_style(self) -> None:
        for speed, btn in self.speed_buttons.items():
            active = abs(self.play_speed - speed) < 1e-6
            face = "#4f5d75" if active else "#e0e0e0"
            hover = "#65738f" if active else "#f0f0f0"
            txt = "white" if active else "black"
            btn.color = face
            btn.hovercolor = hover
            btn.ax.set_facecolor(face)
            btn.label.set_color(txt)

    def _apply_map_marker_visibility(self) -> None:
        for line, size in self.map_marker_sizes.items():
            if self.map_points_visible:
                line.set_marker("o")
                line.set_markersize(size)
            else:
                line.set_marker("")

    def _update_points_button_style(self) -> None:
        active = self.map_points_visible
        self.btn_points.label.set_text("Pts On" if active else "Pts Off")
        face = "#4f5d75" if active else "#e0e0e0"
        hover = "#65738f" if active else "#f0f0f0"
        txt = "white" if active else "black"
        self.btn_points.color = face
        self.btn_points.hovercolor = hover
        self.btn_points.ax.set_facecolor(face)
        self.btn_points.label.set_color(txt)

    def _update_aspect_button_style(self) -> None:
        if self.aspect_button is None:
            return
        active = self.map_equal_aspect
        self.aspect_button.label.set_text("XY Eq" if active else "XY Free")
        face = "#4f5d75" if active else "#e0e0e0"
        hover = "#65738f" if active else "#f0f0f0"
        txt = "white" if active else "black"
        self.aspect_button.color = face
        self.aspect_button.hovercolor = hover
        self.aspect_button.ax.set_facecolor(face)
        self.aspect_button.label.set_color(txt)

    def _update_compare_button_style(self) -> None:
        if self.compare_button is None:
            return
        if not self.compare_available:
            self.compare_button.label.set_text("Compare N/A")
            face = "#e0e0e0"
            hover = "#e0e0e0"
            txt = "#808080"
        else:
            active = self.compare_mode
            self.compare_button.label.set_text(
                "Compare A+B" if active else "Compare A"
            )
            face = "#4f5d75" if active else "#e0e0e0"
            hover = "#65738f" if active else "#f0f0f0"
            txt = "white" if active else "black"
        self.compare_button.color = face
        self.compare_button.hovercolor = hover
        self.compare_button.ax.set_facecolor(face)
        self.compare_button.label.set_color(txt)

    def toggle_compare_mode(self) -> None:
        if not self.compare_available:
            return
        self.compare_mode = not self.compare_mode
        self._update_compare_button_style()
        self._update_all()

    def toggle_map_points(self) -> None:
        self.map_points_visible = not self.map_points_visible
        self._apply_map_marker_visibility()
        self._update_points_button_style()
        self.fig.canvas.draw_idle()

    def toggle_map_aspect(self) -> None:
        self.map_equal_aspect = not self.map_equal_aspect
        self._apply_map_aspect()
        self._update_aspect_button_style()
        self.map_user_zoomed = False
        self._set_default_map_limits()
        self._update_info_text()
        self.fig.canvas.draw_idle()

    def toggle_right_plot_mode(self) -> None:
        self.seq_view_mode = not self.seq_view_mode
        self.btn_fig2.label.set_text(
            "ControlSeqView On" if self.seq_view_mode else "ControlSeqView Off"
        )
        for key in self.right_zoom_limits:
            self.right_zoom_limits[key] = None
        self._apply_right_panel_layout()
        self._update_all()

    def _apply_right_panel_layout(self) -> None:
        if self.seq_view_mode:
            self.ax_ctrl.set_visible(True)
            self.ax_err.set_visible(False)
            self.ax_steer.set_visible(True)
            self.ax_speed.set_visible(True)
            self.ax_speed_right.set_visible(True)
            self.ax_ctrl.set_position(self.right_positions_compact["ctrl"])
            self.ax_steer.set_position(self.right_positions_compact["steer"])
            self.ax_speed.set_position(self.right_positions_compact["speed"])
            self.ax_speed_right.set_position(self.right_positions_compact["speed"])
            self.ax_ctrl.tick_params(labelbottom=False)
            self.ax_steer.tick_params(labelbottom=False)
            self.axis_zoom_keys = {
                self.ax_ctrl: "ctrl",
                self.ax_steer: "steer",
                self.ax_speed: "speed",
                self.ax_speed_right: "speed",
            }
        else:
            self.ax_ctrl.set_visible(True)
            self.ax_err.set_visible(True)
            self.ax_steer.set_visible(True)
            self.ax_speed.set_visible(True)
            self.ax_speed_right.set_visible(True)
            self.ax_ctrl.set_position(self.right_positions_default["ctrl"])
            self.ax_err.set_position(self.right_positions_default["err"])
            self.ax_steer.set_position(self.right_positions_default["steer"])
            self.ax_speed.set_position(self.right_positions_default["speed"])
            self.ax_speed_right.set_position(self.right_positions_default["speed"])
            self.ax_ctrl.tick_params(labelbottom=False)
            self.ax_err.tick_params(labelbottom=False)
            self.ax_steer.tick_params(labelbottom=False)
            self.axis_zoom_keys = {
                self.ax_ctrl: "ctrl",
                self.ax_err: "err",
                self.ax_steer: "steer",
                self.ax_speed: "speed",
                self.ax_speed_right: "speed",
            }

    def _on_layer_toggle(self, label: str) -> None:
        if label not in self.layer_visible:
            return
        self.layer_visible[label] = not self.layer_visible[label]
        self._apply_layer_visibility()
        self._refresh_map_legend()
        self.fig.canvas.draw_idle()

    def _apply_layer_visibility(self) -> None:
        for label, artists in self.layer_artists.items():
            visible = self.layer_visible.get(label, True)
            for art in artists:
                if art in self.compare_map_artists and not self.compare_mode:
                    art.set_visible(False)
                    continue
                art.set_visible(visible)

    def _refresh_map_legend(self) -> None:
        if self.map_legend is not None:
            self.map_legend.remove()
            self.map_legend = None
        handles = [self.layer_artists[label][0] for label in self.map_layer_labels]
        self.map_legend = self.ax_map.legend(
            handles,
            self.map_layer_labels,
            loc=self.map_legend_loc,
            bbox_to_anchor=(0.995, 0.995),
            borderaxespad=0.2,
        )
        if self.map_legend is None:
            return
        for label, leg_line, leg_text in zip(
            self.map_layer_labels, self.map_legend.get_lines(), self.map_legend.get_texts()
        ):
            alpha = 1.0 if self.layer_visible.get(label, True) else 0.25
            leg_line.set_alpha(alpha)
            leg_text.set_alpha(alpha)
            leg_line.set_picker(5)
            leg_text.set_picker(True)
            self.legend_pick_map[leg_line] = ("map", label)
            self.legend_pick_map[leg_text] = ("map", label)

    def _register_right_legend_pick(self, legend, group: str, labels: List[str]) -> None:
        if legend is None:
            return
        for label, leg_line, leg_text in zip(labels, legend.get_lines(), legend.get_texts()):
            visible = self.right_line_visible.get(group, {}).get(label, True)
            alpha = 1.0 if visible else 0.25
            leg_line.set_alpha(alpha)
            leg_text.set_alpha(alpha)
            leg_line.set_picker(5)
            leg_text.set_picker(True)
            self.legend_pick_map[leg_line] = ("right", group, label)
            self.legend_pick_map[leg_text] = ("right", group, label)

    def _register_map_legend_pick(self) -> None:
        if self.map_legend is None:
            return
        for label, leg_line, leg_text in zip(
            self.map_layer_labels, self.map_legend.get_lines(), self.map_legend.get_texts()
        ):
            leg_line.set_picker(5)
            leg_text.set_picker(True)
            self.legend_pick_map[leg_line] = ("map", label)
            self.legend_pick_map[leg_text] = ("map", label)

    def _on_legend_pick(self, event) -> None:
        if time.perf_counter() < self.suppress_pick_until:
            return
        if self.pan_active or self._toolbar_interaction_active():
            return
        target = self.legend_pick_map.get(event.artist)
        if target is None:
            return
        mouse_event = getattr(event, "mouseevent", None)
        if mouse_event is None or mouse_event.button != 1:
            return
        self.pending_legend_pick = target

    def _apply_legend_pick(self, target) -> None:
        if target[0] == "map":
            label = target[1]
            if label in self.map_layer_labels:
                self._on_layer_toggle(label)
            return
        if target[0] == "right":
            _, group, label = target
            cur = self.right_line_visible.get(group, {}).get(label, True)
            self.right_line_visible[group][label] = not cur
            self._update_all()

    def _reset_map_view(self) -> None:
        self.map_user_zoomed = False
        for key in self.right_zoom_limits:
            self.right_zoom_limits[key] = None
        self._update_all()

    def _install_toolbar_home_hook(self) -> None:
        """Bind toolbar Home button to full reset (map + right panels)."""
        try:
            manager = getattr(self.fig.canvas, "manager", None)
            toolbar = getattr(manager, "toolbar", None)
            if toolbar is None:
                return

            # Qt backend: Home QAction already has connected slots at init time.
            # Appending our reset callback to QAction is the most reliable way.
            try:
                if (hasattr(toolbar, "_actions") and
                        isinstance(toolbar._actions, dict) and
                        "home" in toolbar._actions):
                    home_action = toolbar._actions["home"]
                    if (home_action is not None and
                            hasattr(home_action, "triggered") and
                            not getattr(toolbar, "_lat_replay_home_action_hooked", False)):
                        home_action.triggered.connect(
                            lambda _checked=False: self._reset_map_view()
                        )
                        toolbar._lat_replay_home_action_hooked = True
                        return
            except Exception:
                pass

            # Fallback backend: replace toolbar.home method.
            if hasattr(toolbar, "home") and not getattr(toolbar, "_lat_replay_home_hooked", False):
                original_home = toolbar.home

                def _home_and_full_reset(*args, **kwargs):
                    try:
                        original_home(*args, **kwargs)
                    except Exception:
                        pass
                    self._reset_map_view()

                toolbar.home = _home_and_full_reset
                toolbar._lat_replay_home_hooked = True
        except Exception:
            pass

    def _toolbar_interaction_active(self) -> bool:
        try:
            manager = getattr(self.fig.canvas, "manager", None)
            toolbar = getattr(manager, "toolbar", None)
            if toolbar is None:
                return False
            mode = getattr(toolbar, "mode", "")
            return bool(mode)
        except Exception:
            return False

    def _on_map_rect_zoom(self, eclick, erelease) -> None:
        if eclick is None or erelease is None:
            return
        if eclick.xdata is None or eclick.ydata is None:
            return
        if erelease.xdata is None or erelease.ydata is None:
            return
        pixel_span = math.hypot(erelease.x - eclick.x, erelease.y - eclick.y)
        if pixel_span < 4.0:
            return
        x0, x1 = sorted([eclick.xdata, erelease.xdata])
        y0, y1 = sorted([eclick.ydata, erelease.ydata])
        if (x1 - x0) <= 1e-12 or (y1 - y0) <= 1e-12:
            return
        self.suppress_pick_until = time.perf_counter() + 0.3
        self.map_user_zoomed = True
        self.ax_map.set_xlim(x0, x1)
        self.ax_map.set_ylim(y0, y1)
        self.fig.canvas.draw_idle()

    def _on_axis_rect_zoom(self, eclick, erelease, ax, key: str) -> None:
        if eclick is None or erelease is None:
            return
        if eclick.xdata is None or eclick.ydata is None:
            return
        if erelease.xdata is None or erelease.ydata is None:
            return
        x0, x1 = sorted([eclick.xdata, erelease.xdata])
        if (x1 - x0) < 0.5:
            return
        self.suppress_pick_until = time.perf_counter() + 0.3
        ax.set_xlim(x0, x1)
        self._autoscale_right_axis_y(ax, key)
        self._sync_right_x_limits(ax, (x0, x1))
        self.fig.canvas.draw_idle()

    def _scroll_zoom_target(self, event):
        axis_pad_px = 42.0
        axis_inside_px = 18.0

        axes = [self.ax_map] + [ax for ax, _key in self._right_visible_axes()]
        if event.inaxes is not None:
            ax = self.ax_speed if event.inaxes is self.ax_speed_right else event.inaxes
            if ax not in axes:
                return None
        else:
            ax = None
            for candidate in axes:
                bbox = candidate.bbox
                inside_x = bbox.x0 <= event.x <= bbox.x1
                inside_y = bbox.y0 <= event.y <= bbox.y1
                near_x_axis = (
                    inside_x and bbox.y0 - axis_pad_px <= event.y <= bbox.y0 + axis_inside_px
                )
                near_y_axis = (
                    bbox.x0 - axis_pad_px <= event.x <= bbox.x0 + axis_inside_px and inside_y
                )
                if near_x_axis or near_y_axis or (inside_x and inside_y):
                    ax = candidate
                    break
            if ax is None:
                return None

        bbox = ax.bbox
        inside_x = bbox.x0 <= event.x <= bbox.x1
        inside_y = bbox.y0 <= event.y <= bbox.y1
        near_x_axis = (
            inside_x and bbox.y0 - axis_pad_px <= event.y <= bbox.y0 + axis_inside_px
        )
        near_y_axis = (
            bbox.x0 - axis_pad_px <= event.x <= bbox.x0 + axis_inside_px and inside_y
        )

        if near_x_axis and near_y_axis:
            mode = "x" if abs(event.y - bbox.y0) <= abs(event.x - bbox.x0) else "y"
        elif near_x_axis:
            mode = "x"
        elif near_y_axis:
            mode = "y"
        else:
            mode = "xy"

        xdata, ydata = ax.transData.inverted().transform((event.x, event.y))
        xmin, xmax = ax.get_xlim()
        ymin, ymax = ax.get_ylim()
        xdata = min(max(xdata, min(xmin, xmax)), max(xmin, xmax))
        ydata = min(max(ydata, min(ymin, ymax)), max(ymin, ymax))
        return ax, mode, xdata, ydata

    def _on_scroll_zoom(self, event) -> None:
        if event.button not in ["up", "down"]:
            return
        target = self._scroll_zoom_target(event)
        if target is None:
            return
        ax, mode, xdata, ydata = target

        scale = 0.90 if event.button == "up" else 1.10
        xmin, xmax = ax.get_xlim()
        ymin, ymax = ax.get_ylim()

        new_xmin = xdata - (xdata - xmin) * scale
        new_xmax = xdata + (xmax - xdata) * scale
        new_ymin = ydata - (ydata - ymin) * scale
        new_ymax = ydata + (ymax - ydata) * scale

        if ax is self.ax_map:
            if "x" in mode:
                ax.set_xlim(new_xmin, new_xmax)
            if "y" in mode:
                ax.set_ylim(new_ymin, new_ymax)
            self.map_user_zoomed = True
        elif ax in self.axis_zoom_keys:
            key = self.axis_zoom_keys[ax]
            if "x" in mode:
                ax.set_xlim(new_xmin, new_xmax)
                if mode == "x":
                    self._autoscale_right_axis_y(ax, key)
                self._sync_right_x_limits(ax, ax.get_xlim())
            if "y" in mode:
                ax.set_ylim(new_ymin, new_ymax)
                self.right_zoom_limits[key] = (ax.get_xlim(), ax.get_ylim())
        self.fig.canvas.draw_idle()

    def _on_mouse_press(self, event) -> None:
        if event.button == 1:
            self.left_mouse_down = True
            self.left_press_xy = (event.x, event.y)
            if event.inaxes == self.btn_prev.ax or event.inaxes == self.btn_next.ax:
                self.prev_next_press_ax = event.inaxes
                self.prev_next_press_time = time.perf_counter()
                self.hold_direction = 0
                self.hold_source = None
                self.playing = False
                self.btn_play.label.set_text("Play")
                self.last_tick_wall = None
                self.playhead_sim_time = self.time_s[self.idx]
                self._update_info_text()
                self.fig.canvas.draw_idle()
                return

        if event.button != 2:
            return
        if event.inaxes is None:
            return
        if event.xdata is None or event.ydata is None:
            return
        self.pan_active = True
        self.pan_ax = self.ax_speed if event.inaxes is self.ax_speed_right else event.inaxes
        self.pan_last_xy = (event.xdata, event.ydata)

    def _on_mouse_release(self, event) -> None:
        if event.button == 1:
            x0, y0 = self.left_press_xy
            movement = 0.0
            if x0 is not None and y0 is not None:
                movement = math.hypot(event.x - x0, event.y - y0)
                if movement > 4.0:
                    self.suppress_pick_until = time.perf_counter() + 0.3
            if (
                self.pending_legend_pick is not None
                and movement <= 4.0
                and not self._toolbar_interaction_active()
                and not self.pan_active
            ):
                self._apply_legend_pick(self.pending_legend_pick)
            self.pending_legend_pick = None
            self.left_mouse_down = False
            self.left_press_xy = (None, None)
        if event.button == 1 and self.prev_next_press_ax is not None:
            now = time.perf_counter()
            press_ax = self.prev_next_press_ax
            direction = -1 if press_ax == self.btn_prev.ax else 1
            held_time = now - (self.prev_next_press_time or now)
            released_same_button = event.inaxes == press_ax
            was_long_press = self.hold_source == "mouse" and self.hold_direction != 0
            if was_long_press:
                self.hold_direction = 0
                self.hold_source = None
            self.prev_next_press_ax = None
            self.prev_next_press_time = None
            self.last_tick_wall = None if not self.playing else now
            if (
                (not was_long_press)
                and held_time < self.prev_next_hold_threshold_s
                and released_same_button
            ):
                self.step(direction)
            return

        if event.button != 2:
            return
        self.pan_active = False
        self.pan_ax = None
        self.pan_last_xy = (None, None)

    def _on_mouse_move(self, event) -> None:
        if self.pan_active:
            if self.pan_ax is None:
                return
            if event.inaxes != self.pan_ax:
                return
            if event.xdata is None or event.ydata is None:
                return
            last_x, last_y = self.pan_last_xy
            if last_x is None or last_y is None:
                self.pan_last_xy = (event.xdata, event.ydata)
                return

            dx = event.xdata - last_x
            dy = event.ydata - last_y
            xmin, xmax = self.pan_ax.get_xlim()
            ymin, ymax = self.pan_ax.get_ylim()
            self.pan_ax.set_xlim(xmin - dx, xmax - dx)

            if self.pan_ax is self.ax_map:
                self.pan_ax.set_ylim(ymin - dy, ymax - dy)
                self.map_user_zoomed = True
            elif self.pan_ax in self.axis_zoom_keys:
                key = self.axis_zoom_keys[self.pan_ax]
                self._autoscale_right_axis_y(self.pan_ax, key)
                self._sync_right_x_limits(self.pan_ax, self.pan_ax.get_xlim())
            self.pan_last_xy = (event.xdata, event.ydata)
            self.fig.canvas.draw_idle()
            return

        # Hover cursor/value only for right-side subplots.
        if event.inaxes not in self.axis_zoom_keys or event.xdata is None:
            if self.right_hover_x is not None:
                self.right_hover_x = None
                self.right_hover_source_key = None
                self._update_right_hover_overlays()
                self.fig.canvas.draw_idle()
            return

        self.right_hover_x = float(event.xdata)
        self.right_hover_source_key = self.axis_zoom_keys[event.inaxes]
        self._update_right_hover_overlays()
        self.fig.canvas.draw_idle()

    def _clear_right_hover_artists(self) -> None:
        for art in list(self.right_hover_vlines.values()):
            try:
                art.remove()
            except Exception:
                pass
        for art in list(self.right_hover_texts.values()):
            if isinstance(art, (list, tuple)):
                for one in art:
                    try:
                        one.remove()
                    except Exception:
                        pass
            else:
                try:
                    art.remove()
                except Exception:
                    pass
        self.right_hover_vlines.clear()
        self.right_hover_texts.clear()

    @staticmethod
    def _sample_line_y_at_x(line, x_query: float, is_step_axis: bool) -> float:
        x_data = line.get_xdata()
        y_data = line.get_ydata()
        n = min(len(x_data), len(y_data))
        if n <= 0:
            return float("nan")

        pairs = []
        for i in range(n):
            try:
                xv = float(x_data[i])
                yv = float(y_data[i])
            except Exception:
                continue
            if math.isfinite(xv) and math.isfinite(yv):
                pairs.append((xv, yv))
        if not pairs:
            return float("nan")

        if is_step_axis:
            best = min(pairs, key=lambda p: abs(p[0] - x_query))
            return best[1]

        xs = [p[0] for p in pairs]
        ys = [p[1] for p in pairs]
        if x_query <= xs[0]:
            return ys[0]
        if x_query >= xs[-1]:
            return ys[-1]
        j = bisect_left(xs, x_query)
        if j <= 0:
            return ys[0]
        if j >= len(xs):
            return ys[-1]
        x0, y0 = xs[j - 1], ys[j - 1]
        x1, y1 = xs[j], ys[j]
        if abs(x1 - x0) < 1e-12:
            return y1
        t = (x_query - x0) / (x1 - x0)
        return y0 + t * (y1 - y0)

    def _update_right_hover_overlays(self) -> None:
        self._clear_right_hover_artists()
        if self.right_hover_x is None or self.right_hover_source_key is None:
            return

        source_is_time = self._is_time_axis(self.right_hover_source_key)
        target_axes: List[Tuple[object, str]] = []
        for ax, key in self._right_visible_axes():
            if source_is_time:
                if self._is_time_axis(key):
                    target_axes.append((ax, key))
            else:
                if key == self.right_hover_source_key:
                    target_axes.append((ax, key))

        for ax, key in target_axes:
            x_query = self.right_hover_x
            vline = ax.axvline(
                x_query, color="#666666", linestyle="--", linewidth=1.0, alpha=0.85
            )
            self.right_hover_vlines[key] = vline

            is_step_axis = self.seq_view_mode and key == "ctrl"
            values = []
            candidate_lines = list(ax.get_lines())
            if key == "speed":
                candidate_lines.extend(self.ax_speed_right.get_lines())
            for line in candidate_lines:
                label = line.get_label()
                if not line.get_visible():
                    continue
                if not label or str(label).startswith("_"):
                    continue
                y_val = self._sample_line_y_at_x(line, x_query, is_step_axis)
                if math.isfinite(y_val):
                    values.append((y_val, str(label), line.get_color()))

            x_tag = "step" if is_step_axis else "t"
            text_artists = []
            header = ax.text(
                0.98,
                0.965,
                f"{x_tag}={x_query:.3f}",
                transform=ax.transAxes,
                va="top",
                ha="right",
                fontsize=8.8,
                color="#111111",
                bbox=dict(facecolor="white", edgecolor="#777777", alpha=0.8, boxstyle="round,pad=0.2"),
            )
            text_artists.append(header)

            if values:
                values.sort(key=lambda t: t[0], reverse=True)
                y_ax = 0.90
                for y_val, label, color in values:
                    if y_ax < 0.08:
                        break
                    t = ax.text(
                        0.98,
                        y_ax,
                        f"{label}={y_val:.3f}",
                        transform=ax.transAxes,
                        va="top",
                        ha="right",
                        fontsize=8.2,
                        color=color if color else "#111111",
                        bbox=dict(facecolor="white", edgecolor="none", alpha=0.55, boxstyle="round,pad=0.08"),
                    )
                    text_artists.append(t)
                    y_ax -= 0.085

            self.right_hover_texts[key] = text_artists

    def _apply_stored_zoom(self, ax, key: str) -> None:
        limits = self.right_zoom_limits.get(key)
        if limits is None:
            return
        (xmin, xmax), (ymin, ymax) = limits
        ax.set_xlim(xmin, xmax)
        ax.set_ylim(ymin, ymax)

    def _right_visible_axes(self) -> List[Tuple[object, str]]:
        axes = [
            (self.ax_ctrl, "ctrl"),
            (self.ax_err, "err"),
            (self.ax_steer, "steer"),
            (self.ax_speed, "speed"),
        ]
        return [(ax, key) for ax, key in axes if ax.get_visible()]

    def _is_time_axis(self, key: str) -> bool:
        # In SeqView mode, ctrl subplot is step-index based (control sequence),
        # not time-based. It should not join shared time-axis zoom/pan.
        if self.seq_view_mode and key == "ctrl":
            return False
        return True

    def _autoscale_right_axis_y(self, ax, key: str) -> None:
        """Autoscale y-limits based on currently visible x-range for one right axis."""
        xmin, xmax = ax.get_xlim()
        y_min = float("inf")
        y_max = float("-inf")
        found = False

        for line in ax.get_lines():
            if not line.get_visible():
                continue
            x_data = line.get_xdata()
            y_data = line.get_ydata()
            n = min(len(x_data), len(y_data))
            if n <= 0:
                continue
            for i in range(n):
                try:
                    x_val = float(x_data[i])
                    y_val = float(y_data[i])
                except Exception:
                    continue
                if not (math.isfinite(x_val) and math.isfinite(y_val)):
                    continue
                if x_val < xmin or x_val > xmax:
                    continue
                y_min = min(y_min, y_val)
                y_max = max(y_max, y_val)
                found = True

        if not found:
            return

        if y_max - y_min < 1e-6:
            pad = max(0.1, abs(y_max) * 0.1)
        else:
            pad = (y_max - y_min) * 0.08
        ax.set_ylim(y_min - pad, y_max + pad)
        self.right_zoom_limits[key] = (ax.get_xlim(), ax.get_ylim())

    def _sync_right_x_limits(self, source_ax, xlim: Tuple[float, float]) -> None:
        """Synchronize x-limits across all visible right-panel subplots."""
        source_key = self.axis_zoom_keys.get(source_ax, None)
        if source_key is None or not self._is_time_axis(source_key):
            return
        for ax, key in self._right_visible_axes():
            if ax is source_ax:
                continue
            if not self._is_time_axis(key):
                continue
            ax.set_xlim(xlim[0], xlim[1])
            self._autoscale_right_axis_y(ax, key)

    def toggle_play(self) -> None:
        self.hold_direction = 0
        self.hold_source = None
        self.prev_next_press_ax = None
        self.prev_next_press_time = None
        self.key_prev_next_press_dir = 0
        self.key_prev_next_press_time = None
        self.playing = not self.playing
        self.btn_play.label.set_text("Pause" if self.playing else "Play")
        self.last_tick_wall = time.perf_counter() if self.playing else None
        self.playhead_sim_time = self.time_s[self.idx]
        self._update_info_text()
        self.fig.canvas.draw_idle()

    def step(self, direction: int) -> None:
        self.hold_direction = 0
        self.hold_source = None
        self.prev_next_press_ax = None
        self.prev_next_press_time = None
        self.key_prev_next_press_dir = 0
        self.key_prev_next_press_time = None
        self.playing = False
        self.btn_play.label.set_text("Play")
        self._set_frame(max(0, min(self.n - 1, self.idx + direction)), keep_play_state=False)

    def _on_timer(self) -> None:
        # For Prev/Next and Left/Right, long-press mode is armed only after threshold time.
        if (
            self.hold_direction == 0
            and self.prev_next_press_ax is not None
            and self.prev_next_press_time is not None
        ):
            now = time.perf_counter()
            held_time = now - self.prev_next_press_time
            if held_time >= self.prev_next_hold_threshold_s:
                self.hold_direction = -1 if self.prev_next_press_ax == self.btn_prev.ax else 1
                self.hold_source = "mouse"
                self.last_tick_wall = now
                self.playhead_sim_time = self.time_s[self.idx]
                return
        if (
            self.hold_direction == 0
            and self.key_prev_next_press_dir != 0
            and self.key_prev_next_press_time is not None
        ):
            now = time.perf_counter()
            held_time = now - self.key_prev_next_press_time
            if held_time >= self.prev_next_hold_threshold_s:
                self.hold_direction = self.key_prev_next_press_dir
                self.hold_source = "key"
                self.last_tick_wall = now
                self.playhead_sim_time = self.time_s[self.idx]
                return

        if not self.playing and self.hold_direction == 0:
            return
        now = time.perf_counter()
        if self.last_tick_wall is None:
            self.last_tick_wall = now
            return
        dt_wall = max(0.0, now - self.last_tick_wall)
        self.last_tick_wall = now

        if self.hold_direction != 0:
            target_time = self.playhead_sim_time + dt_wall * self.play_speed * self.hold_direction
            advanced = False
            if self.hold_direction > 0:
                while self.idx + 1 < self.n and self.time_s[self.idx + 1] <= target_time:
                    self.idx += 1
                    advanced = True
            else:
                while self.idx > 0 and self.time_s[self.idx - 1] >= target_time:
                    self.idx -= 1
                    advanced = True
            self.playhead_sim_time = target_time
            if advanced:
                self._update_all()
            return

        target_time = self.playhead_sim_time + dt_wall * self.play_speed
        advanced = False
        while self.idx + 1 < self.n and self.time_s[self.idx + 1] <= target_time:
            self.idx += 1
            advanced = True
        self.playhead_sim_time = target_time

        if advanced:
            self._update_all()
        if self.idx >= self.n - 1:
            self.playing = False
            self.btn_play.label.set_text("Play")
            self.fig.canvas.draw_idle()

    def _set_frame(self, idx: int, keep_play_state: bool) -> None:
        self.idx = int(max(0, min(self.n - 1, idx)))
        self.playhead_sim_time = self.time_s[self.idx]
        if not keep_play_state:
            self.playing = False
            self.last_tick_wall = None
        self._update_all()

    def _update_all(self) -> None:
        self._apply_right_panel_layout()
        self.legend_pick_map.clear()
        self._register_map_legend_pick()
        self._update_map()
        self._update_control_plot()
        self._update_error_plot()
        self._update_steer_plot()
        self._update_speed_plot()
        self._update_right_hover_overlays()
        self._update_info_text()
        self.updating_slider = True
        self.slider.set_val(self.idx)
        self.updating_slider = False
        self.fig.canvas.draw_idle()

    def _update_map(self) -> None:
        fr = self.frames[self.idx]
        fr_b, _, _, _ = self._compare_frame_info()
        if self.map_axes_target_pos is not None:
            self.ax_map.set_position(self.map_axes_target_pos)

        ex = fr.ego_x if not math.isnan(fr.ego_x) else 0.0
        ey = fr.ego_y if not math.isnan(fr.ego_y) else 0.0
        heading = fr.ego_heading if not math.isnan(fr.ego_heading) else 0.0
        sin_h = math.sin(heading)
        cos_h = math.cos(heading)

        # Transform global map points to ego frame:
        # x: lateral (right positive), y: forward (front positive)
        def to_ego(points: List[Tuple[float, float]]) -> List[Tuple[float, float]]:
            out: List[Tuple[float, float]] = []
            for px, py in points:
                dx = px - ex
                dy = py - ey
                x_local = sin_h * dx - cos_h * dy
                y_local = cos_h * dx + sin_h * dy
                out.append((x_local, y_local))
            return out

        def split_xy(points: List[Tuple[float, float]]) -> Tuple[List[float], List[float]]:
            if not points:
                return [], []
            xs, ys = zip(*points)
            return list(xs), list(ys)

        planning = self._downsample_points(fr.planning_xy, self.max_map_points)
        xy_ref = self._downsample_points(fr.xy_ref_xy, self.max_map_points)
        error_ref = self._downsample_points(fr.error_ref_xy, self.max_map_points)
        xy_pred = self._downsample_points(fr.xy_pred_xy, self.max_map_points)
        xy_pred_iter = self._downsample_points(fr.xy_pred_iter_xy, self.max_map_points)
        err_pred = self._downsample_points(fr.error_pred_xy, self.max_map_points)
        err2xy_pred = self._downsample_points(fr.error2xy_pred_xy, self.max_map_points)

        px, py = split_xy(to_ego(planning))
        rx, ry = split_xy(to_ego(xy_ref))
        erx, ery = split_xy(to_ego(error_ref))
        qx, qy = split_xy(to_ego(xy_pred))
        qix, qiy = split_xy(to_ego(xy_pred_iter))
        exx, exy = split_xy(to_ego(err_pred))
        e2x, e2y = split_xy(to_ego(err2xy_pred))

        self.line_plan.set_data(px, py)
        self.line_ref.set_data(rx, ry)
        self.line_error_ref.set_data(erx, ery)
        self.line_xy_pred.set_data(qx, qy)
        self.line_xy_pred_iter.set_data(qix, qiy)
        self.line_err_pred.set_data(exx, exy)
        self.line_err2xy_pred.set_data(e2x, e2y)

        self.point_ego.set_data([0.0], [0.0])
        self.line_heading.set_data([0.0, 0.0], [0.0, 2.0])
        current_free_xs = (
            [0.0]
            + px
            + rx
            + erx
            + qx
            + qix
            + exx
            + e2x
        )

        if fr_b is not None:
            ex_b = fr_b.ego_x if not math.isnan(fr_b.ego_x) else 0.0
            ey_b = fr_b.ego_y if not math.isnan(fr_b.ego_y) else 0.0
            heading_b = fr_b.ego_heading if not math.isnan(fr_b.ego_heading) else 0.0
            sin_h_b = math.sin(heading_b)
            cos_h_b = math.cos(heading_b)

            def to_ego_b(points: List[Tuple[float, float]]) -> List[Tuple[float, float]]:
                out: List[Tuple[float, float]] = []
                for px0, py0 in points:
                    dx = px0 - ex_b
                    dy = py0 - ey_b
                    x_local = sin_h_b * dx - cos_h_b * dy
                    y_local = cos_h_b * dx + sin_h_b * dy
                    out.append((x_local, y_local))
                return out

            planning_b = self._downsample_points(fr_b.planning_xy, self.max_map_points)
            xy_ref_b = self._downsample_points(fr_b.xy_ref_xy, self.max_map_points)
            error_ref_b = self._downsample_points(fr_b.error_ref_xy, self.max_map_points)
            xy_pred_b = self._downsample_points(fr_b.xy_pred_xy, self.max_map_points)
            xy_pred_iter_b = self._downsample_points(fr_b.xy_pred_iter_xy, self.max_map_points)
            err_pred_b = self._downsample_points(fr_b.error_pred_xy, self.max_map_points)
            err2xy_pred_b = self._downsample_points(fr_b.error2xy_pred_xy, self.max_map_points)

            px_b, py_b = split_xy(to_ego_b(planning_b))
            rx_b, ry_b = split_xy(to_ego_b(xy_ref_b))
            erx_b, ery_b = split_xy(to_ego_b(error_ref_b))
            qx_b, qy_b = split_xy(to_ego_b(xy_pred_b))
            qix_b, qiy_b = split_xy(to_ego_b(xy_pred_iter_b))
            exx_b, exy_b = split_xy(to_ego_b(err_pred_b))
            e2x_b, e2y_b = split_xy(to_ego_b(err2xy_pred_b))

            self.line_plan_b.set_data(px_b, py_b)
            self.line_ref_b.set_data(rx_b, ry_b)
            self.line_error_ref_b.set_data(erx_b, ery_b)
            self.line_xy_pred_b.set_data(qx_b, qy_b)
            self.line_xy_pred_iter_b.set_data(qix_b, qiy_b)
            self.line_err_pred_b.set_data(exx_b, exy_b)
            self.line_err2xy_pred_b.set_data(e2x_b, e2y_b)
            self.point_ego_b.set_data([0.0], [0.0])
            self.line_heading_b.set_data([0.0, 0.0], [0.0, 2.0])
            current_free_xs.extend(
                [0.0]
                + px_b
                + rx_b
                + erx_b
                + qx_b
                + qix_b
                + exx_b
                + e2x_b
            )
        else:
            self.line_plan_b.set_data([], [])
            self.line_ref_b.set_data([], [])
            self.line_error_ref_b.set_data([], [])
            self.line_xy_pred_b.set_data([], [])
            self.line_xy_pred_iter_b.set_data([], [])
            self.line_err_pred_b.set_data([], [])
            self.line_err2xy_pred_b.set_data([], [])
            self.point_ego_b.set_data([], [])
            self.line_heading_b.set_data([], [])
        self.map_current_free_xlim = self._padded_xlim_from_xs(current_free_xs)
        self._apply_layer_visibility()

        if not self.map_user_zoomed:
            self._set_default_map_limits()

    def _update_control_plot(self) -> None:
        self.ax_ctrl.cla()
        self.ax_ctrl.set_visible(True)
        self.ax_ctrl.grid(True)
        fr_b, frames_b_hist, t_b_hist, _ = self._compare_frame_info()
        if self.seq_view_mode:
            self.ax_ctrl.set_title(
                "error/cartesian/cartesian_u_ref ctrl_seq_deg"
            )
            self.ax_ctrl.set_xlabel("")
            self.ax_ctrl.set_ylabel("steer [deg]")
            fr = self.frames[self.idx]
            err_seq = fr.error_ctrl_seq_deg
            cart_seq = fr.cart_ctrl_seq_deg
            cart_u_ref_seq = fr.cart_u_ref_seq_deg
            has_any = False
            shown_labels: List[str] = []
            if err_seq:
                x_err = list(range(len(err_seq)))
                line_err = self.ax_ctrl.plot(
                    x_err, err_seq, "-o", ms=3, lw=1.2,
                    label="error_ctrl_seq_deg", color=COLOR_ERROR_MODEL
                )[0]
                line_err.set_visible(self.right_line_visible["ctrl"]["error_ctrl_seq_deg"])
                has_any = True
                shown_labels.append("error_ctrl_seq_deg")
                if fr_b is not None and fr_b.error_ctrl_seq_deg:
                    self.ax_ctrl.plot(
                        list(range(len(fr_b.error_ctrl_seq_deg))),
                        fr_b.error_ctrl_seq_deg,
                        linestyle=COMPARE_LINESTYLE,
                        marker=COMPARE_MARKER,
                        ms=3,
                        lw=1.1,
                        color=COLOR_ERROR_MODEL,
                        alpha=COMPARE_ALPHA,
                        label="_nolegend_",
                    )[0].set_visible(self.right_line_visible["ctrl"]["error_ctrl_seq_deg"])
            if cart_seq:
                x_cart = list(range(len(cart_seq)))
                line_cart = self.ax_ctrl.plot(
                    x_cart, cart_seq, "-o", ms=3, lw=1.2,
                    label="cartesian_ctrl_seq_deg", color=COLOR_CARTESIAN
                )[0]
                line_cart.set_visible(self.right_line_visible["ctrl"]["cartesian_ctrl_seq_deg"])
                has_any = True
                shown_labels.append("cartesian_ctrl_seq_deg")
                if fr_b is not None and fr_b.cart_ctrl_seq_deg:
                    self.ax_ctrl.plot(
                        list(range(len(fr_b.cart_ctrl_seq_deg))),
                        fr_b.cart_ctrl_seq_deg,
                        linestyle=COMPARE_LINESTYLE,
                        marker=COMPARE_MARKER,
                        ms=3,
                        lw=1.1,
                        color=COLOR_CARTESIAN,
                        alpha=COMPARE_ALPHA,
                        label="_nolegend_",
                    )[0].set_visible(
                        self.right_line_visible["ctrl"]["cartesian_ctrl_seq_deg"]
                    )
            if cart_u_ref_seq:
                x_cart_u_ref = list(range(len(cart_u_ref_seq)))
                line_cart_u_ref = self.ax_ctrl.plot(
                    x_cart_u_ref,
                    cart_u_ref_seq,
                    "--o",
                    ms=3,
                    lw=1.2,
                    label="cartesian_u_ref_seq_deg",
                    color=COLOR_XY_REF,
                )[0]
                line_cart_u_ref.set_visible(
                    self.right_line_visible["ctrl"]["cartesian_u_ref_seq_deg"]
                )
                has_any = True
                shown_labels.append("cartesian_u_ref_seq_deg")
                if fr_b is not None and fr_b.cart_u_ref_seq_deg:
                    self.ax_ctrl.plot(
                        list(range(len(fr_b.cart_u_ref_seq_deg))),
                        fr_b.cart_u_ref_seq_deg,
                        linestyle=":",
                        marker=COMPARE_MARKER,
                        ms=3,
                        lw=1.1,
                        color=COLOR_XY_REF,
                        alpha=COMPARE_ALPHA,
                        label="_nolegend_",
                    )[0].set_visible(
                        self.right_line_visible["ctrl"]["cartesian_u_ref_seq_deg"]
                    )
            if has_any:
                legend = self.ax_ctrl.legend(loc="upper left")
                self._register_right_legend_pick(legend, "ctrl", shown_labels)
            else:
                self.ax_ctrl.text(
                    0.5, 0.5, "No control sequence in current frame",
                    transform=self.ax_ctrl.transAxes, ha="center", va="center",
                    color="#666666",
                )
        else:
            self.ax_ctrl.set_title("e_y")
            self.ax_ctrl.set_xlabel("")
            self.ax_ctrl.set_ylabel("e_y [m]")
            t = self.time_s[: self.idx + 1]
            ey = [fr.e_y for fr in self.frames[: self.idx + 1]]
            ey_raw = [fr.e_y_raw for fr in self.frames[: self.idx + 1]]
            t, ey = self._downsample_series(t, ey, self.max_hist_points)
            _, ey_raw = self._downsample_series(
                self.time_s[: self.idx + 1], ey_raw, self.max_hist_points
            )
            if fr_b is not None:
                ey_b = [fr.e_y for fr in frames_b_hist]
                ey_raw_b = [fr.e_y_raw for fr in frames_b_hist]
                t_b, ey_b = self._downsample_series(t_b_hist, ey_b, self.max_hist_points)
                _, ey_raw_b = self._downsample_series(t_b_hist, ey_raw_b, self.max_hist_points)
            else:
                t_b, ey_b, ey_raw_b = [], [], []
            line_ey = self.ax_ctrl.plot(t, ey, label="e_y", color=COLOR_E_Y)[0]
            line_ey_raw = self.ax_ctrl.plot(
                t, ey_raw, "--", label="e_y_raw", color=COLOR_E_Y_RAW
            )[0]
            if t_b:
                self.ax_ctrl.plot(
                    t_b, ey_b, linestyle=COMPARE_LINESTYLE, color=COLOR_E_Y,
                    alpha=COMPARE_ALPHA, label="_nolegend_"
                )[0].set_visible(self.right_line_visible["ctrl"]["e_y"])
                self.ax_ctrl.plot(
                    t_b, ey_raw_b, linestyle=":", color=COLOR_E_Y_RAW,
                    alpha=COMPARE_ALPHA, label="_nolegend_"
                )[0].set_visible(self.right_line_visible["ctrl"]["e_y_raw"])
            line_ey.set_visible(self.right_line_visible["ctrl"]["e_y"])
            line_ey_raw.set_visible(self.right_line_visible["ctrl"]["e_y_raw"])
            if t:
                marker_ey = self.ax_ctrl.plot(
                    [t[-1]], [ey[-1]], "o", color=COLOR_E_Y, ms=5
                )[0]
                marker_ey_raw = self.ax_ctrl.plot(
                    [t[-1]], [ey_raw[-1]], "o", color=COLOR_E_Y_RAW, ms=5
                )[0]
                marker_ey.set_visible(self.right_line_visible["ctrl"]["e_y"])
                marker_ey_raw.set_visible(self.right_line_visible["ctrl"]["e_y_raw"])
            if t_b:
                self.ax_ctrl.plot(
                    [t_b[-1]], [ey_b[-1]], COMPARE_MARKER, color=COLOR_E_Y,
                    ms=4, alpha=COMPARE_ALPHA
                )[0].set_visible(self.right_line_visible["ctrl"]["e_y"])
                self.ax_ctrl.plot(
                    [t_b[-1]], [ey_raw_b[-1]], COMPARE_MARKER, color=COLOR_E_Y_RAW,
                    ms=4, alpha=COMPARE_ALPHA
                )[0].set_visible(self.right_line_visible["ctrl"]["e_y_raw"])
            legend = self.ax_ctrl.legend(loc="upper left")
            self._register_right_legend_pick(legend, "ctrl", ["e_y", "e_y_raw"])
        self._apply_stored_zoom(self.ax_ctrl, "ctrl")

    def _update_error_plot(self) -> None:
        if self.seq_view_mode:
            self.ax_err.cla()
            self.ax_err.set_visible(False)
            return
        self.ax_err.cla()
        self.ax_err.set_visible(True)
        fr_b, frames_b_hist, t_b_hist, _ = self._compare_frame_info()
        self.ax_err.set_title("e_theta")
        self.ax_err.set_xlabel("")
        self.ax_err.set_ylabel("e_theta [deg]")
        self.ax_err.grid(True)
        t = self.time_s[: self.idx + 1]
        et = [fr.e_theta_deg for fr in self.frames[: self.idx + 1]]
        et_raw = [fr.e_theta_raw_deg for fr in self.frames[: self.idx + 1]]
        theta_bias = [fr.theta_bias_deg for fr in self.frames[: self.idx + 1]]
        theta_bias_comp = [fr.theta_bias_comp_deg for fr in self.frames[: self.idx + 1]]
        t, et = self._downsample_series(t, et, self.max_hist_points)
        _, et_raw = self._downsample_series(
            self.time_s[: self.idx + 1], et_raw, self.max_hist_points
        )
        _, theta_bias = self._downsample_series(
            self.time_s[: self.idx + 1], theta_bias, self.max_hist_points
        )
        _, theta_bias_comp = self._downsample_series(
            self.time_s[: self.idx + 1], theta_bias_comp, self.max_hist_points
        )
        if fr_b is not None:
            et_b = [fr.e_theta_deg for fr in frames_b_hist]
            et_raw_b = [fr.e_theta_raw_deg for fr in frames_b_hist]
            theta_bias_b = [fr.theta_bias_deg for fr in frames_b_hist]
            theta_bias_comp_b = [fr.theta_bias_comp_deg for fr in frames_b_hist]
            t_b, et_b = self._downsample_series(t_b_hist, et_b, self.max_hist_points)
            _, et_raw_b = self._downsample_series(t_b_hist, et_raw_b, self.max_hist_points)
            _, theta_bias_b = self._downsample_series(t_b_hist, theta_bias_b, self.max_hist_points)
            _, theta_bias_comp_b = self._downsample_series(t_b_hist, theta_bias_comp_b, self.max_hist_points)
        else:
            t_b, et_b, et_raw_b, theta_bias_b, theta_bias_comp_b = [], [], [], [], []
        line_et = self.ax_err.plot(t, et, label="e_theta_deg", color=COLOR_E_THETA)[0]
        line_et_raw = self.ax_err.plot(
            t, et_raw, "--", label="e_theta_raw_deg", color=COLOR_E_THETA_RAW
        )[0]
        line_theta_bias = self.ax_err.plot(
            t, theta_bias, ":", label="theta_bias_deg", color=COLOR_THETA_BIAS
        )[0]
        line_theta_bias_comp = self.ax_err.plot(
            t, theta_bias_comp, "-.", label="theta_bias_comp_deg",
            color=COLOR_THETA_BIAS_COMP
        )[0]
        if t_b:
            self.ax_err.plot(
                t_b, et_b, linestyle=COMPARE_LINESTYLE, color=COLOR_E_THETA,
                alpha=COMPARE_ALPHA, label="_nolegend_"
            )[0].set_visible(self.right_line_visible["err"]["e_theta_deg"])
            self.ax_err.plot(
                t_b, et_raw_b, linestyle=":", color=COLOR_E_THETA_RAW,
                alpha=COMPARE_ALPHA, label="_nolegend_"
            )[0].set_visible(self.right_line_visible["err"]["e_theta_raw_deg"])
            self.ax_err.plot(
                t_b, theta_bias_b, linestyle=":", color=COLOR_THETA_BIAS,
                alpha=COMPARE_ALPHA, label="_nolegend_"
            )[0].set_visible(self.right_line_visible["err"]["theta_bias_deg"])
            self.ax_err.plot(
                t_b, theta_bias_comp_b, linestyle="-.", color=COLOR_THETA_BIAS_COMP,
                alpha=COMPARE_ALPHA, label="_nolegend_"
            )[0].set_visible(self.right_line_visible["err"]["theta_bias_comp_deg"])
        line_et.set_visible(self.right_line_visible["err"]["e_theta_deg"])
        line_et_raw.set_visible(self.right_line_visible["err"]["e_theta_raw_deg"])
        line_theta_bias.set_visible(self.right_line_visible["err"]["theta_bias_deg"])
        line_theta_bias_comp.set_visible(self.right_line_visible["err"]["theta_bias_comp_deg"])
        if t:
            marker_et = self.ax_err.plot(
                [t[-1]], [et[-1]], "o", color=COLOR_E_THETA, ms=5
            )[0]
            marker_et_raw = self.ax_err.plot(
                [t[-1]], [et_raw[-1]], "o", color=COLOR_E_THETA_RAW, ms=5
            )[0]
            marker_theta_bias = self.ax_err.plot(
                [t[-1]], [theta_bias[-1]], "o", color=COLOR_THETA_BIAS, ms=5
            )[0]
            marker_theta_bias_comp = self.ax_err.plot(
                [t[-1]], [theta_bias_comp[-1]], "o", color=COLOR_THETA_BIAS_COMP, ms=5
            )[0]
            marker_et.set_visible(self.right_line_visible["err"]["e_theta_deg"])
            marker_et_raw.set_visible(self.right_line_visible["err"]["e_theta_raw_deg"])
            marker_theta_bias.set_visible(self.right_line_visible["err"]["theta_bias_deg"])
            marker_theta_bias_comp.set_visible(self.right_line_visible["err"]["theta_bias_comp_deg"])
        if t_b:
            self.ax_err.plot(
                [t_b[-1]], [et_b[-1]], COMPARE_MARKER, color=COLOR_E_THETA,
                ms=4, alpha=COMPARE_ALPHA
            )[0].set_visible(self.right_line_visible["err"]["e_theta_deg"])
            self.ax_err.plot(
                [t_b[-1]], [et_raw_b[-1]], COMPARE_MARKER, color=COLOR_E_THETA_RAW,
                ms=4, alpha=COMPARE_ALPHA
            )[0].set_visible(self.right_line_visible["err"]["e_theta_raw_deg"])
            self.ax_err.plot(
                [t_b[-1]], [theta_bias_b[-1]], COMPARE_MARKER,
                color=COLOR_THETA_BIAS, ms=4, alpha=COMPARE_ALPHA
            )[0].set_visible(self.right_line_visible["err"]["theta_bias_deg"])
            self.ax_err.plot(
                [t_b[-1]], [theta_bias_comp_b[-1]], COMPARE_MARKER,
                color=COLOR_THETA_BIAS_COMP, ms=4, alpha=COMPARE_ALPHA
            )[0].set_visible(self.right_line_visible["err"]["theta_bias_comp_deg"])
        legend = self.ax_err.legend(loc="upper left")
        self._register_right_legend_pick(
            legend, "err", [
                "e_theta_deg", "e_theta_raw_deg", "theta_bias_deg",
                "theta_bias_comp_deg"
            ]
        )
        self._apply_stored_zoom(self.ax_err, "err")

    def _update_steer_plot(self) -> None:
        self.ax_steer.cla()
        self.ax_steer.set_visible(True)
        fr_b, frames_b_hist, t_b_hist, _ = self._compare_frame_info()
        self.ax_steer.set_xlabel("")
        self.ax_steer.set_ylabel("deg")
        self.ax_steer.grid(True)
        self.ax_steer.set_title("MPC Steer Components")
        t = self.time_s[: self.idx + 1]
        steer_err = [fr.steer_cmd_error_deg for fr in self.frames[: self.idx + 1]]
        steer_cart = [fr.steer_cmd_cartesian_deg for fr in self.frames[: self.idx + 1]]
        steer_yawrate = [fr.steer_yawrate_cmd_deg for fr in self.frames[: self.idx + 1]]
        mpc_total = [fr.mpc_steer_angle_deg for fr in self.frames[: self.idx + 1]]
        lat_controller_cmd = [
            fr.lat_controller_cmd_before_postprocess_deg
            for fr in self.frames[: self.idx + 1]
        ]
        steer_final = [fr.steer_cmd_final_deg for fr in self.frames[: self.idx + 1]]
        steer_real = [fr.steer_real_deg for fr in self.frames[: self.idx + 1]]
        steer_heading = [fr.steer_heading_error_deg for fr in self.frames[: self.idx + 1]]
        steer_from_kappa = [fr.steer_from_kappa_deg for fr in self.frames[: self.idx + 1]]
        t, steer_err = self._downsample_series(t, steer_err, self.max_hist_points)
        _, steer_cart = self._downsample_series(self.time_s[: self.idx + 1], steer_cart, self.max_hist_points)
        _, steer_yawrate = self._downsample_series(
            self.time_s[: self.idx + 1], steer_yawrate, self.max_hist_points
        )
        _, mpc_total = self._downsample_series(self.time_s[: self.idx + 1], mpc_total, self.max_hist_points)
        _, lat_controller_cmd = self._downsample_series(
            self.time_s[: self.idx + 1], lat_controller_cmd, self.max_hist_points
        )
        _, steer_final = self._downsample_series(self.time_s[: self.idx + 1], steer_final, self.max_hist_points)
        _, steer_real = self._downsample_series(self.time_s[: self.idx + 1], steer_real, self.max_hist_points)
        _, steer_heading = self._downsample_series(
            self.time_s[: self.idx + 1], steer_heading, self.max_hist_points
        )
        _, steer_from_kappa = self._downsample_series(
            self.time_s[: self.idx + 1], steer_from_kappa, self.max_hist_points
        )
        if fr_b is not None:
            steer_err_b = [fr.steer_cmd_error_deg for fr in frames_b_hist]
            steer_cart_b = [fr.steer_cmd_cartesian_deg for fr in frames_b_hist]
            steer_yawrate_b = [fr.steer_yawrate_cmd_deg for fr in frames_b_hist]
            mpc_total_b = [fr.mpc_steer_angle_deg for fr in frames_b_hist]
            lat_controller_cmd_b = [
                fr.lat_controller_cmd_before_postprocess_deg for fr in frames_b_hist
            ]
            steer_final_b = [fr.steer_cmd_final_deg for fr in frames_b_hist]
            steer_real_b = [fr.steer_real_deg for fr in frames_b_hist]
            steer_heading_b = [fr.steer_heading_error_deg for fr in frames_b_hist]
            steer_from_kappa_b = [fr.steer_from_kappa_deg for fr in frames_b_hist]
            t_b, steer_err_b = self._downsample_series(t_b_hist, steer_err_b, self.max_hist_points)
            _, steer_cart_b = self._downsample_series(t_b_hist, steer_cart_b, self.max_hist_points)
            _, steer_yawrate_b = self._downsample_series(t_b_hist, steer_yawrate_b, self.max_hist_points)
            _, mpc_total_b = self._downsample_series(t_b_hist, mpc_total_b, self.max_hist_points)
            _, lat_controller_cmd_b = self._downsample_series(
                t_b_hist, lat_controller_cmd_b, self.max_hist_points
            )
            _, steer_final_b = self._downsample_series(t_b_hist, steer_final_b, self.max_hist_points)
            _, steer_real_b = self._downsample_series(t_b_hist, steer_real_b, self.max_hist_points)
            _, steer_heading_b = self._downsample_series(t_b_hist, steer_heading_b, self.max_hist_points)
            _, steer_from_kappa_b = self._downsample_series(
                t_b_hist, steer_from_kappa_b, self.max_hist_points
            )
        else:
            t_b = []
            steer_err_b = []
            steer_cart_b = []
            steer_yawrate_b = []
            mpc_total_b = []
            lat_controller_cmd_b = []
            steer_final_b = []
            steer_real_b = []
            steer_heading_b = []
            steer_from_kappa_b = []
        line_err = self.ax_steer.plot(
            t, steer_err, label="steer_cmd_error_deg", color=COLOR_ERROR_MODEL
        )[0]
        line_cart = self.ax_steer.plot(
            t, steer_cart, label="steer_cmd_cartesian_deg", color=COLOR_CARTESIAN
        )[0]
        line_yawrate = self.ax_steer.plot(
            t, steer_yawrate, label="steer_yawrate_cmd_deg", color=COLOR_STEER_YAWRATE
        )[0]
        line_total = self.ax_steer.plot(
            t, mpc_total, label="mpc_steer_angle_deg", color=COLOR_MPC_TOTAL
        )[0]
        line_lat_cmd = self.ax_steer.plot(
            t,
            lat_controller_cmd,
            label="lat_controller_cmd_before_postprocess_deg",
            color=COLOR_SPEED,
        )[0]
        line_final = self.ax_steer.plot(
            t, steer_final, label="steer_cmd_final_deg", color=COLOR_EGO
        )[0]
        line_real = self.ax_steer.plot(
            t, steer_real, label="steer_real_deg", color=COLOR_STEER_REAL
        )[0]
        line_heading = self.ax_steer.plot(
            t, steer_heading, label="steer_heading_error_deg", color=COLOR_STEER_HEADING
        )[0]
        line_kappa = self.ax_steer.plot(
            t, steer_from_kappa, label="steer_from_kappa_deg", color=COLOR_STEER_FROM_KAPPA
        )[0]
        if t_b:
            self.ax_steer.plot(
                t_b, steer_err_b, linestyle=COMPARE_LINESTYLE, color=COLOR_ERROR_MODEL,
                alpha=COMPARE_ALPHA, label="_nolegend_"
            )[0].set_visible(self.right_line_visible["steer"]["steer_cmd_error_deg"])
            self.ax_steer.plot(
                t_b, steer_cart_b, linestyle=COMPARE_LINESTYLE, color=COLOR_CARTESIAN,
                alpha=COMPARE_ALPHA, label="_nolegend_"
            )[0].set_visible(self.right_line_visible["steer"]["steer_cmd_cartesian_deg"])
            self.ax_steer.plot(
                t_b, steer_yawrate_b, linestyle=COMPARE_LINESTYLE, color=COLOR_STEER_YAWRATE,
                alpha=COMPARE_ALPHA, label="_nolegend_"
            )[0].set_visible(self.right_line_visible["steer"]["steer_yawrate_cmd_deg"])
            self.ax_steer.plot(
                t_b, mpc_total_b, linestyle=COMPARE_LINESTYLE, color=COLOR_MPC_TOTAL,
                alpha=COMPARE_ALPHA, label="_nolegend_"
            )[0].set_visible(self.right_line_visible["steer"]["mpc_steer_angle_deg"])
            self.ax_steer.plot(
                t_b, lat_controller_cmd_b, linestyle=COMPARE_LINESTYLE, color=COLOR_SPEED,
                alpha=COMPARE_ALPHA, label="_nolegend_"
            )[0].set_visible(
                self.right_line_visible["steer"]["lat_controller_cmd_before_postprocess_deg"]
            )
            self.ax_steer.plot(
                t_b, steer_final_b, linestyle=COMPARE_LINESTYLE, color=COLOR_EGO,
                alpha=COMPARE_ALPHA, label="_nolegend_"
            )[0].set_visible(self.right_line_visible["steer"]["steer_cmd_final_deg"])
            self.ax_steer.plot(
                t_b, steer_real_b, linestyle=COMPARE_LINESTYLE, color=COLOR_STEER_REAL,
                alpha=COMPARE_ALPHA, label="_nolegend_"
            )[0].set_visible(self.right_line_visible["steer"]["steer_real_deg"])
            self.ax_steer.plot(
                t_b, steer_heading_b, linestyle=COMPARE_LINESTYLE, color=COLOR_STEER_HEADING,
                alpha=COMPARE_ALPHA, label="_nolegend_"
            )[0].set_visible(self.right_line_visible["steer"]["steer_heading_error_deg"])
            self.ax_steer.plot(
                t_b, steer_from_kappa_b, linestyle=COMPARE_LINESTYLE, color=COLOR_STEER_FROM_KAPPA,
                alpha=COMPARE_ALPHA, label="_nolegend_"
            )[0].set_visible(self.right_line_visible["steer"]["steer_from_kappa_deg"])
        line_err.set_visible(self.right_line_visible["steer"]["steer_cmd_error_deg"])
        line_cart.set_visible(self.right_line_visible["steer"]["steer_cmd_cartesian_deg"])
        line_yawrate.set_visible(self.right_line_visible["steer"]["steer_yawrate_cmd_deg"])
        line_total.set_visible(self.right_line_visible["steer"]["mpc_steer_angle_deg"])
        line_lat_cmd.set_visible(
            self.right_line_visible["steer"]["lat_controller_cmd_before_postprocess_deg"]
        )
        line_final.set_visible(self.right_line_visible["steer"]["steer_cmd_final_deg"])
        line_real.set_visible(self.right_line_visible["steer"]["steer_real_deg"])
        line_heading.set_visible(self.right_line_visible["steer"]["steer_heading_error_deg"])
        line_kappa.set_visible(self.right_line_visible["steer"]["steer_from_kappa_deg"])
        if t:
            m1 = self.ax_steer.plot(
                [t[-1]], [steer_err[-1]], "o", color=COLOR_ERROR_MODEL, ms=4
            )[0]
            m2 = self.ax_steer.plot(
                [t[-1]], [steer_cart[-1]], "o", color=COLOR_CARTESIAN, ms=4
            )[0]
            m3 = self.ax_steer.plot(
                [t[-1]], [steer_yawrate[-1]], "o", color=COLOR_STEER_YAWRATE, ms=4
            )[0]
            m4 = self.ax_steer.plot(
                [t[-1]], [mpc_total[-1]], "o", color=COLOR_MPC_TOTAL, ms=5
            )[0]
            m5 = self.ax_steer.plot(
                [t[-1]], [lat_controller_cmd[-1]], "o", color=COLOR_SPEED, ms=4
            )[0]
            m6 = self.ax_steer.plot(
                [t[-1]], [steer_final[-1]], "o", color=COLOR_EGO, ms=4
            )[0]
            m7 = self.ax_steer.plot(
                [t[-1]], [steer_real[-1]], "o", color=COLOR_STEER_REAL, ms=4
            )[0]
            m8 = self.ax_steer.plot(
                [t[-1]], [steer_heading[-1]], "o", color=COLOR_STEER_HEADING, ms=4
            )[0]
            m9 = self.ax_steer.plot(
                [t[-1]], [steer_from_kappa[-1]], "o", color=COLOR_STEER_FROM_KAPPA, ms=4
            )[0]
            m1.set_visible(self.right_line_visible["steer"]["steer_cmd_error_deg"])
            m2.set_visible(self.right_line_visible["steer"]["steer_cmd_cartesian_deg"])
            m3.set_visible(self.right_line_visible["steer"]["steer_yawrate_cmd_deg"])
            m4.set_visible(self.right_line_visible["steer"]["mpc_steer_angle_deg"])
            m5.set_visible(
                self.right_line_visible["steer"]["lat_controller_cmd_before_postprocess_deg"]
            )
            m6.set_visible(self.right_line_visible["steer"]["steer_cmd_final_deg"])
            m7.set_visible(self.right_line_visible["steer"]["steer_real_deg"])
            m8.set_visible(self.right_line_visible["steer"]["steer_heading_error_deg"])
            m9.set_visible(self.right_line_visible["steer"]["steer_from_kappa_deg"])
        if t_b:
            self.ax_steer.plot(
                [t_b[-1]], [steer_err_b[-1]], COMPARE_MARKER, color=COLOR_ERROR_MODEL, ms=4,
                alpha=COMPARE_ALPHA
            )[0].set_visible(self.right_line_visible["steer"]["steer_cmd_error_deg"])
            self.ax_steer.plot(
                [t_b[-1]], [steer_cart_b[-1]], COMPARE_MARKER, color=COLOR_CARTESIAN, ms=4,
                alpha=COMPARE_ALPHA
            )[0].set_visible(self.right_line_visible["steer"]["steer_cmd_cartesian_deg"])
            self.ax_steer.plot(
                [t_b[-1]], [steer_yawrate_b[-1]], COMPARE_MARKER, color=COLOR_STEER_YAWRATE, ms=4,
                alpha=COMPARE_ALPHA
            )[0].set_visible(self.right_line_visible["steer"]["steer_yawrate_cmd_deg"])
            self.ax_steer.plot(
                [t_b[-1]], [mpc_total_b[-1]], COMPARE_MARKER, color=COLOR_MPC_TOTAL, ms=4,
                alpha=COMPARE_ALPHA
            )[0].set_visible(self.right_line_visible["steer"]["mpc_steer_angle_deg"])
            self.ax_steer.plot(
                [t_b[-1]], [lat_controller_cmd_b[-1]], COMPARE_MARKER, color=COLOR_SPEED, ms=4,
                alpha=COMPARE_ALPHA
            )[0].set_visible(
                self.right_line_visible["steer"]["lat_controller_cmd_before_postprocess_deg"]
            )
            self.ax_steer.plot(
                [t_b[-1]], [steer_final_b[-1]], COMPARE_MARKER, color=COLOR_EGO, ms=4,
                alpha=COMPARE_ALPHA
            )[0].set_visible(self.right_line_visible["steer"]["steer_cmd_final_deg"])
            self.ax_steer.plot(
                [t_b[-1]], [steer_real_b[-1]], COMPARE_MARKER, color=COLOR_STEER_REAL, ms=4,
                alpha=COMPARE_ALPHA
            )[0].set_visible(self.right_line_visible["steer"]["steer_real_deg"])
            self.ax_steer.plot(
                [t_b[-1]], [steer_heading_b[-1]], COMPARE_MARKER, color=COLOR_STEER_HEADING, ms=4,
                alpha=COMPARE_ALPHA
            )[0].set_visible(self.right_line_visible["steer"]["steer_heading_error_deg"])
            self.ax_steer.plot(
                [t_b[-1]], [steer_from_kappa_b[-1]], COMPARE_MARKER, color=COLOR_STEER_FROM_KAPPA, ms=4,
                alpha=COMPARE_ALPHA
            )[0].set_visible(self.right_line_visible["steer"]["steer_from_kappa_deg"])
        legend = self.ax_steer.legend(loc="upper left")
        self._register_right_legend_pick(
            legend,
            "steer",
            [
                "steer_cmd_error_deg",
                "steer_cmd_cartesian_deg",
                "steer_yawrate_cmd_deg",
                "mpc_steer_angle_deg",
                "lat_controller_cmd_before_postprocess_deg",
                "steer_cmd_final_deg",
                "steer_real_deg",
                "steer_heading_error_deg",
                "steer_from_kappa_deg",
            ],
        )
        self._apply_stored_zoom(self.ax_steer, "steer")

    def _update_speed_plot(self) -> None:
        self.ax_speed.cla()
        self.ax_speed_right.cla()
        self.ax_speed.set_visible(True)
        self.ax_speed_right.set_visible(True)
        fr_b, frames_b_hist, t_b_hist, _ = self._compare_frame_info()
        self.ax_speed.set_title("speed_mps")
        self.ax_speed.set_xlabel("time [s]")
        self.ax_speed.set_ylabel("speed [m/s]")
        self.ax_speed_right.set_ylabel("")
        self.ax_speed.grid(True)
        t = self.time_s[: self.idx + 1]
        speed = [fr.speed_mps for fr in self.frames[: self.idx + 1]]
        hnp_status = [fr.hnp_status for fr in self.frames[: self.idx + 1]]
        t, speed = self._downsample_series(t, speed, self.max_hist_points)
        _, hnp_status = self._downsample_series(
            self.time_s[: self.idx + 1], hnp_status, self.max_hist_points
        )
        if fr_b is not None:
            speed_b = [fr.speed_mps for fr in frames_b_hist]
            hnp_status_b = [fr.hnp_status for fr in frames_b_hist]
            t_b, speed_b = self._downsample_series(t_b_hist, speed_b, self.max_hist_points)
            _, hnp_status_b = self._downsample_series(t_b_hist, hnp_status_b, self.max_hist_points)
        else:
            t_b, speed_b, hnp_status_b = [], [], []
        line_speed = self.ax_speed.plot(t, speed, label="speed_mps", color=COLOR_SPEED)[0]
        line_hnp = self.ax_speed_right.plot(
            t,
            hnp_status,
            "--",
            label="HNPStatus",
            color=COLOR_HNP,
            linewidth=1.2,
            alpha=0.9,
        )[0]
        if t_b:
            self.ax_speed.plot(
                t_b, speed_b, linestyle=COMPARE_LINESTYLE, color=COLOR_SPEED,
                alpha=COMPARE_ALPHA, label="_nolegend_"
            )[0].set_visible(self.right_line_visible["speed"]["speed_mps"])
            self.ax_speed_right.plot(
                t_b,
                hnp_status_b,
                linestyle=":",
                color=COLOR_HNP,
                linewidth=1.1,
                alpha=COMPARE_ALPHA,
                label="_nolegend_",
            )[0].set_visible(self.right_line_visible["speed"]["HNPStatus"])
        line_speed.set_visible(self.right_line_visible["speed"]["speed_mps"])
        line_hnp.set_visible(self.right_line_visible["speed"]["HNPStatus"])
        if t:
            marker_speed = self.ax_speed.plot(
                [t[-1]], [speed[-1]], "o", color=COLOR_SPEED, ms=5
            )[0]
            marker_hnp = self.ax_speed_right.plot(
                [t[-1]], [hnp_status[-1]], "o", color=COLOR_HNP, ms=3
            )[0]
            marker_speed.set_visible(self.right_line_visible["speed"]["speed_mps"])
            marker_hnp.set_visible(self.right_line_visible["speed"]["HNPStatus"])
        if t_b:
            self.ax_speed.plot(
                [t_b[-1]], [speed_b[-1]], COMPARE_MARKER, color=COLOR_SPEED, ms=4,
                alpha=COMPARE_ALPHA
            )[0].set_visible(self.right_line_visible["speed"]["speed_mps"])
            self.ax_speed_right.plot(
                [t_b[-1]], [hnp_status_b[-1]], COMPARE_MARKER, color=COLOR_HNP, ms=3,
                alpha=COMPARE_ALPHA
            )[0].set_visible(self.right_line_visible["speed"]["HNPStatus"])
        self.ax_speed_right.set_ylim(-0.5, 7.5)
        handles_left, labels_left = self.ax_speed.get_legend_handles_labels()
        handles_right, labels_right = self.ax_speed_right.get_legend_handles_labels()
        legend = self.ax_speed.legend(
            handles_left + handles_right, labels_left + labels_right, loc="upper left"
        )
        self._register_right_legend_pick(legend, "speed", ["speed_mps", "HNPStatus"])
        self._apply_stored_zoom(self.ax_speed, "speed")

    def _update_info_text(self) -> None:
        fr = self.frames[self.idx]
        _, _, _, idx_b = self._compare_frame_info()
        def fmt(v: float) -> str:
            return "nan" if math.isnan(v) else f"{v:.2f}"

        d_xy_ref = (
            float("nan")
            if math.isnan(fr.arc_len_xy_ref_m) or math.isnan(fr.arc_len_xy_pred_m)
            else fr.arc_len_xy_pred_m - fr.arc_len_xy_ref_m
        )
        d_e2_ref = (
            float("nan")
            if math.isnan(fr.arc_len_xy_ref_m) or math.isnan(fr.arc_len_error2xy_pred_m)
            else fr.arc_len_error2xy_pred_m - fr.arc_len_xy_ref_m
        )
        text = (
            f"view={'A+B' if self.compare_mode else 'A'}  "
            f"aspect={'equal' if self.map_equal_aspect else 'free'}  "
            f"solve_status={fr.solve_status}  iter={fr.iteration_num:.1f}  "
            f"arc[m]: ref={fmt(fr.arc_len_xy_ref_m)}  "
            f"xy_pred={fmt(fr.arc_len_xy_pred_m)}  "
            f"error2xy={fmt(fr.arc_len_error2xy_pred_m)}  "
            f"d(xy-ref)={fmt(d_xy_ref)}  "
            f"d(e2-ref)={fmt(d_e2_ref)}  "
            f"frameA={self.idx}"
            + (f"  frameB={idx_b}" if self.compare_mode and self.compare_available else "")
            + (
                f"  offsetB-A={self.compare_frame_offset}"
                if self.compare_available
                else ""
            )
            + "  "
            f"(Press R to reset view)"
        )
        self.info_text.set_text(text)

    def show(self) -> None:
        self._install_toolbar_home_hook()
        print("Controls:")
        print("  Space: Play/Pause")
        print("  Left/Right or Prev/Next: Short press = one frame")
        print("  Hold Left/Right or Prev/Next (>0.5s): Continuous reverse/forward at selected speed")
        print("  Up/Down or +/-: Increase/Decrease play speed")
        print("  SeqView button or M: Toggle right panel view mode")
        print("  XY Eq/XY Free button or A: Toggle equal/free map x-y aspect")
        print("  C or Compare button: Toggle A / A-B compare view")
        print("  Mouse wheel: Zoom in/out")
        print("  Middle mouse drag: Pan view")
        print("  Drag on any subplot (left mouse): Box zoom")
        print("  Click legend item: Toggle that curve")
        print("  R: Reset all subplot views")
        print("  1~6: Toggle planning/xy_ref/xy_pred/error_pred/error2xy_pred/ego")
        plt.show()


def main() -> int:
    parser = argparse.ArgumentParser(description="Lat MPC CSV replay tool")
    parser.add_argument("--csv", required=True, help="Path to lat_control_log.csv")
    parser.add_argument("--csv-b", help="Optional second lat_control_log.csv for A/B compare")
    parser.add_argument("--fallback-dt", type=float, default=0.01,
                        help="Fallback frame dt when wall_time_s is unavailable")
    parser.add_argument("--speed", type=float, default=1.0,
                        help="Initial play speed factor")
    args = parser.parse_args()

    csv_path = Path(args.csv)
    if not csv_path.exists():
        print(f"[ERROR] CSV not found: {csv_path}")
        return 1
    csv_path_b = None
    if args.csv_b:
        csv_path_b = Path(args.csv_b)
        if not csv_path_b.exists():
            print(f"[ERROR] CSV B not found: {csv_path_b}")
            return 1

    app = CsvReplayApp(csv_path=csv_path,
                       csv_path_b=csv_path_b,
                       fallback_dt=args.fallback_dt,
                       init_speed=args.speed)
    app.show()
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
