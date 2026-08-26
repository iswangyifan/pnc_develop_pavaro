#!/usr/bin/env python3
"""Animate tractor-trailer swept area on a spiral tractor rear-axle path.

The reference path is the tractor rear-axle center path.  Trailer heading is
integrated from hitch motion using a simple low-speed articulation model.
"""

import argparse
import math
from dataclasses import dataclass


@dataclass
class Pose:
    x: float
    y: float
    theta: float
    s: float
    radius: float


@dataclass
class RigPose:
    tractor: Pose
    hitch_x: float
    hitch_y: float
    trailer_axle_x: float
    trailer_axle_y: float
    trailer_theta: float


def wrap_angle(angle: float) -> float:
    return math.atan2(math.sin(angle), math.cos(angle))


def make_spiral_path(
    radius_start: float,
    radius_end: float,
    length: float,
    samples: int,
) -> list[Pose]:
    ds = length / max(1, samples - 1)
    k0 = 1.0 / max(1.0e-6, radius_start)
    k1 = 1.0 / max(1.0e-6, radius_end)
    x = 0.0
    y = 0.0
    theta = 0.0
    poses: list[Pose] = []
    for i in range(samples):
        ratio = i / max(1, samples - 1)
        kappa = k0 + (k1 - k0) * ratio
        radius = 1.0 / max(1.0e-9, abs(kappa))
        s = i * ds
        poses.append(Pose(x=x, y=y, theta=theta, s=s, radius=radius))
        theta = wrap_angle(theta + kappa * ds)
        x += math.cos(theta) * ds
        y += math.sin(theta) * ds
    return poses


def transform_xy(
    x: float,
    y: float,
    theta: float,
    local_x: float,
    local_y: float,
) -> tuple[float, float]:
    c = math.cos(theta)
    s = math.sin(theta)
    return x + local_x * c - local_y * s, y + local_x * s + local_y * c


def tractor_rect(
    pose: Pose,
    front_offset: float,
    rear_offset: float,
    width: float,
) -> list[tuple[float, float]]:
    half_w = width * 0.5
    local = [
        (front_offset, half_w),
        (front_offset, -half_w),
        (-rear_offset, -half_w),
        (-rear_offset, half_w),
    ]
    return [transform_xy(pose.x, pose.y, pose.theta, x, y) for x, y in local]


def trailer_rect(
    axle_x: float,
    axle_y: float,
    theta: float,
    front_offset: float,
    rear_offset: float,
    width: float,
) -> list[tuple[float, float]]:
    half_w = width * 0.5
    local = [
        (front_offset, half_w),
        (front_offset, -half_w),
        (-rear_offset, -half_w),
        (-rear_offset, half_w),
    ]
    return [transform_xy(axle_x, axle_y, theta, x, y) for x, y in local]


def integrate_trailer(
    tractor_poses: list[Pose],
    hitch_offset_from_rear_axle: float,
    hitch_to_trailer_axle: float,
) -> list[RigPose]:
    rig: list[RigPose] = []
    trailer_theta = tractor_poses[0].theta
    prev_hitch: tuple[float, float] | None = None

    for pose in tractor_poses:
        hitch_x, hitch_y = transform_xy(
            pose.x, pose.y, pose.theta, -hitch_offset_from_rear_axle, 0.0
        )
        if prev_hitch is not None:
            dx = hitch_x - prev_hitch[0]
            dy = hitch_y - prev_hitch[1]
            ds_hitch = math.hypot(dx, dy)
            if ds_hitch > 1.0e-6:
                hitch_heading = math.atan2(dy, dx)
                trailer_theta = wrap_angle(
                    trailer_theta
                    + ds_hitch
                    / max(1.0e-6, hitch_to_trailer_axle)
                    * math.sin(wrap_angle(hitch_heading - trailer_theta))
                )
        trailer_axle_x = hitch_x - hitch_to_trailer_axle * math.cos(trailer_theta)
        trailer_axle_y = hitch_y - hitch_to_trailer_axle * math.sin(trailer_theta)
        rig.append(
            RigPose(
                tractor=pose,
                hitch_x=hitch_x,
                hitch_y=hitch_y,
                trailer_axle_x=trailer_axle_x,
                trailer_axle_y=trailer_axle_y,
                trailer_theta=trailer_theta,
            )
        )
        prev_hitch = (hitch_x, hitch_y)
    return rig


def corner_traces(polys: list[list[tuple[float, float]]]) -> list[list[tuple[float, float]]]:
    traces = [[] for _ in range(4)]
    for poly in polys:
        for idx, point in enumerate(poly):
            traces[idx].append(point)
    return traces


def main() -> None:
    parser = argparse.ArgumentParser()
    parser.add_argument("--radius-start", type=float, default=500.0)
    parser.add_argument("--radius-end", type=float, default=10.0)
    parser.add_argument("--length", type=float, default=360.0)
    parser.add_argument("--samples", type=int, default=360)
    parser.add_argument("--tractor-front-offset", type=float, default=4.8)
    parser.add_argument("--tractor-rear-offset", type=float, default=1.0)
    parser.add_argument("--tractor-width", type=float, default=2.55)
    parser.add_argument("--hitch-offset-from-rear-axle", type=float, default=0.8)
    parser.add_argument("--hitch-to-trailer-axle", type=float, default=7.8)
    parser.add_argument("--trailer-front-offset", type=float, default=8.8)
    parser.add_argument("--trailer-rear-offset", type=float, default=3.4)
    parser.add_argument("--trailer-width", type=float, default=2.55)
    parser.add_argument("--interval-ms", type=int, default=35)
    parser.add_argument("--history-step", type=int, default=6)
    args = parser.parse_args()

    try:
        import matplotlib.pyplot as plt
        from matplotlib.animation import FuncAnimation
        from matplotlib.patches import Polygon
        from matplotlib.widgets import Button
    except ModuleNotFoundError as exc:
        raise SystemExit(
            "matplotlib is required for this interactive demo. "
            "Install it in your Python environment, then run this script again."
        ) from exc

    tractor_path = make_spiral_path(
        args.radius_start,
        args.radius_end,
        args.length,
        args.samples,
    )
    rig_path = integrate_trailer(
        tractor_path,
        args.hitch_offset_from_rear_axle,
        args.hitch_to_trailer_axle,
    )
    tractor_polys = [
        tractor_rect(
            rig.tractor,
            args.tractor_front_offset,
            args.tractor_rear_offset,
            args.tractor_width,
        )
        for rig in rig_path
    ]
    trailer_polys = [
        trailer_rect(
            rig.trailer_axle_x,
            rig.trailer_axle_y,
            rig.trailer_theta,
            args.trailer_front_offset,
            args.trailer_rear_offset,
            args.trailer_width,
        )
        for rig in rig_path
    ]
    tractor_traces = corner_traces(tractor_polys)
    trailer_traces = corner_traces(trailer_polys)

    fig, ax = plt.subplots(figsize=(12, 8))
    fig.subplots_adjust(bottom=0.12)
    ax.set_aspect("equal", adjustable="box")
    ax.set_title("Tractor-trailer swept area: path = tractor rear axle center")
    ax.grid(True, alpha=0.25)
    ax.plot(
        [p.x for p in tractor_path],
        [p.y for p in tractor_path],
        "k--",
        lw=1.2,
        label="tractor rear axle path",
    )

    tractor_patch = Polygon(tractor_polys[0], closed=True, facecolor="#ef4444",
                            edgecolor="#991b1b", alpha=0.55, lw=1.8)
    trailer_patch = Polygon(trailer_polys[0], closed=True, facecolor="#3b82f6",
                            edgecolor="#1d4ed8", alpha=0.52, lw=1.8)
    ax.add_patch(tractor_patch)
    ax.add_patch(trailer_patch)
    hitch_line, = ax.plot([], [], color="#334155", lw=1.6, label="hitch link")
    tractor_trace_lines = [ax.plot([], [], color="#dc2626", lw=1.0, alpha=0.65)[0] for _ in range(4)]
    trailer_trace_lines = [ax.plot([], [], color="#2563eb", lw=1.1, alpha=0.75)[0] for _ in range(4)]
    sweep_patches: list[Polygon] = []
    status = ax.text(0.02, 0.98, "", transform=ax.transAxes, va="top", fontsize=10)

    all_x = [p.x for p in tractor_path] + [rig.trailer_axle_x for rig in rig_path]
    all_y = [p.y for p in tractor_path] + [rig.trailer_axle_y for rig in rig_path]
    margin = max(args.trailer_front_offset + args.trailer_rear_offset, 10.0)
    ax.set_xlim(min(all_x) - margin, max(all_x) + margin)
    ax.set_ylim(min(all_y) - margin, max(all_y) + margin)
    ax.legend(loc="lower right")

    def update(frame: int):
        rig = rig_path[frame]
        tractor_patch.set_xy(tractor_polys[frame])
        trailer_patch.set_xy(trailer_polys[frame])
        hitch_line.set_data(
            [rig.hitch_x, rig.trailer_axle_x],
            [rig.hitch_y, rig.trailer_axle_y],
        )

        while sweep_patches:
            sweep_patches.pop().remove()
        start = max(0, frame - 120)
        for idx in range(start, frame + 1, max(1, args.history_step)):
            t_patch = Polygon(tractor_polys[idx], closed=True, facecolor="#f87171",
                              edgecolor="none", alpha=0.045)
            r_patch = Polygon(trailer_polys[idx], closed=True, facecolor="#60a5fa",
                              edgecolor="none", alpha=0.045)
            ax.add_patch(t_patch)
            ax.add_patch(r_patch)
            sweep_patches.extend([t_patch, r_patch])

        for line, trace in zip(tractor_trace_lines, tractor_traces):
            visible = trace[: frame + 1]
            line.set_data([p[0] for p in visible], [p[1] for p in visible])
        for line, trace in zip(trailer_trace_lines, trailer_traces):
            visible = trace[: frame + 1]
            line.set_data([p[0] for p in visible], [p[1] for p in visible])

        articulation = math.degrees(wrap_angle(rig.tractor.theta - rig.trailer_theta))
        status.set_text(
            f"s={rig.tractor.s:.1f} m\\nR={rig.tractor.radius:.1f} m\\n"
            f"tractor yaw={math.degrees(rig.tractor.theta):.1f} deg\\n"
            f"trailer yaw={math.degrees(rig.trailer_theta):.1f} deg\\n"
            f"articulation={articulation:.1f} deg"
        )
        return [
            tractor_patch,
            trailer_patch,
            hitch_line,
            status,
            *tractor_trace_lines,
            *trailer_trace_lines,
            *sweep_patches,
        ]

    anim = FuncAnimation(
        fig,
        update,
        frames=len(rig_path),
        interval=args.interval_ms,
        blit=False,
        repeat=True,
    )
    is_running = {"value": True}
    button_ax = fig.add_axes([0.43, 0.03, 0.14, 0.055])
    play_button = Button(button_ax, "Pause")

    def toggle_play(_event):
        if is_running["value"]:
            anim.event_source.stop()
            play_button.label.set_text("Play")
            is_running["value"] = False
        else:
            anim.event_source.start()
            play_button.label.set_text("Pause")
            is_running["value"] = True
        fig.canvas.draw_idle()

    play_button.on_clicked(toggle_play)
    plt.show()


if __name__ == "__main__":
    main()
