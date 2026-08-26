#!/usr/bin/env python3
"""Animate tractor swept area on a spiral rear-axle path.

The reference path is the tractor rear-axle center path.  Curvature changes
smoothly from 1 / radius_start to 1 / radius_end along arc length.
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


def transform_point(pose: Pose, local_x: float, local_y: float) -> tuple[float, float]:
    c = math.cos(pose.theta)
    s = math.sin(pose.theta)
    return (
        pose.x + local_x * c - local_y * s,
        pose.y + local_x * s + local_y * c,
    )


def rectangle_polygon(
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
    return [transform_point(pose, x, y) for x, y in local]


def poly_xy(poly: list[tuple[float, float]]) -> tuple[list[float], list[float]]:
    closed = poly + [poly[0]]
    return [p[0] for p in closed], [p[1] for p in closed]


def corner_traces(
    poses: list[Pose],
    front_offset: float,
    rear_offset: float,
    width: float,
) -> list[list[tuple[float, float]]]:
    traces = [[] for _ in range(4)]
    for pose in poses:
        for idx, point in enumerate(rectangle_polygon(pose, front_offset, rear_offset, width)):
            traces[idx].append(point)
    return traces


def main() -> None:
    parser = argparse.ArgumentParser()
    parser.add_argument("--radius-start", type=float, default=500.0)
    parser.add_argument("--radius-end", type=float, default=10.0)
    parser.add_argument("--length", type=float, default=360.0)
    parser.add_argument("--samples", type=int, default=360)
    parser.add_argument("--front-offset", type=float, default=4.8)
    parser.add_argument("--rear-offset", type=float, default=1.0)
    parser.add_argument("--width", type=float, default=2.55)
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

    poses = make_spiral_path(
        args.radius_start,
        args.radius_end,
        args.length,
        args.samples,
    )
    traces = corner_traces(poses, args.front_offset, args.rear_offset, args.width)

    fig, ax = plt.subplots(figsize=(11, 8))
    fig.subplots_adjust(bottom=0.12)
    ax.set_aspect("equal", adjustable="box")
    ax.set_title("Tractor swept area: path = tractor rear axle center")
    ax.grid(True, alpha=0.25)
    ax.plot([p.x for p in poses], [p.y for p in poses], "k--", lw=1.2, label="rear axle path")

    sweep_patches: list[Polygon] = []
    footprint = Polygon(rectangle_polygon(poses[0], args.front_offset, args.rear_offset, args.width),
                        closed=True, facecolor="#ef4444", edgecolor="#991b1b",
                        alpha=0.55, lw=1.8)
    ax.add_patch(footprint)
    trace_lines = [ax.plot([], [], lw=1.0, alpha=0.7)[0] for _ in range(4)]
    status = ax.text(0.02, 0.98, "", transform=ax.transAxes, va="top", fontsize=10)

    xs = [p.x for p in poses]
    ys = [p.y for p in poses]
    margin = max(args.width, args.front_offset + args.rear_offset) * 2.0
    ax.set_xlim(min(xs) - margin, max(xs) + margin)
    ax.set_ylim(min(ys) - margin, max(ys) + margin)
    ax.legend(loc="lower right")

    def update(frame: int):
        pose = poses[frame]
        footprint.set_xy(rectangle_polygon(pose, args.front_offset, args.rear_offset, args.width))

        while sweep_patches:
            sweep_patches.pop().remove()
        start = max(0, frame - 120)
        for idx in range(start, frame + 1, max(1, args.history_step)):
            patch = Polygon(
                rectangle_polygon(poses[idx], args.front_offset, args.rear_offset, args.width),
                closed=True,
                facecolor="#f87171",
                edgecolor="none",
                alpha=0.055,
            )
            ax.add_patch(patch)
            sweep_patches.append(patch)

        for line, trace in zip(trace_lines, traces):
            visible = trace[: frame + 1]
            line.set_data([p[0] for p in visible], [p[1] for p in visible])

        status.set_text(
            f"s={pose.s:.1f} m\\nR={pose.radius:.1f} m\\n"
            f"rear axle pose=({pose.x:.1f}, {pose.y:.1f}, {math.degrees(pose.theta):.1f} deg)"
        )
        return [footprint, status, *trace_lines, *sweep_patches]

    anim = FuncAnimation(
        fig,
        update,
        frames=len(poses),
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
