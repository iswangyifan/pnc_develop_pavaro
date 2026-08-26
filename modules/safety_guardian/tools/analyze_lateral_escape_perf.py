#!/usr/bin/env python3
import argparse
import json
from pathlib import Path


def task_duration_ms(frame, task_name):
    for item in frame.get("task_trace", []):
        if item.get("name") == task_name:
            return float(item.get("duration_ms") or 0.0)
    return 0.0


def side_summary(side):
    return {
        "eval": side.get("evaluation_count", 0),
        "swept": side.get("swept_polygon_build_ms", 0.0),
        "lane": side.get("lane_check_ms", 0.0),
        "obs": side.get("obstacle_clearance_ms", 0.0),
        "path": side.get("avoidance_path_build_ms", 0.0),
        "lane_precise": side.get("lane_precise_distance_count", 0),
        "obs_precise": side.get("obstacle_precise_distance_count", 0),
        "valid": side.get("valid", False),
        "shift": side.get("lateral_shift_m", 0.0),
        "blocked": side.get("blocked_reason", ""),
    }


def main():
    parser = argparse.ArgumentParser(
        description="Summarize trajectory-search timing from debug jsonl.")
    parser.add_argument("jsonl", type=Path)
    parser.add_argument("--top", type=int, default=20)
    parser.add_argument("--threshold-ms", type=float, default=80.0)
    args = parser.parse_args()

    rows = []
    with args.jsonl.open("r", errors="ignore") as stream:
        for line_no, line in enumerate(stream, 1):
            line = line.strip()
            if not line:
                continue
            try:
                frame = json.loads(line)
            except json.JSONDecodeError:
                continue
            lateral = frame.get("lateral_escape", {})
            duration = task_duration_ms(
                frame, "ResponseActionTask/TrajectorySearchTask")
            if duration < args.threshold_ms and not lateral.get("evaluated"):
                continue
            rows.append((duration, line_no, frame, lateral))

    rows.sort(reverse=True, key=lambda item: item[0])
    print(f"frames={len(rows)} top={min(args.top, len(rows))}")
    for duration, line_no, frame, lateral in rows[:args.top]:
        left = side_summary(lateral.get("left", {}))
        right = side_summary(lateral.get("right", {}))
        print(
            f"line={line_no} frame={frame.get('frame_index')} "
            f"ts={frame.get('timestamp_sec')} duration_ms={duration:.3f} "
            f"eval={lateral.get('evaluated')} selected={lateral.get('selected_direction')}"
        )
        print(
            "  counts "
            f"traj={lateral.get('trajectory_point_count')} "
            f"search_traj={lateral.get('search_trajectory_point_count')} "
            f"obs={lateral.get('obstacle_polygon_count')} "
            f"filtered_obs={lateral.get('filtered_obstacle_polygon_count')} "
            f"lanes={lateral.get('lane_line_count')}"
        )
        print(
            "  prep_ms "
            f"collect_traj={lateral.get('collect_trajectory_ms', 0.0):.3f} "
            f"build_search_traj={lateral.get('build_search_trajectory_ms', 0.0):.3f} "
            f"collect_obs={lateral.get('collect_obstacles_ms', 0.0):.3f} "
            f"filter_obs={lateral.get('filter_obstacles_ms', 0.0):.3f}"
        )
        for name, side in (("left", left), ("right", right)):
            print(
                f"  {name} search_ms={lateral.get(name + '_search_ms', 0.0):.3f} "
                f"eval={side['eval']} swept_ms={side['swept']:.3f} "
                f"lane_ms={side['lane']:.3f} obs_ms={side['obs']:.3f} "
                f"path_ms={side['path']:.3f} lane_precise={side['lane_precise']} "
                f"obs_precise={side['obs_precise']} valid={side['valid']} "
                f"shift={side['shift']} blocked={side['blocked']}"
            )


if __name__ == "__main__":
    main()
