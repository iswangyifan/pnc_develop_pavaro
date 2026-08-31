#!/usr/bin/env python3
import argparse
import json
from pathlib import Path


def task_duration_ms(frame, task_name):
    for item in frame.get("task_trace", []):
        if item.get("name") == task_name:
            return float(item.get("duration_ms") or 0.0)
    return 0.0


def main():
    parser = argparse.ArgumentParser(
        description="Summarize OccCollisionTask timing from debug jsonl.")
    parser.add_argument("jsonl", type=Path)
    parser.add_argument("--top", type=int, default=20)
    parser.add_argument("--threshold-ms", type=float, default=50.0)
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
            duration = task_duration_ms(frame, "OccCollisionTask")
            if duration < args.threshold_ms:
                continue
            rows.append((duration, line_no, frame, frame.get("occ_collision", {})))

    rows.sort(reverse=True, key=lambda item: item[0])
    print(f"frames={len(rows)} top={min(args.top, len(rows))}")
    for duration, line_no, frame, occ in rows[:args.top]:
        print(
            f"line={line_no} frame={frame.get('frame_index')} "
            f"ts={frame.get('timestamp_sec')} duration_ms={duration:.3f} "
            f"evaluated={occ.get('evaluated')}"
        )
        print(
            "  counts "
            f"raw_occ={occ.get('raw_occ_polygon_count')} "
            f"valid_occ={occ.get('valid_occ_polygon_count')} "
            f"dynamic_occ={occ.get('dynamic_occ_polygon_count')} "
            f"traj={occ.get('trajectory_point_count')} "
            f"segments={occ.get('checked_segment_count')} "
            f"pairs={occ.get('checked_pair_count')} "
            f"buf_dist={occ.get('buffered_precise_distance_count')} "
            f"body_dist={occ.get('body_precise_distance_count')} "
            f"stop_seg={occ.get('stop_corridor_segment_check_count')} "
            f"stop_dist={occ.get('stop_corridor_precise_distance_count')} "
            f"candidates={occ.get('candidate_update_count')}"
        )
        print(
            "  ms "
            f"build_occ={occ.get('build_occ_polygons_ms', 0.0):.3f} "
            f"collect_traj={occ.get('collect_trajectory_ms', 0.0):.3f} "
            f"swept={occ.get('swept_polygon_build_ms', 0.0):.3f} "
            f"project={occ.get('occ_projection_ms', 0.0):.3f} "
            f"buffered={occ.get('buffered_distance_ms', 0.0):.3f} "
            f"body={occ.get('body_distance_ms', 0.0):.3f} "
            f"stop_corridor={occ.get('stop_corridor_distance_ms', 0.0):.3f}"
        )


if __name__ == "__main__":
    main()
