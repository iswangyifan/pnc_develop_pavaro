#!/usr/bin/env python3

import argparse
import csv
import json
import math
import os
from collections import Counter, defaultdict


INF_LIMIT = 1.0e8


def finite_number(value):
    if isinstance(value, (int, float)) and math.isfinite(value):
        return float(value)
    return None


def finite_metric(value):
    number = finite_number(value)
    if number is None or abs(number) >= INF_LIMIT:
        return None
    return number


def severity_rank(severity):
    return {
        "NONE": 0,
        "WARNING": 1,
        "IMMINENT": 2,
        "CRITICAL": 3,
    }.get(str(severity), -1)


def percentile(sorted_values, ratio):
    if not sorted_values:
        return None
    if len(sorted_values) == 1:
        return sorted_values[0]
    pos = ratio * (len(sorted_values) - 1)
    lower = int(math.floor(pos))
    upper = int(math.ceil(pos))
    if lower == upper:
        return sorted_values[lower]
    weight = pos - lower
    return sorted_values[lower] * (1.0 - weight) + sorted_values[upper] * weight


def metric_summary(values):
    clean = sorted(value for value in values if value is not None)
    if not clean:
        return {
            "count": 0,
            "min": None,
            "p10": None,
            "p50": None,
            "p90": None,
            "max": None,
            "mean": None,
        }
    return {
        "count": len(clean),
        "min": clean[0],
        "p10": percentile(clean, 0.10),
        "p50": percentile(clean, 0.50),
        "p90": percentile(clean, 0.90),
        "max": clean[-1],
        "mean": sum(clean) / len(clean),
    }


def format_metric(value, digits=3):
    if value is None:
        return "-"
    return f"{value:.{digits}f}"


def print_table(title, headers, rows):
    print("")
    print(title)
    if not rows:
        print("  (empty)")
        return
    widths = [len(header) for header in headers]
    for row in rows:
        for i, value in enumerate(row):
            widths[i] = max(widths[i], len(str(value)))
    line = "  " + "  ".join(header.ljust(widths[i]) for i, header in enumerate(headers))
    print(line)
    print("  " + "  ".join("-" * width for width in widths))
    for row in rows:
        print("  " + "  ".join(str(value).ljust(widths[i]) for i, value in enumerate(row)))


def action_signature(frame):
    action = frame.get("action") or {}
    if action.get("emergency_brake"):
        return "EMERGENCY_BRAKE"
    if action.get("emergency_steering"):
        return "EMERGENCY_STEER"
    if action.get("decelerate_isvalid"):
        return "DECEL"
    if action.get("steering_isvalid"):
        return "STEER"
    return "NONE"


def load_frames(path):
    frames = []
    bad_lines = []
    with open(path, "r", encoding="utf-8") as stream:
        for line_no, line in enumerate(stream, 1):
            text = line.strip()
            if not text:
                continue
            try:
                frames.append(json.loads(text))
            except json.JSONDecodeError as error:
                bad_lines.append((line_no, str(error)))
    return frames, bad_lines


def update_run_stats(run_stats, key, frame_index):
    state = run_stats.setdefault(
        key,
        {
            "current_start": None,
            "current_end": None,
            "max_start": None,
            "max_end": None,
            "max_len": 0,
        },
    )
    if state["current_end"] is None or frame_index != state["current_end"] + 1:
        state["current_start"] = frame_index
        state["current_end"] = frame_index
    else:
        state["current_end"] = frame_index
    current_len = state["current_end"] - state["current_start"] + 1
    if current_len > state["max_len"]:
        state["max_len"] = current_len
        state["max_start"] = state["current_start"]
        state["max_end"] = state["current_end"]


def analyze(frames):
    result = {
        "frame_count": len(frames),
        "timestamp_min": None,
        "timestamp_max": None,
        "risk_by_source_severity": Counter(),
        "risk_by_source_action": Counter(),
        "evidence_by_source_severity": Counter(),
        "evidence_actions": Counter(),
        "evidence_distance": defaultdict(list),
        "evidence_ttc": defaultdict(list),
        "event_by_source_trigger_severity": Counter(),
        "event_overlap": Counter(),
        "event_clearance": defaultdict(list),
        "event_body_clearance": defaultdict(list),
        "event_buffered_clearance": defaultdict(list),
        "event_stop_corridor_clearance": defaultdict(list),
        "event_time": defaultdict(list),
        "critical_samples": [],
        "run_stats": {},
    }

    timestamps = []
    for frame in frames:
        frame_index = int(frame.get("frame_index") or 0)
        timestamp = finite_number(frame.get("timestamp_sec"))
        if timestamp is not None:
            timestamps.append(timestamp)

        risk = frame.get("risk") or {}
        source = str(risk.get("source") or "NONE")
        severity = str(risk.get("severity") or "NONE")
        action = action_signature(frame)
        result["risk_by_source_severity"][(source, severity)] += 1
        result["risk_by_source_action"][(source, action)] += 1
        if severity != "NONE":
            update_run_stats(result["run_stats"], (source, severity), frame_index)

        evidence_sources = {}
        evidences = frame.get("risk_evidences") or []
        for evidence in evidences:
            evidence_source = str(evidence.get("source") or "UNKNOWN")
            evidence_severity = str(evidence.get("severity") or "UNKNOWN")
            evidence_id = str(evidence.get("evidence_id") or "")
            if evidence_id:
                evidence_sources[evidence_id] = evidence_source
            evidence_key = (evidence_source, evidence_severity)
            result["evidence_by_source_severity"][evidence_key] += 1
            result["evidence_distance"][evidence_key].append(
                finite_metric(evidence.get("distance_m"))
            )
            result["evidence_ttc"][evidence_key].append(
                finite_metric(evidence.get("ttc_sec"))
            )
        selected_trajectory = frame.get("selected_trajectory") or {}
        if selected_trajectory.get("valid") is True:
            evidence_source = str(
                selected_trajectory.get("source") or "UNKNOWN"
            )
            trajectory_type = str(
                selected_trajectory.get("type") or "UNKNOWN"
            )
            result["evidence_actions"][
                (evidence_source, trajectory_type)
            ] += 1

        for event in frame.get("collision_events") or []:
            if event.get("valid") is False:
                continue
            event_source = str(event.get("source") or "UNKNOWN")
            trigger_type = str(event.get("trigger_type") or "UNKNOWN")
            event_severity = str(event.get("severity") or "UNKNOWN")
            event_key = (event_source, trigger_type, event_severity)
            metric_key = (event_source, trigger_type)
            result["event_by_source_trigger_severity"][event_key] += 1
            result["event_overlap"][(event_source, trigger_type, bool(event.get("overlap")))] += 1
            result["event_clearance"][metric_key].append(
                finite_metric(event.get("clearance_m"))
            )
            result["event_body_clearance"][metric_key].append(
                finite_metric(event.get("body_clearance_m"))
            )
            result["event_buffered_clearance"][metric_key].append(
                finite_metric(event.get("buffered_clearance_m"))
            )
            result["event_stop_corridor_clearance"][metric_key].append(
                finite_metric(event.get("stop_corridor_clearance_m"))
            )
            result["event_time"][metric_key].append(
                finite_metric(event.get("ttc_sec"))
            )
            if event_severity == "CRITICAL":
                result["critical_samples"].append(
                    {
                        "frame": frame_index,
                        "source": event_source,
                        "trigger": trigger_type,
                        "clearance": finite_metric(event.get("clearance_m")),
                        "body": finite_metric(event.get("body_clearance_m")),
                        "buffered": finite_metric(event.get("buffered_clearance_m")),
                        "stop": finite_metric(event.get("stop_corridor_clearance_m")),
                        "time": finite_metric(event.get("ttc_sec")),
                        "reason": str(event.get("reason") or risk.get("reason") or ""),
                    }
                )

    if timestamps:
        result["timestamp_min"] = min(timestamps)
        result["timestamp_max"] = max(timestamps)
    result["critical_samples"].sort(
        key=lambda item: (
            999.0 if item["body"] is None else item["body"],
            item["frame"],
        )
    )
    return result


def write_csv(prefix, name, headers, rows):
    path = f"{prefix}_{name}.csv"
    directory = os.path.dirname(path)
    if directory:
        os.makedirs(directory, exist_ok=True)
    with open(path, "w", encoding="utf-8", newline="") as stream:
        writer = csv.writer(stream)
        writer.writerow(headers)
        writer.writerows(rows)
    print(f"wrote {path}")


def build_rows(result):
    risk_rows = [
        [source, severity, count]
        for (source, severity), count in sorted(
            result["risk_by_source_severity"].items(),
            key=lambda item: (item[0][0], severity_rank(item[0][1]), item[0][1]),
        )
    ]
    action_rows = [
        [source, action, count]
        for (source, action), count in sorted(result["risk_by_source_action"].items())
    ]
    evidence_rows = []
    for key, count in sorted(
        result["evidence_by_source_severity"].items(),
        key=lambda item: (item[0][0], severity_rank(item[0][1]), item[0][1]),
    ):
        distance = metric_summary(result["evidence_distance"][key])
        ttc = metric_summary(result["evidence_ttc"][key])
        evidence_rows.append(
            [
                key[0],
                key[1],
                count,
                format_metric(distance["min"]),
                format_metric(distance["p50"]),
                format_metric(distance["p90"]),
                format_metric(ttc["min"]),
                format_metric(ttc["p50"]),
                format_metric(ttc["p90"]),
            ]
        )
    event_rows = []
    event_keys = sorted(
        {key[:2] for key in result["event_by_source_trigger_severity"].keys()}
    )
    for source, trigger in event_keys:
        severity_counts = {
            severity: result["event_by_source_trigger_severity"][
                (source, trigger, severity)
            ]
            for severity in ["WARNING", "IMMINENT", "CRITICAL", "UNKNOWN"]
        }
        clearance = metric_summary(result["event_clearance"][(source, trigger)])
        body = metric_summary(result["event_body_clearance"][(source, trigger)])
        buffered = metric_summary(
            result["event_buffered_clearance"][(source, trigger)]
        )
        stop = metric_summary(
            result["event_stop_corridor_clearance"][(source, trigger)]
        )
        event_time = metric_summary(result["event_time"][(source, trigger)])
        overlap = result["event_overlap"][(source, trigger, True)]
        no_overlap = result["event_overlap"][(source, trigger, False)]
        event_rows.append(
            [
                source,
                trigger,
                severity_counts["WARNING"],
                severity_counts["IMMINENT"],
                severity_counts["CRITICAL"],
                overlap,
                no_overlap,
                format_metric(clearance["p50"]),
                format_metric(body["p50"]),
                format_metric(buffered["p50"]),
                format_metric(stop["p50"]),
                format_metric(event_time["p50"]),
            ]
        )
    run_rows = []
    for (source, severity), state in sorted(result["run_stats"].items()):
        run_rows.append(
            [
                source,
                severity,
                state["max_len"],
                state["max_start"],
                state["max_end"],
            ]
        )
    sample_rows = [
        [
            sample["frame"],
            sample["source"],
            sample["trigger"],
            format_metric(sample["clearance"]),
            format_metric(sample["body"]),
            format_metric(sample["buffered"]),
            format_metric(sample["stop"]),
            format_metric(sample["time"]),
            sample["reason"][:140],
        ]
        for sample in result["critical_samples"][:20]
    ]
    return risk_rows, action_rows, evidence_rows, event_rows, run_rows, sample_rows


def main():
    parser = argparse.ArgumentParser(
        description="Analyze SafetyGuardian debug_frame JSONL risk distribution."
    )
    parser.add_argument("--input", "-i", required=True, help="debug_frame JSONL file")
    parser.add_argument(
        "--csv-prefix",
        default="",
        help="write machine-readable CSV tables with this path prefix",
    )
    args = parser.parse_args()

    frames, bad_lines = load_frames(args.input)
    result = analyze(frames)
    risk_rows, action_rows, evidence_rows, event_rows, run_rows, sample_rows = build_rows(
        result
    )

    print(f"SafetyGuardian debug analysis: {args.input}")
    print(f"frames: {result['frame_count']}")
    if result["timestamp_min"] is not None and result["timestamp_max"] is not None:
        duration = result["timestamp_max"] - result["timestamp_min"]
        print(
            "time range: "
            f"{result['timestamp_min']:.6f} -> {result['timestamp_max']:.6f} "
            f"({duration:.3f}s)"
        )
    if bad_lines:
        print(f"bad json lines: {len(bad_lines)}")
        for line_no, error in bad_lines[:5]:
            print(f"  line {line_no}: {error}")

    print_table("Frame risk by source/severity", ["source", "severity", "frames"], risk_rows)
    print_table("Frame action by source", ["source", "action", "frames"], action_rows)
    print_table(
        "Evidence metrics",
        [
            "source",
            "severity",
            "count",
            "dist_min",
            "dist_p50",
            "dist_p90",
            "ttc_min",
            "ttc_p50",
            "ttc_p90",
        ],
        evidence_rows,
    )
    print_table(
        "Collision event metrics",
        [
            "source",
            "trigger",
            "warn",
            "immin",
            "crit",
            "overlap",
            "no_overlap",
            "clear_p50",
            "body_p50",
            "buffer_p50",
            "stop_p50",
            "time_p50",
        ],
        event_rows,
    )
    print_table(
        "Longest continuous risk runs",
        ["source", "severity", "max_frames", "start", "end"],
        run_rows,
    )
    print_table(
        "Critical event samples",
        [
            "frame",
            "source",
            "trigger",
            "clear",
            "body",
            "buffer",
            "stop",
            "time",
            "reason",
        ],
        sample_rows,
    )

    if args.csv_prefix:
        write_csv(args.csv_prefix, "risk", ["source", "severity", "frames"], risk_rows)
        write_csv(args.csv_prefix, "actions", ["source", "action", "frames"], action_rows)
        write_csv(
            args.csv_prefix,
            "evidence",
            [
                "source",
                "severity",
                "count",
                "dist_min",
                "dist_p50",
                "dist_p90",
                "ttc_min",
                "ttc_p50",
                "ttc_p90",
            ],
            evidence_rows,
        )
        write_csv(
            args.csv_prefix,
            "events",
            [
                "source",
                "trigger",
                "warning",
                "imminent",
                "critical",
                "overlap",
                "no_overlap",
                "clearance_p50",
                "body_p50",
                "buffered_p50",
                "stop_corridor_p50",
                "time_p50",
            ],
            event_rows,
        )
        write_csv(
            args.csv_prefix,
            "runs",
            ["source", "severity", "max_frames", "start", "end"],
            run_rows,
        )
        write_csv(
            args.csv_prefix,
            "critical_samples",
            [
                "frame",
                "source",
                "trigger",
                "clearance",
                "body_clearance",
                "buffered_clearance",
                "stop_corridor_clearance",
                "time",
                "reason",
            ],
            sample_rows,
        )


if __name__ == "__main__":
    main()
