#!/usr/bin/env python3
"""
Verify a downloaded pnc/alg bag by reading its metadata.yaml.

Detects the RD-version "empty data" bug (all message_count = 0) where
the .db3 file is created but contains no actual messages due to a
data-path bug in the recording software.

Usage:
    python3 verify_pnc_bag.py <bag_directory>
    python3 verify_pnc_bag.py <bag_directory>/metadata.yaml

Exit codes:
    0  bag is complete (data present)
    1  bag is empty (RD bug suspected — message_count is 0 across all topics)
    2  error (file not found, malformed metadata, etc.)

The metadata.yaml uses the standard rosbag2 layout:

    rosbag2_bagfile_information:
      duration: {nanoseconds: 119996721052}
      message_count: 70058
      starting_time: {nanoseconds_since_epoch: 1780563832002138630}
      topics_with_message_count:
        - message_count: 11376
          topic_metadata: {name: /data_interface/chassis/chassis_info, ...}
        - message_count: 0
          topic_metadata: {name: /platoon/hmi_cmd, ...}

For a healthy pnc bag you typically see ~20+ topics with data and a
duration near 120s (the standard 2-minute window). An RD-bug bag has
message_count = 0 on every topic and duration.nanoseconds = 0.
"""
import os
import sys

try:
    import yaml
except ImportError:
    print("ERROR: PyYAML not installed. Install with: sudo apt-get install -y python3-yaml",
          file=sys.stderr)
    sys.exit(2)


def main():
    if len(sys.argv) != 2:
        print("Usage: verify_pnc_bag.py <bag_dir_or_metadata.yaml>", file=sys.stderr)
        sys.exit(2)

    target = sys.argv[1]
    if os.path.isdir(target):
        meta = os.path.join(target, "metadata.yaml")
    else:
        meta = target

    if not os.path.exists(meta):
        print(f"ERROR: {meta} not found", file=sys.stderr)
        sys.exit(2)

    with open(meta, "r", encoding="utf-8") as f:
        try:
            md = yaml.safe_load(f)
        except yaml.YAMLError as e:
            print(f"ERROR: failed to parse {meta}: {e}", file=sys.stderr)
            sys.exit(2)

    info = md.get("rosbag2_bagfile_information", {})
    if not info:
        print(f"ERROR: {meta} does not look like a rosbag2 metadata file",
              file=sys.stderr)
        sys.exit(2)

    total = info.get("message_count", 0) or 0
    dur_ns = info.get("duration", {}).get("nanoseconds", 0) or 0
    dur_s = dur_ns / 1e9
    topics = info.get("topics_with_message_count", []) or []

    nonzero = [t for t in topics if (t.get("message_count", 0) or 0) > 0]
    zero = [t for t in topics if (t.get("message_count", 0) or 0) == 0]

    print(f"Path:        {os.path.dirname(meta)}")
    print(f"Duration:    {dur_s:.1f}s")
    print(f"Total msgs:  {total}")
    print(f"Topics:      {len(topics)} (with data: {len(nonzero)}, empty: {len(zero)})")

    if nonzero:
        # Print top 5 topics by message count so you can sanity-check
        # (e.g. /pnc/control, /localization/output, /data_interface/chassis/*)
        top = sorted(nonzero,
                     key=lambda t: t.get("message_count", 0),
                     reverse=True)[:5]
        print("Top topics:")
        for t in top:
            name = t.get("topic_metadata", {}).get("name", "?")
            mc = t.get("message_count", 0)
            print(f"  {mc:>6}  {name}")

    if total > 0 and len(nonzero) > 0:
        print("OK: bag is complete")
        sys.exit(0)
    else:
        print("WARN: bag is EMPTY (RD-version bug suspected — all message_count=0)")
        sys.exit(1)


if __name__ == "__main__":
    main()
