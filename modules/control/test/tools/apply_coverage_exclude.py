#!/usr/bin/env python3
"""Filter gcovr coverage.json according to test/coverage_exclude.txt.

Usage:
  apply_coverage_exclude.py --root <repo_root> --exclude-file <coverage_exclude.txt> \
      --input <raw_coverage.json> --output <filtered_coverage.json>
"""

import argparse
import json
import os
import re
import sys


def parse_exclude_file(path, control_dir):
    entries = []
    if not os.path.exists(path):
        return entries
    with open(path, "r", encoding="utf-8") as f:
        for lineno, raw in enumerate(f, 1):
            line = raw.split("#", 1)[0].strip()
            if not line:
                continue
            parts = line.split(None, 2)
            if len(parts) < 3:
                raise ValueError(f"{path}:{lineno}: expected '<path>:<start>-<end> <category> <reason>'")
            spec, category, reason = parts[0], parts[1], parts[2]
            if category not in ("ros", "dead"):
                raise ValueError(f"{path}:{lineno}: category must be 'ros' or 'dead', got '{category}'")
            m = re.match(r"^([^:]+):(\d+)-(\d+)$", spec)
            if not m:
                raise ValueError(f"{path}:{lineno}: invalid range spec '{spec}'")
            rel_path, start, end = m.group(1), int(m.group(2)), int(m.group(3))
            if start > end or start < 1:
                raise ValueError(f"{path}:{lineno}: invalid line numbers {start}-{end}")
            full_path = os.path.join(control_dir, rel_path)
            if not os.path.isfile(full_path):
                raise ValueError(f"{path}:{lineno}: source file not found: {full_path}")
            with open(full_path, "r", encoding="utf-8") as sf:
                src_lines = sf.readlines()
            if end > len(src_lines):
                raise ValueError(
                    f"{path}:{lineno}: end line {end} exceeds {rel_path} length {len(src_lines)}"
                )
            sig_window = "".join(src_lines[start - 1 : min(start + 2, end)])
            if "(" not in sig_window:
                raise ValueError(
                    f"{path}:{lineno}: no function signature '(' found at {rel_path}:{start}"
                )
            end_line = src_lines[end - 1].split("//", 1)[0].strip()
            if not (end_line.endswith("}") or end_line.endswith("};")):
                raise ValueError(
                    f"{path}:{lineno}: end line {rel_path}:{end} does not end with '}}': '{end_line}'"
                )
            entries.append(
                {
                    "rel_path": rel_path,
                    "repo_path": "modules/control/" + rel_path,
                    "start": start,
                    "end": end,
                    "category": category,
                    "reason": reason,
                }
            )
    return entries


def filter_coverage(data, entries):
    by_file = {}
    for e in entries:
        by_file.setdefault(e["repo_path"], []).append(e)
        by_file.setdefault(e["rel_path"], []).append(e)

    stats = {
        "ros": {"lines": 0, "functions": 0, "branches": 0},
        "dead": {"lines": 0, "functions": 0, "branches": 0},
    }

    for fobj in data.get("files", []):
        fname = fobj.get("file", "")
        normalized = fname.replace("\\", "/")
        rules = by_file.get(normalized)
        if rules is None:
            suffix = "/modules/control/"
            if suffix in normalized:
                rules = by_file.get(normalized.split(suffix, 1)[1])
            elif normalized.startswith("modules/control/"):
                rules = by_file.get(normalized[len("modules/control/"):])
        if not rules:
            continue

        new_lines = []
        for lobj in fobj.get("lines", []):
            ln = lobj["line_number"]
            matched_cat = None
            for r in rules:
                if r["start"] <= ln <= r["end"]:
                    matched_cat = r["category"]
                    break
            if matched_cat is not None:
                stats[matched_cat]["lines"] += 1
                stats[matched_cat]["branches"] += len(lobj.get("branches", []))
            else:
                new_lines.append(lobj)
        fobj["lines"] = new_lines

        new_funcs = []
        for fnobj in fobj.get("functions", []):
            ln = fnobj["lineno"]
            matched_cat = None
            for r in rules:
                if r["start"] <= ln <= r["end"]:
                    matched_cat = r["category"]
                    break
            if matched_cat is not None:
                stats[matched_cat]["functions"] += 1
            else:
                new_funcs.append(fnobj)
        fobj["functions"] = new_funcs

    return stats


def main():
    ap = argparse.ArgumentParser(description=__doc__)
    ap.add_argument("--root", required=True)
    ap.add_argument("--exclude-file", required=True)
    ap.add_argument("--input", required=True)
    ap.add_argument("--output", required=True)
    args = ap.parse_args()

    control_dir = os.path.join(args.root, "modules", "control")
    try:
        entries = parse_exclude_file(args.exclude_file, control_dir)
    except ValueError as err:
        print(f"ERROR in coverage_exclude.txt: {err}", file=sys.stderr)
        sys.exit(1)

    with open(args.input, "r", encoding="utf-8") as f:
        data = json.load(f)

    stats = filter_coverage(data, entries)

    with open(args.output, "w", encoding="utf-8") as f:
        json.dump(data, f)

    for cat in ("ros", "dead"):
        s = stats[cat]
        if s["lines"] or s["functions"] or s["branches"]:
            print(
                f"exclude[{cat}]: lines={s['lines']} functions={s['functions']} branches={s['branches']}"
            )


if __name__ == "__main__":
    main()
