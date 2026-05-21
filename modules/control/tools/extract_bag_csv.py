#!/usr/bin/env python3
"""Extract selected rosbag2 fields to CSV using a YAML config.

This tool replaces the ad-hoc extract_pkg scripts with a config-driven flow:
- YAML owns topics, message types, output columns, field paths, and scales.
- One CSV row is emitted on each message from `row_topic`.
- Non-row topics are cached, so each row can include the latest chassis/control data.
"""

from __future__ import annotations

import argparse
from concurrent.futures import ProcessPoolExecutor, as_completed
import csv
import importlib
import math
import os
from pathlib import Path
import sys
import time
from typing import Any, Dict, Iterable, List, Mapping, Optional, Set

try:
    import yaml
except Exception as exc:  # pragma: no cover
    raise SystemExit(f"[ERROR] PyYAML import failed: {exc}")

DEFAULT_CONFIG = Path(__file__).with_name("extract_bag_default.yaml")


class ConfigError(ValueError):
    """Raised when the YAML config is invalid."""


def _load_yaml(path: Path) -> Dict[str, Any]:
    with path.open("r", encoding="utf-8") as f:
        data = yaml.safe_load(f)
    if not isinstance(data, dict):
        raise ConfigError(f"Config must be a YAML mapping: {path}")
    return data


def _default_output_path(bag_path: Path) -> Path:
    raw = str(bag_path).rstrip(os.sep)
    normalized = Path(raw)
    if normalized.suffix in {".db3", ".mcap"}:
        return normalized.with_suffix(".csv")
    return normalized / f"{normalized.name}.csv"


def _batch_output_path(root: Path, bag_path: Path) -> Path:
    root = Path(str(root).rstrip(os.sep))
    bag_path = Path(str(bag_path).rstrip(os.sep))
    if bag_path.suffix in {".db3", ".mcap"}:
        name = bag_path.stem
    else:
        name = bag_path.name
    return root / f"{name}.csv"


def _is_storage_file(path: Path) -> bool:
    return path.is_file() and path.suffix in {".db3", ".mcap"}


def _is_bag_dir(path: Path) -> bool:
    if not path.is_dir():
        return False
    if (path / "metadata.yaml").is_file():
        return True
    return len(list(path.glob("*.db3"))) + len(list(path.glob("*.mcap"))) == 1


def _is_bag_path(path: Path) -> bool:
    return _is_storage_file(path) or _is_bag_dir(path)


def _discover_bag_paths(root: Path) -> List[Path]:
    """Discover rosbag paths under root.

    A directory with metadata.yaml is treated as one bag and is not searched
    deeper, which avoids extracting split storage files twice.
    """
    if not root.exists():
        raise FileNotFoundError(f"bag path does not exist: {root}")
    if root.is_file():
        if _is_storage_file(root):
            return [root]
        raise ConfigError(f"bag file must be .db3 or .mcap: {root}")
    if _is_bag_dir(root):
        return [root]

    discovered: List[Path] = []

    def visit(directory: Path) -> None:
        if _is_bag_dir(directory):
            discovered.append(directory)
            return
        for child in sorted(directory.iterdir()):
            if child.is_dir():
                visit(child)
            elif _is_storage_file(child):
                discovered.append(child)

    visit(root)
    return discovered


def _resolve_bag_uri(bag_path: Path) -> Path:
    """Return a rosbag2 URI that rosbag2_py can open, with friendly checks."""
    if not bag_path.exists():
        raise FileNotFoundError(f"bag path does not exist: {bag_path}")

    if bag_path.is_file():
        if bag_path.suffix not in {".db3", ".mcap"}:
            raise ConfigError(f"bag file must be .db3 or .mcap: {bag_path}")
        return bag_path

    if (bag_path / "metadata.yaml").is_file():
        return bag_path

    candidates = sorted(
        path for suffix in ("*.db3", "*.mcap") for path in bag_path.glob(suffix)
    )
    if len(candidates) == 1:
        return candidates[0]
    if len(candidates) > 1:
        names = ", ".join(str(path) for path in candidates[:8])
        raise ConfigError(
            "bag directory has no metadata.yaml and contains multiple storage files; "
            f"please pass one explicitly with --bag. Candidates: {names}"
        )

    raise ConfigError(
        "bag directory has no metadata.yaml and no .db3/.mcap files: "
        f"{bag_path}"
    )


def _storage_id_from_metadata(bag_dir: Path) -> Optional[str]:
    metadata_path = bag_dir / "metadata.yaml"
    if not metadata_path.is_file():
        return None

    metadata = _load_yaml(metadata_path)
    bag_info = metadata.get("rosbag2_bagfile_information", {})
    if not isinstance(bag_info, dict):
        return None
    storage_id = bag_info.get("storage_identifier")
    return str(storage_id) if storage_id else None


def _relative_files_from_metadata(bag_dir: Path) -> List[Path]:
    metadata_path = bag_dir / "metadata.yaml"
    if not metadata_path.is_file():
        return []

    metadata = _load_yaml(metadata_path)
    bag_info = metadata.get("rosbag2_bagfile_information", {})
    if not isinstance(bag_info, dict):
        return []

    paths = bag_info.get("relative_file_paths", [])
    if not isinstance(paths, list):
        return []
    return [bag_dir / str(path) for path in paths]


def _storage_id_for_uri(config: Mapping[str, Any], bag_path: Path, bag_uri: Path) -> str:
    configured = str(config.get("storage_id", "auto"))
    if configured and configured != "auto":
        return configured

    if bag_path.is_dir():
        storage_id = _storage_id_from_metadata(bag_path)
        if storage_id:
            return storage_id

    if bag_uri.suffix == ".mcap":
        return "mcap"
    if bag_uri.suffix == ".db3":
        return "sqlite3"

    storage_id = _storage_id_from_metadata(bag_uri)
    return storage_id or "sqlite3"


def _storage_id_for_storage_file(storage_path: Path, fallback: str) -> str:
    if storage_path.suffix == ".mcap":
        return "mcap"
    if storage_path.suffix == ".db3":
        return "sqlite3"
    return fallback


def _format_duration(seconds: float) -> str:
    hours = int(seconds // 3600)
    minutes = int((seconds % 3600) // 60)
    secs = seconds % 60
    if hours:
        return f"{hours:d}:{minutes:02d}:{secs:04.1f}"
    return f"{minutes:d}:{secs:04.1f}"


def _candidate_storage_uris(bag_path: Path, bag_uri: Path) -> List[Path]:
    candidates = [bag_uri]
    if bag_path.is_dir():
        candidates.extend(_relative_files_from_metadata(bag_path))
        candidates.extend(sorted(bag_path.glob("*.db3")))
        candidates.extend(sorted(bag_path.glob("*.mcap")))

    deduped: List[Path] = []
    seen: Set[str] = set()
    for candidate in candidates:
        key = str(candidate)
        if key in seen:
            continue
        seen.add(key)
        deduped.append(candidate)
    return deduped


def _get_by_path(obj: Any, path: str) -> Any:
    value = obj
    for part in path.split("."):
        if not part:
            continue
        if isinstance(value, Mapping):
            value = value[part]
        else:
            value = getattr(value, part)
    return value


def _values_by_path(obj: Any, path: str) -> List[Any]:
    values = [obj]
    for part in path.split("."):
        if not part:
            continue
        next_values: List[Any] = []
        for value in values:
            if value is None:
                continue
            if isinstance(value, Mapping):
                child = value.get(part)
            else:
                child = getattr(value, part)
            if isinstance(child, (list, tuple)):
                next_values.extend(child)
            else:
                next_values.append(child)
        values = next_values
    return values


def _numeric_values_by_path(obj: Any, path: str) -> List[float]:
    values = []
    for value in _values_by_path(obj, path):
        try:
            number = float(value)
        except Exception:
            continue
        if math.isfinite(number):
            values.append(number)
    return values


def _first_by_path(obj: Any, path: str, default: Any = "") -> Any:
    values = _values_by_path(obj, path)
    return values[0] if values else default


def _count_by_path(obj: Any, path: str) -> int:
    return len(_values_by_path(obj, path))


def _max_abs_by_path(obj: Any, path: str, default: float = float("nan")) -> float:
    values = _numeric_values_by_path(obj, path)
    return max((abs(value) for value in values), default=default)


def _mean_abs_by_path(obj: Any, path: str, default: float = float("nan")) -> float:
    values = _numeric_values_by_path(obj, path)
    if not values:
        return default
    return sum(abs(value) for value in values) / len(values)


def _value_at_relative_time(
    obj: Any,
    value_path: str,
    time_path: str = "trajectory_point.relative_time",
    target_time: float = 0.0,
    tolerance: float = 0.001,
    default: float = float("nan"),
) -> Any:
    values = _values_by_path(obj, value_path)
    times = _numeric_values_by_path(obj, time_path)
    count = min(len(values), len(times))
    if count <= 0:
        return default

    best_idx = min(range(count), key=lambda idx: abs(times[idx] - target_time))
    if abs(times[best_idx] - target_time) > tolerance:
        return default
    return values[best_idx]


def _topic_value(topics: Mapping[str, Any], topic_key: str, path: str, default: Any = float("nan")) -> Any:
    if topic_key not in topics:
        return default
    try:
        return _get_by_path(topics[topic_key], path)
    except Exception:
        return default


def _message_class(type_name: str) -> Any:
    try:
        from rosidl_runtime_py.utilities import get_message

        return get_message(type_name)
    except Exception:
        pass

    normalized = type_name.replace("/msg/", ".msg.").replace("/", ".")
    module_name, class_name = normalized.rsplit(".", 1)
    module = importlib.import_module(module_name)
    return getattr(module, class_name)


def _safe_eval(expr: str, msg: Any, topics: Mapping[str, Any]) -> Any:
    # Expressions are intended for light unit conversion or combining cached fields.
    safe_globals = {
        "__builtins__": {},
        "abs": abs,
        "count_by_path": _count_by_path,
        "first_by_path": _first_by_path,
        "float": float,
        "int": int,
        "math": math,
        "max": max,
        "max_abs_by_path": _max_abs_by_path,
        "mean_abs_by_path": _mean_abs_by_path,
        "min": min,
        "topic_value": _topic_value,
        "value_at_relative_time": _value_at_relative_time,
        "values_by_path": _values_by_path,
    }
    safe_locals = {"msg": msg, "topics": topics}
    return eval(expr, safe_globals, safe_locals)  # noqa: S307 - local YAML tool config


def _column_value(column: Mapping[str, Any], topics: Mapping[str, Any]) -> Any:
    topic_key = column.get("topic")
    if not topic_key:
        raise ConfigError(f"Column missing topic: {column}")
    if topic_key not in topics:
        return ""

    msg = topics[topic_key]
    if "expr" in column:
        value = _safe_eval(str(column["expr"]), msg, topics)
    elif "path" in column:
        value = _get_by_path(msg, str(column["path"]))
    else:
        raise ConfigError(f"Column must define path or expr: {column}")

    if "scale" in column:
        value = value * column["scale"]
    if "offset" in column:
        value = value + column["offset"]
    return value


def _validate_config(config: Mapping[str, Any]) -> None:
    topics = config.get("topics")
    columns = config.get("columns")
    row_topic = config.get("row_topic")
    if not isinstance(topics, dict) or not topics:
        raise ConfigError("Config requires a non-empty 'topics' mapping")
    if not isinstance(columns, list) or not columns:
        raise ConfigError("Config requires a non-empty 'columns' list")
    if row_topic not in topics:
        raise ConfigError(f"row_topic '{row_topic}' is not present in topics")

    for key, topic in topics.items():
        if not isinstance(topic, dict) or not topic.get("name") or not topic.get("type"):
            raise ConfigError(f"Topic '{key}' must define name and type")
    for column in columns:
        if not isinstance(column, dict) or not column.get("name"):
            raise ConfigError(f"Invalid column entry: {column}")
        if column.get("topic") not in topics:
            raise ConfigError(f"Column '{column.get('name')}' references unknown topic")


def _iter_with_progress(reader: Any, enable_progress: bool) -> Iterable[Any]:
    if not enable_progress:
        while reader.has_next():
            yield reader.read_next()
        return

    try:
        from tqdm import tqdm
    except Exception:
        print("[WARN] tqdm is not installed; progress bar disabled.", file=sys.stderr)
        while reader.has_next():
            yield reader.read_next()
        return

    with tqdm(desc="extracting", unit="msg", ncols=80) as pbar:
        while reader.has_next():
            yield reader.read_next()
            pbar.update(1)


def extract_bag(config: Mapping[str, Any], bag_path: Path, output_path: Path, progress: bool) -> int:
    try:
        from rclpy.serialization import deserialize_message
        from rosbag2_py import ConverterOptions, SequentialReader, StorageOptions
    except Exception as exc:  # pragma: no cover
        raise RuntimeError(
            "ROS2 rosbag dependencies import failed. "
            f"Please source the ROS2 workspace first. Detail: {exc}"
        ) from exc

    _validate_config(config)
    bag_uri = _resolve_bag_uri(bag_path)
    storage_id = _storage_id_for_uri(config, bag_path, bag_uri)

    topics_cfg: Mapping[str, Mapping[str, str]] = config["topics"]
    columns: List[Mapping[str, Any]] = config["columns"]
    row_topic_key = str(config["row_topic"])
    required_topics: Set[str] = set(config.get("required_topics", [row_topic_key]))

    topic_by_name = {str(topic["name"]): key for key, topic in topics_cfg.items()}
    msg_classes = {key: _message_class(str(topic["type"])) for key, topic in topics_cfg.items()}
    row_topic_name = str(topics_cfg[row_topic_key]["name"])

    converter_options = ConverterOptions(
        input_serialization_format=str(config.get("input_serialization_format", "cdr")),
        output_serialization_format=str(config.get("output_serialization_format", "cdr")),
    )

    reader = SequentialReader()
    opened_uri: Optional[Path] = None
    opened_storage_id = storage_id
    open_errors: List[str] = []
    for candidate_uri in _candidate_storage_uris(bag_path, bag_uri):
        candidate_storage_id = _storage_id_for_storage_file(candidate_uri, storage_id)
        storage_options = StorageOptions(
            uri=str(candidate_uri),
            storage_id=candidate_storage_id,
        )
        try:
            reader.open(storage_options, converter_options)
            opened_uri = candidate_uri
            opened_storage_id = candidate_storage_id
            break
        except Exception as exc:
            open_errors.append(
                f"uri={candidate_uri}, storage_id={candidate_storage_id}, error={exc}"
            )

    if opened_uri is None:
        details = " | ".join(open_errors)
        raise RuntimeError(
            "failed to open rosbag storage after trying candidate URIs. "
            f"{details}. Check whether the rosbag storage plugin is installed."
        )

    output_path.parent.mkdir(parents=True, exist_ok=True)
    cached_msgs: Dict[str, Any] = {}
    rows = 0
    skipped_rows = 0

    with output_path.open("w", newline="", encoding="utf-8") as f:
        writer = csv.writer(f)
        writer.writerow([str(column["name"]) for column in columns])

        for topic_name, payload, _bag_time in _iter_with_progress(reader, progress):
            topic_key = topic_by_name.get(topic_name)
            if topic_key is None:
                continue

            msg = deserialize_message(payload, msg_classes[topic_key])
            cached_msgs[topic_key] = msg

            if topic_name != row_topic_name:
                continue
            if not required_topics.issubset(cached_msgs.keys()):
                skipped_rows += 1
                continue

            writer.writerow([_column_value(column, cached_msgs) for column in columns])
            rows += 1

    print(f"[INFO] bag: {bag_path}")
    if opened_uri != bag_path:
        print(f"[INFO] rosbag storage uri: {opened_uri}")
    print(f"[INFO] storage_id: {opened_storage_id}")
    print(f"[INFO] csv: {output_path}")
    print(f"[INFO] rows: {rows}")
    if skipped_rows:
        print(f"[INFO] skipped row_topic messages before required caches were ready: {skipped_rows}")
    return rows


def _extract_one_job(job: Any) -> Dict[str, Any]:
    config, bag_path_str, output_path_str, progress = job
    bag_path = Path(bag_path_str)
    output_path = Path(output_path_str)
    rows = extract_bag(config, bag_path, output_path, progress)
    return {
        "bag": str(bag_path),
        "output": str(output_path),
        "rows": rows,
    }


def _parse_args() -> argparse.Namespace:
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument(
        "--bag",
        "--bag-path",
        dest="bag_path",
        required=True,
        help="rosbag2 directory/file, or a directory containing multiple rosbags",
    )
    parser.add_argument("--config", default=str(DEFAULT_CONFIG), help="YAML extraction config")
    parser.add_argument("--output", "--csv-output", dest="output", default="", help="CSV output path")
    parser.add_argument(
        "--jobs",
        type=int,
        default=1,
        help="parallel extraction workers for batch mode; 1 means sequential, 0 means os.cpu_count()",
    )
    parser.add_argument(
        "--progress",
        dest="progress",
        action="store_true",
        default=True,
        help="show tqdm progress by message count (default: enabled)",
    )
    parser.add_argument(
        "--no-progress",
        dest="progress",
        action="store_false",
        help="disable tqdm progress output",
    )
    parser.add_argument(
        "--force",
        action="store_true",
        help="overwrite existing non-empty CSV outputs instead of skipping them",
    )
    return parser.parse_args()


def main() -> int:
    args = _parse_args()
    bag_path = Path(args.bag_path)
    config_path = Path(args.config)

    try:
        started_at = time.monotonic()
        config = _load_yaml(config_path)
        bag_paths = _discover_bag_paths(bag_path)
        if not bag_paths:
            raise ConfigError(f"no rosbag directories or storage files found under: {bag_path}")
        if args.output and len(bag_paths) > 1:
            raise ConfigError("--output can only be used when --bag resolves to one rosbag")
        if args.jobs < 0:
            raise ConfigError("--jobs must be >= 0")

        print(f"[INFO] discovered bags: {len(bag_paths)}")
        jobs = []
        skipped_existing = 0
        for current_bag in bag_paths:
            if args.output:
                output_path = Path(args.output)
            elif len(bag_paths) > 1:
                output_path = _batch_output_path(bag_path, current_bag)
            else:
                output_path = _default_output_path(current_bag)
            if output_path.is_file() and output_path.stat().st_size > 0 and not args.force:
                skipped_existing += 1
                print(f"[INFO] skip existing csv: {output_path}")
                continue
            jobs.append((config, str(current_bag), str(output_path), args.progress))

        if not jobs:
            print(f"[INFO] skipped existing csv files: {skipped_existing}")
            print("[INFO] no bags need extraction")
            print(f"[INFO] total elapsed: {_format_duration(time.monotonic() - started_at)}")
            return 0

        worker_count = args.jobs
        if worker_count == 0:
            worker_count = os.cpu_count() or 1
        worker_count = max(1, min(worker_count, len(jobs)))

        total_rows = 0
        failed = 0
        if worker_count == 1:
            for index, job in enumerate(jobs, start=1):
                current_bag = job[1]
                print(f"[INFO] extracting {index}/{len(jobs)}: {current_bag}")
                try:
                    result = _extract_one_job(job)
                    total_rows += int(result["rows"])
                except Exception as exc:
                    failed += 1
                    print(f"[ERROR] failed bag: {current_bag}: {exc}", file=sys.stderr)
                    if len(jobs) == 1:
                        raise
        else:
            print(f"[INFO] parallel jobs: {worker_count}")
            # Multiple tqdm bars from child processes interleave badly, so batch
            # parallel mode reports progress per completed bag.
            parallel_jobs = [
                (job[0], job[1], job[2], False)
                for job in jobs
            ]
            with ProcessPoolExecutor(max_workers=worker_count) as executor:
                future_to_bag = {
                    executor.submit(_extract_one_job, job): job[1]
                    for job in parallel_jobs
                }
                completed = 0
                for future in as_completed(future_to_bag):
                    current_bag = future_to_bag[future]
                    completed += 1
                    try:
                        result = future.result()
                        rows = int(result["rows"])
                        total_rows += rows
                        print(
                            f"[INFO] completed {completed}/{len(jobs)}: "
                            f"{result['bag']} -> {result['output']} rows={rows}"
                        )
                    except Exception as exc:
                        failed += 1
                        print(
                            f"[ERROR] failed {completed}/{len(jobs)}: {current_bag}: {exc}",
                            file=sys.stderr,
                        )

        print(f"[INFO] batch rows: {total_rows}")
        if skipped_existing:
            print(f"[INFO] skipped existing csv files: {skipped_existing}")
        print(f"[INFO] total elapsed: {_format_duration(time.monotonic() - started_at)}")
        if failed:
            print(f"[ERROR] failed bags: {failed}", file=sys.stderr)
            return 1
    except ConfigError as exc:
        print(f"[ERROR] Invalid config: {exc}", file=sys.stderr)
        return 2
    except Exception as exc:
        print(f"[ERROR] Extraction failed: {exc}", file=sys.stderr)
        return 1
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
