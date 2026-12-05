"""Verify Rollio LeRobot v2.1 robot rows and RGB video timing without robot hardware."""

import argparse
import json
import math
import struct
import subprocess
import sys
from bisect import bisect_right
from itertools import combinations, groupby, pairwise
from pathlib import Path

import pyarrow.parquet as pq


def stats_us(values):
    if not values:
        return None
    ordered = sorted(values)
    return {
        key: ordered[math.ceil(p * len(ordered)) - 1] / 1000
        for key, p in (("median_ms", 0.5), ("p95_ms", 0.95), ("max_ms", 1))
    }


def compare_stream(times, values, actual, timeline, width, limit_ms, dtype="float64"):
    if any(a > b for a, b in pairwise(times)):
        raise ValueError("raw timestamps out of order")
    if any(len(v) != width or not all(map(math.isfinite, v)) for v in values + actual):
        raise ValueError("invalid stream dimensions or nonfinite values")
    selected, ages = [], []
    mismatches = 0
    for t, row in zip(timeline, actual, strict=True):
        index = bisect_right(times, t) - 1
        selected.append(times[index] if index >= 0 else None)
        if index >= 0:
            ages.append(t - times[index])
            expected = values[index]
            if dtype == "float32":
                expected = [struct.unpack("f", struct.pack("f", x))[0] for x in expected]
            mismatches += row != expected
    metrics = {
        "samples": len(times),
        "frames_without_prior": len(timeline) - len(ages),
        "row_value_mismatch": mismatches,
        "age": stats_us(ages),
        "frames_over_age_limit": sum(age > limit_ms * 1000 for age in ages),
    }
    return metrics, selected


def video_metrics(path, timeline, feature, max_gap_ms, *, warning_gap_ms, duration_us):
    result = subprocess.run(
        [
            "ffprobe",
            "-v",
            "error",
            "-select_streams",
            "v:0",
            "-show_frames",
            "-show_streams",
            "-show_entries",
            "frame=best_effort_timestamp_time:stream=width,height",
            "-of",
            "json",
            str(path),
        ],
        check=True,
        capture_output=True,
        text=True,
        timeout=120,
    )
    data = json.loads(result.stdout)
    times = [round(float(f["best_effort_timestamp_time"]) * 1e6) for f in data["frames"]]
    if not times or not all(math.isfinite(t) for t in times):
        raise ValueError(f"{path}: no finite video timestamps")
    if any(a >= b for a, b in pairwise(times)):
        raise ValueError(f"{path}: video PTS not strictly increasing")
    stream = data["streams"][0]
    shape = feature["shape"]
    geometry_ok = stream["width"] == shape[1] and stream["height"] == shape[0]
    distances = []
    for t in timeline:
        i = bisect_right(times, t)
        distances.append(min(abs(t - times[j]) for j in (i - 1, i) if 0 <= j < len(times)))
    gaps = [b - a for a, b in pairwise(times)]
    gap_count = 0
    gap_examples = []
    for a, b in pairwise(times):
        if b - a > warning_gap_ms * 1000:
            gap_count += 1
            if len(gap_examples) < 20:
                gap_examples.append(
                    {"start_ms": a / 1000, "end_ms": b / 1000, "gap_ms": (b - a) / 1000}
                )
    # The MP4 edit list may quantize PTS to milliseconds. Keep this tolerance
    # separate from the 100 ms coverage threshold; do not rebase each camera.
    tolerance_us = 1000
    before_start = sum(t < -tolerance_us for t in times)
    after_stop = (
        sum(t > duration_us + tolerance_us for t in times)
        if duration_us is not None
        else None
    )
    # PTS are relative to the shared controller start, not independently rebased here.
    bad = sum(d > max_gap_ms * 1000 for d in distances)
    passed = geometry_ok and bad == 0 and all(g <= max_gap_ms * 1000 for g in gaps)
    return {
        "frames": len(times),
        "first_pts_ms": times[0] / 1000,
        "last_pts_ms": times[-1] / 1000,
        "geometry_matches": geometry_ok,
        "nearest_frame_distance": stats_us(distances),
        "frame_gap": stats_us(gaps),
        "frame_gaps_over_warning_limit": gap_count,
        "frame_gap_examples": gap_examples,
        "frames_before_start": before_start,
        "frames_after_stop": after_stop,
        "last_pts_minus_stop_ms": (times[-1] - duration_us) / 1000
        if duration_us is not None
        else None,
        "rows_without_nearby_video": bad,
        "passed": passed,
    }


def read_episode_records(dataset):
    path = dataset / "meta/episodes.jsonl"
    if not path.is_file():
        return None
    records = {}
    for line in path.read_text().splitlines():
        if not line.strip():
            continue
        record = json.loads(line)
        index = record.get("episode_index")
        if isinstance(index, bool) or not isinstance(index, int) or index < 0 or index in records:
            raise ValueError("episode metadata has invalid or duplicate episode_index")
        records[index] = record
    return records


def episode_window(record, rows):
    if record is None:
        return None
    if "length" in record and record["length"] != rows:
        raise ValueError("episode metadata length disagrees with parquet")
    start = record.get("controller_start_us")
    stop = record.get("controller_stop_us")
    if start is None or stop is None:
        return None
    if any(isinstance(v, bool) or not isinstance(v, int) for v in (start, stop)) or stop < start:
        raise ValueError("invalid controller episode window")
    return stop - start


def raw_stream_metrics(raw, duration_us):
    metrics = {}
    for path in sorted(raw.glob("*.parquet")):
        times = pq.read_table(path, columns=["timestamp_us_rel"])["timestamp_us_rel"].to_pylist()
        if any(isinstance(t, bool) or not isinstance(t, int) for t in times):
            raise ValueError(f"invalid raw timestamp in {path.name}")
        metrics[path.stem] = {
            "samples": len(times),
            "out_of_order": sum(a > b for a, b in pairwise(times)),
            "samples_before_start": sum(t < 0 for t in times),
            "samples_after_stop": sum(t > duration_us for t in times)
            if duration_us is not None
            else None,
        }
    return metrics


def check(
    dataset, episode, max_age_ms=15, max_skew_ms=10, max_other_age_ms=100, max_video_gap_ms=100
):
    dataset = Path(dataset)
    info = json.loads((dataset / "meta/info.json").read_text())
    if info.get("codebase_version") not in (None, "v2.1"):
        raise ValueError("this checker supports Rollio LeRobot v2.1 layout")
    if not isinstance(info.get("fps"), int) or info["fps"] <= 0:
        raise ValueError("dataset fps must be a positive integer")
    if not isinstance(info.get("chunks_size"), int) or info["chunks_size"] <= 0:
        raise ValueError("dataset chunks_size must be a positive integer")
    chunk = episode // info["chunks_size"]
    stem = f"episode_{episode:06}"
    table = pq.read_table(dataset / f"data/chunk-{chunk:03}/{stem}.parquet")
    raw = dataset / f"raw/chunk-{chunk:03}/{stem}"
    rows = table.num_rows
    if not rows:
        raise ValueError("episode has no frames")
    records = read_episode_records(dataset)
    if records is not None and episode not in records:
        raise ValueError(f"episode {episode} missing from metadata")
    record = records[episode] if records is not None else {}
    duration_us = episode_window(record, rows)
    timeline = [math.floor(t * 1e6 + 0.5) for t in table["timestamp"].to_pylist()]
    if timeline != [math.floor(i * (1e6 / info["fps"]) + 0.5) for i in range(rows)]:
        raise ValueError("timestamps differ from configured frame grid")
    training_offset_us = record.get(
        "training_start_us", record.get("controller_start_us", 0)
    ) - record.get("controller_start_us", 0)
    raw_timeline = [t + training_offset_us for t in timeline]
    aligned_export = record.get("alignment_version") == 1
    video_duration_us = duration_us
    if aligned_export and duration_us is not None:
        video_duration_us -= training_offset_us
    report = {
        "training_offset_us": training_offset_us,
        "episode": episode,
        "frames": rows,
        "fps": info["fps"],
        "streams": {},
        "joint_feedback_skew": {},
        "videos": {},
        "duration_ms": duration_us / 1000 if duration_us is not None else None,
    }
    warnings = []
    if duration_us is None:
        warnings.append("controller episode window unavailable; stop boundaries not verified")
    elif any(t < 0 or t > duration_us for t in raw_timeline):
        warnings.append("training rows extend outside the controller episode window")
    report["raw_streams"] = raw_stream_metrics(raw, duration_us)
    for name, metrics in report["raw_streams"].items():
        if metrics["out_of_order"]:
            warnings.append(f"{name}: raw timestamps are out of order")
        if metrics["samples_after_stop"]:
            warnings.append(f"{name}: raw samples extend past controller stop")
    streams = []
    features = info["features"]
    if "action" in features:
        names = features["action"]["names"]
        actions = table["action"].to_pylist()
        if any(len(a) != len(names) for a in actions):
            raise ValueError("action rows disagree with metadata")
        # Names encode channel.record_name.index; no side, robot or DOF assumptions.
        offset = 0
        seen = set()
        for key, group in groupby(names, lambda n: n.rsplit(".", 1)[0]):
            group = list(group)
            if key in seen or group != [f"{key}.{i}" for i in range(len(group))]:
                raise ValueError("action metadata must group each stream in index order")
            seen.add(key)
            channel, kind = key.rsplit(".", 1)
            width = len(group)
            streams.append(
                (channel, kind, width, [r[offset : offset + width] for r in actions], False)
            )
            offset += width
    for name, feature in features.items():
        if name.startswith("observation.state."):
            channel, kind = name[len("observation.state.") :].rsplit(".", 1)
            streams.append((channel, kind, feature["shape"][0], table[name].to_pylist(), True))
    joint_times = {}
    passed = True
    if "observation.state" in features:
        state_spec = features["observation.state"]
        expected = [[] for _ in range(rows)]
        for key, group in groupby(state_spec["names"], lambda n: n.rsplit("/", 1)[0]):
            width = len(list(group))
            channel, kind = key.rsplit("/", 1)
            column = f"observation.state.{channel.replace('/', '__')}.{kind}"
            for dest, values in zip(expected, table[column].to_pylist(), strict=True):
                if len(values) != width:
                    raise ValueError("unified state names disagree with source width")
                dest.extend(struct.unpack("f", struct.pack("f", x))[0] for x in values)
        report["unified_state_matches"] = expected == table["observation.state"].to_pylist()
        passed &= report["unified_state_matches"]
    if aligned_export:
        audit = json.loads((raw / "alignment.json").read_text())
        sources = json.loads((raw / "camera_sources.json").read_text())
        target_times = [record["controller_start_us"] + t for t in raw_timeline]
        if audit["target_timestamps_us"] != target_times or audit["row_count"] != rows:
            raise ValueError("alignment manifest disagrees with training timeline")
        report["source_cameras"] = {}
        expected_cameras = {
            key.removeprefix("observation.images.").replace("__", "/")
            for key, feature in features.items()
            if key.startswith("observation.images.") and feature["dtype"] == "video"
        }
        if set(audit["cameras"]) != expected_cameras or set(sources) != expected_cameras:
            raise ValueError("source camera manifest does not cover every training camera")
        for channel, selected in audit["cameras"].items():
            frames = sources[channel]["frames"]
            indices = selected["source_indices"]
            all_times = [frame["timestamp_us"] for frame in frames]
            if any(a >= b for a, b in pairwise(all_times)):
                raise ValueError("source camera timestamps are not strictly increasing")
            expected_indices = [bisect_right(all_times, t) - 1 for t in target_times]
            if indices != expected_indices or any(i < 0 for i in indices):
                raise ValueError("camera selection is not the latest causal source frame")
            source_times = [frames[i]["timestamp_us"] for i in indices]
            ages = [t - source for t, source in zip(target_times, source_times, strict=True)]
            valid = (
                len(indices) == rows
                and source_times == selected["source_timestamps_us"]
                and ages == selected["age_us"]
                and all(0 <= age <= audit["camera_max_age_ms"] * 1000 for age in ages)
            )
            report["source_cameras"][channel] = {"age": stats_us(ages), "passed": valid}
            passed &= valid
    for channel, kind, width, actual, observation in streams:
        if any(c in channel + kind for c in ("/", "\\")) or ".." in channel + kind:
            raise ValueError("invalid metadata stream name")
        data = pq.read_table(raw / f"{channel}__{kind}.parquet")
        limit = max_age_ms if observation and kind == "joint_position" else max_other_age_ms
        metrics, selected = compare_stream(
            data["timestamp_us_rel"].to_pylist(),
            data["values"].to_pylist(),
            actual,
            raw_timeline,
            width,
            limit,
            features["action"].get("dtype", "float64") if not observation else "float64",
        )
        report["streams"][f"{channel}/{kind}"] = metrics
        passed &= all(
            metrics[k] == 0
            for k in ("frames_without_prior", "row_value_mismatch", "frames_over_age_limit")
        )
        if observation and kind == "joint_position":
            joint_times[channel] = selected
    for a, b in combinations(joint_times, 2):
        skews = [
            abs(x - y)
            for x, y in zip(joint_times[a], joint_times[b], strict=True)
            if x is not None and y is not None
        ]
        over = sum(s > max_skew_ms * 1000 for s in skews)
        report["joint_feedback_skew"][f"{a} <-> {b}"] = {
            "paired_frames": len(skews),
            "frames_over_limit": over,
            "skew": stats_us(skews),
        }
        passed &= over == 0 and len(skews) == rows
    for name, feature in features.items():
        if name.startswith("observation.images.") and feature["dtype"] == "video":
            channel = name[len("observation.images.") :]
            if "/" in channel or "\\" in channel or ".." in channel:
                raise ValueError("invalid camera feature name")
            template = info.get("video_path", "")
            if "{video_key}" in template and "{episode_index" in template:
                candidates = [
                    dataset
                    / template.format(
                        episode_chunk=chunk,
                        chunk_index=chunk,
                        episode_index=episode,
                        video_key=name,
                    )
                ]
                candidates = [path for path in candidates if path.is_file()]
            else:
                # Read older Rollio layouts for diagnosis as well.
                candidates = list(
                    (dataset / f"videos/chunk-{chunk:03}" / channel).glob(f"{stem}.*")
                )
            if len(candidates) != 1:
                raise ValueError(f"{channel}: expected one recorded video, found {len(candidates)}")
            metrics = video_metrics(
                candidates[0], timeline, feature, max_video_gap_ms,
                warning_gap_ms=1500 / info["fps"], duration_us=video_duration_us,
            )
            if aligned_export:
                metrics["pts_match_training_grid"] = (
                    metrics["frames"] == rows and metrics["nearest_frame_distance"]["max_ms"] <= 0.1
                )
                metrics["passed"] &= metrics["pts_match_training_grid"]
            report["videos"][channel] = metrics
            passed &= metrics["passed"]
            if metrics["frame_gaps_over_warning_limit"]:
                warnings.append(f"{channel}: video has a gap exceeding 1.5 frame periods")
            if metrics["frames_before_start"] or metrics["frames_after_stop"]:
                warnings.append(f"{channel}: video frames extend outside the controller window")
    if not streams and not report["videos"]:
        raise ValueError("no supported robot or video features")
    report["limits_ms"] = {
        "joint_feedback_age": max_age_ms,
        "joint_feedback_skew": max_skew_ms,
        "other_stream_age": max_other_age_ms,
        "video_gap": max_video_gap_ms,
        "video_gap_warning": 1500 / info["fps"],
        "video_window_tolerance": 1,
    }
    report["alignment_passed"] = passed
    report["warnings"] = warnings
    report["technical_status"] = "failed" if not passed else "review" if warnings else "passed"
    report["passed"] = passed and not warnings
    return report


def check_all(dataset, **limits):
    dataset = Path(dataset)
    records = read_episode_records(dataset)
    if not records:
        raise ValueError("batch audit requires a nonempty meta/episodes.jsonl")
    info = json.loads((dataset / "meta/info.json").read_text())
    warnings = []
    if "total_episodes" in info and info["total_episodes"] != len(records):
        warnings.append("total_episodes disagrees with episode metadata")
    if sorted(records) != list(range(len(records))):
        warnings.append("episode IDs are not contiguous from zero")
    reports = []
    for episode in sorted(records):
        try:
            reports.append(check(dataset, episode, **limits))
        except (OSError, ValueError, KeyError, subprocess.SubprocessError) as exc:
            reports.append({
                "episode": episode, "passed": False, "technical_status": "failed",
                "error": str(exc),
            })
    return {
        "dataset": str(dataset),
        "episodes_checked": len(reports),
        "status_counts": {
            status: sum(report["technical_status"] == status for report in reports)
            for status in ("passed", "review", "failed")
        },
        "dataset_warnings": warnings,
        "passed": not warnings and all(report["passed"] for report in reports),
        "episodes": reports,
    }


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("dataset", type=Path)
    selection = parser.add_mutually_exclusive_group()
    selection.add_argument("--episode", type=int)
    selection.add_argument("--all", action="store_true", help="audit every episode in metadata")
    parser.add_argument("--max-age-ms", type=float, default=15)
    parser.add_argument("--max-skew-ms", type=float, default=10)
    parser.add_argument("--max-other-age-ms", type=float, default=100)
    parser.add_argument("--max-video-gap-ms", type=float, default=100)
    args = parser.parse_args()
    if (args.episode is not None and args.episode < 0) or not all(
        math.isfinite(v) and v >= 0
        for v in (args.max_age_ms, args.max_skew_ms, args.max_other_age_ms, args.max_video_gap_ms)
    ):
        parser.error("episode and thresholds must be finite and nonnegative")
    try:
        limits = {
            "max_age_ms": args.max_age_ms,
            "max_skew_ms": args.max_skew_ms,
            "max_other_age_ms": args.max_other_age_ms,
            "max_video_gap_ms": args.max_video_gap_ms,
        }
        report = check_all(args.dataset, **limits) if args.all else check(
            args.dataset, args.episode if args.episode is not None else 0, **limits
        )
    except (OSError, ValueError, KeyError, subprocess.SubprocessError) as exc:
        print(f"Cannot verify episode: {exc}", file=sys.stderr)
        return 1
    print(json.dumps(report, indent=2))
    return 0 if report["passed"] else 1


if __name__ == "__main__":
    sys.exit(main())
