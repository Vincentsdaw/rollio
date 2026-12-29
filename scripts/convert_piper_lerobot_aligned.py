"""Rebuild a legacy dual-PiPER LeRobot v2.1 dataset in a NEW directory.

Requires Python 3.11+, NumPy and PyArrow. Full alignment also needs PyAV with libx264. Original MP4
presentation times approximate camera capture times relative to controller
start. Never rebase individual cameras or claim measured exposure timing.
"""
import argparse
from concurrent.futures import ProcessPoolExecutor
from fractions import Fraction
from itertools import groupby
import json
import multiprocessing
from pathlib import Path
import shutil
import tempfile
import tomllib

import numpy as np
import pyarrow as pa
import pyarrow.parquet as pq


DEFAULT_CONFIG = Path(__file__).resolve().parents[1] / "config/xrobot-piper-dual.toml"
TIME_SOURCE = "estimated_controller_start_plus_legacy_mp4_pts"
STATE_FIELDS = [f"piper_{side}/{kind}" for side in ("left", "right")
                for kind in ("arm/joint_position", "gripper/parallel_position")]


def write_json(path, obj):
    path.write_text(json.dumps(obj, ensure_ascii=False, allow_nan=False) + "\n", encoding="utf-8")


def select(times, source, max_ms, key):
    if len(source) == 0 or np.any(np.diff(source) < 0):
        raise ValueError(f"{key}: missing or out-of-order samples")
    idx = np.searchsorted(source, times, side="right") - 1
    if idx[0] < 0:
        raise ValueError(f"{key}: no prior sample")
    age = times - source[idx]
    if age.max() > max_ms * 1000:
        raise ValueError(f"{key}: age {age.max()} us exceeds {max_ms} ms")
    return idx, dict(source_indices=idx.tolist(), source_timestamps_us=source[idx].tolist(),
                     age_us=age.tolist(), max_age_us=int(age.max()),
                     repeated_rows=int(np.count_nonzero(np.diff(idx) == 0)))


def video_pts(path):
    import av

    with av.open(str(path)) as f:
        stream = f.streams.video[0]
        pts = sorted(p.pts for p in f.demux(stream) if p.size)
        us = np.rint(np.array(pts) * (float(stream.time_base) * 1e6)).astype("int64")
    if not len(us) or np.any(np.diff(us) <= 0):
        raise ValueError(f"Invalid video PTS in {path}")
    return us


def transcode(path, out, pts, selected, fps, shape):
    """Follow episode-lerobot/src/aligned_video.rs and verify decoded output."""
    import av

    height, width, _ = shape
    out.parent.mkdir(parents=True, exist_ok=True)
    pos = decoded = 0
    with av.open(str(path)) as src, av.open(str(out), "w") as dst:
        src.streams.video[0].thread_count = 1
        enc = dst.add_stream("libx264", rate=fps, options={"preset": "veryfast", "crf": "18"})
        enc.width, enc.height, enc.pix_fmt = width, height, "yuv420p"
        enc.codec_context.max_b_frames = 0
        enc.codec_context.thread_count = 1
        for i, frame in enumerate(src.decode(video=0)):
            decoded += 1
            if (frame.width, frame.height) != (width, height) or round(frame.time * 1e6) != pts[i]:
                raise ValueError(f"Unexpected frame shape or timestamp: {path} frame {i}")
            while pos < len(selected) and selected[pos] == i:
                image = frame.reformat(format="yuv420p")
                image.pict_type = 0
                image.time_base = Fraction(1, fps)
                image.pts = pos
                for packet in enc.encode(image):
                    dst.mux(packet)
                pos += 1
        for packet in enc.encode():
            dst.mux(packet)
    if decoded != len(pts) or pos != len(selected):
        raise ValueError(f"Source or selection length mismatch: {path}")

    # Match the native exporter's decoded 64x48 RGB population moments.
    hist = np.zeros((3, 256), dtype=np.int64)
    count = 0
    with av.open(str(out)) as f:
        f.streams.video[0].thread_count = 1
        for frame in f.decode(video=0):
            if abs(frame.time - count / fps) > 0.0001:
                raise ValueError(f"Off-grid output frame: {out} frame {count}")
            rgb = frame.reformat(width=64, height=48, format="rgb24", interpolation="BILINEAR").to_ndarray()
            for j in range(3):
                hist[j] += np.bincount(rgb[:, :, j].ravel(), minlength=256)
            count += 1
    if count != pos:
        raise ValueError(f"Wrong output length: {out}")
    x = np.arange(256) / 255.
    prob = hist / hist.sum(axis=1, keepdims=True)
    mean = prob @ x
    metrics = dict(min=x[(hist > 0).argmax(axis=1)], max=x[255-(hist[:, ::-1] > 0).argmax(axis=1)],
                   mean=mean, std=np.sqrt(np.sum(prob * (x-mean[:, None])**2, axis=1)))
    return dict(count=[count], **{k: v[:, None, None].tolist() for k, v in metrics.items()})


def state_key(field):
    channel, kind = field.rsplit("/", 1)
    return "observation.state." + channel.replace("/", "__") + "." + kind


def robot_fields(features):
    for col, spec in features.items():
        if col.startswith("observation.state."):
            key = col.removeprefix("observation.state.").replace("__", "/").replace(".", "/")
            yield "observations", key, spec["shape"][0]
    for stem, names in groupby(features["action"]["names"], lambda n: n.rsplit(".", 1)[0]):
        parts = list(names)
        if parts != [f"{stem}.{i}" for i in range(len(parts))]:
            raise ValueError("Unexpected action order")
        yield "actions", stem.replace("__", "/").replace(".", "/"), len(parts)


def robot_rows(raw, fields, origin):
    for group, key, width in fields:
        path = raw / (key.replace("/", "__") + ".parquet")
        tab = pq.read_table(path, use_threads=False)
        ts = tab["timestamp_us_rel"].to_numpy() + origin
        vals = tab["values"].combine_chunks()
        if not len(ts) or not np.all(np.diff(vals.offsets.to_numpy()) == width):
            raise ValueError(f"Invalid raw samples: {path}")
        yield group, key, ts, vals.values.to_numpy().reshape(-1, width)


def write_rows(path, index, start_index, fps, state_fields, observations, actions):
    state = np.column_stack([observations[state_key(f)] for f in state_fields]).astype("float32")
    act = np.column_stack(actions).astype("float32")
    n = len(state)
    if state.shape != (n, 14) or act.shape != (n, 16):
        raise ValueError("Expected a 14D dual-PiPER state and 16D recorded actions")
    ids = np.arange(n, dtype="int64")
    values = dict(timestamp=ids / fps, frame_index=ids, episode_index=np.full(n, index, dtype="int64"),
                  global_index=start_index + ids, index=start_index + ids, task_index=ids * 0,
                  done=ids == n-1, action=act, **{"observation.state": state}, **observations)
    arrays, schema, stats = [], [], {}
    for name, data in values.items():
        if not np.isfinite(data).all():
            raise ValueError(f"Nonfinite values in {name}")
        if data.ndim == 1:
            col = pa.array(data)
        else:
            item = pa.field("item", pa.from_numpy_dtype(data.dtype), nullable=data.dtype == np.float32)
            col = pa.ListArray.from_arrays(np.arange(n+1, dtype="int32") * data.shape[1],
                                          pa.array(data.ravel()), type=pa.list_(item))
        arrays.append(col)
        schema.append(pa.field(name, col.type, nullable=False))
        z = data.reshape(n, -1).astype("float64")
        stats[name] = dict(count=[n], **{k: getattr(z, k)(axis=0).tolist()
                                        for k in ("min", "max", "mean", "std")})
    path.parent.mkdir(parents=True, exist_ok=True)
    pq.write_table(pa.Table.from_arrays(arrays, schema=pa.schema(schema)), path)
    return stats

def convert_episode(src, root, info, ep, start_index, opts, pool):
    i, fps = ep["episode_index"], info["fps"]
    stem = f"episode_{i:06}"
    chunk = f"chunk-{i // info['chunks_size']:03}"
    origin, stop = ep["controller_start_us"], ep["controller_stop_us"]
    original_raw = src / "raw" / chunk / stem
    raw = root / "raw" / chunk / stem
    (raw / "videos").mkdir(parents=True)
    for path in original_raw.glob("*.parquet"):
        shutil.copyfile(path, raw / path.name)
    streams = list(robot_rows(raw, robot_fields(info["features"]), origin))
    begin = max(origin, *(ts[0].item() for _, _, ts, _ in streams))
    end = stop
    cameras, sources = {}, {}
    limit = opts["camera_max_age_ms"] * 1000
    for name, feature in info["features"].items():
        if feature["dtype"] != "video":
            continue
        channel = name.removeprefix("observation.images.")
        key = channel.replace("__", "/")
        rel = Path("videos") / chunk / name / (stem + ".mp4")
        original = raw / "videos" / (channel + ".mp4")
        shutil.copyfile(src / rel, original)
        pts = video_pts(original)
        ts = pts + origin
        if ts[0] - origin > limit or stop - ts[-1] > limit:
            raise ValueError(f"{stem}/{name}: camera coverage gap at boundary")
        begin, end = max(begin, int(ts[0])), min(end, int(ts[-1]))
        cameras[key] = (name, original, root / rel, pts, feature["shape"])
        sources[key] = dict(path=original.relative_to(raw).as_posix(), timestamp_source=TIME_SOURCE,
                            frames=[dict(pts_us=p, packet_pts_us=None, timestamp_us=origin+p,
                                         source_frame_index=None) for p in pts.tolist()])
    if len(cameras) != 3 or end <= begin:
        raise ValueError(f"{stem}: no shared three-camera window")
    n = (end-begin)*fps // 1_000_000 + 1
    times = begin + (np.arange(n)*1_000_000 + fps//2)//fps
    report = dict(version=1, controller_episode_index=ep["controller_episode_index"],
                  controller_start_us=origin, controller_stop_us=stop, training_start_us=begin,
                  training_last_sample_us=int(times[-1]), trimmed_start_us=begin-origin,
                  trimmed_end_us=stop-int(times[-1]), fps=fps, row_count=n,
                  target_timestamps_us=times.tolist(), selection="latest_at_or_before_target",
                  exposure_synchronization_verified=False, camera_timestamp_source=TIME_SOURCE,
                  camera_max_age_ms=opts["camera_max_age_ms"], state_max_age_ms=opts["state_max_age_ms"],
                  observations={}, actions={}, cameras={})
    obs, actions = {}, []
    for group, key, ts, vals in streams:
        age_limit = opts["state_max_age_ms"] if group == "observations" else 100
        idx, report[group][key] = select(times, ts, age_limit, key)
        if group == "observations":
            obs[state_key(key)] = vals[idx]
        else:
            actions.append(vals[idx])
    stats = write_rows(root / "data" / chunk / (stem+".parquet"), i, start_index, fps,
                       opts["state_fields"], obs, actions)
    jobs = {}
    for key, (name, original, out, pts, shape) in cameras.items():
        idx, report["cameras"][key] = select(times, pts+origin, opts["camera_max_age_ms"], key)
        jobs[name] = pool.submit(transcode, original, out, pts, idx, fps, shape)
    write_json(raw / "alignment.json", report)
    write_json(raw / "camera_sources.json", sources)
    ep.update(length=n, alignment_version=1, training_start_us=begin, training_last_sample_us=int(times[-1]))
    return stats, jobs


def update_features(features):
    features["action"]["dtype"] = "float32"
    names = [f"{key}/{label}" for key in STATE_FIELDS for label in features[state_key(key)]["names"]]
    features["observation.state"] = dict(dtype="float32", shape=[14], names=names)


def parquet_only(src, work, info, episodes, opts):
    """Change the training columns only, keeping the existing video/row time origin."""
    meta = work / "meta"
    shutil.copyfile(src / "meta/episodes.jsonl", meta / "episodes.jsonl")
    stats = [json.loads(line) for line in (src / "meta/episodes_stats.jsonl").read_text().splitlines()]
    for ep, stat in zip(episodes, stats, strict=True):
        i = ep["episode_index"]
        rel = Path(f"data/chunk-{i // info['chunks_size']:03}/episode_{i:06}.parquet")
        tab = pq.read_table(src / rel)
        if len(tab) != ep["length"] or stat["episode_index"] != i or "observation.state" in tab.column_names:
            raise ValueError(f"Unexpected episode table: {rel}")
        columns = {}
        for key in [state_key(f) for f in opts["state_fields"]] + ["action"]:
            col = tab[key].combine_chunks()
            width = info["features"][key]["shape"][0]
            if not np.all(np.diff(col.offsets.to_numpy()) == width):
                raise ValueError(f"Unexpected row width in {rel}: {key}")
            columns[key] = col.values.to_numpy().reshape(len(tab), width)
        action = columns.pop("action")
        state = np.column_stack(list(columns.values()))
        if state.shape[1] != 14:
            raise ValueError("Expected 14 state values")
        pos = tab.column_names.index("action")
        for name, data in (("action", action), ("observation.state", state)):
            values = data.astype("float32")
            if not np.isfinite(values).all():
                raise ValueError(f"Nonfinite {name} in {rel}")
            array = pa.ListArray.from_arrays(np.arange(len(tab)+1, dtype="int32") * values.shape[1],
                                            pa.array(values.ravel()))
            field = pa.field(name, array.type, nullable=False)
            if name == "action":
                tab = tab.set_column(pos, field, array)
            else:
                tab = tab.add_column(pos+1, field, array)
            z = values.astype("float64")
            stat["stats"][name] = dict(count=[len(tab)], **{k: getattr(z, k)(axis=0).tolist()
                                                           for k in ("min", "max", "mean", "std")})
        target = work / rel
        target.parent.mkdir(parents=True, exist_ok=True)
        pq.write_table(tab, target, compression="zstd")
        if not tab.equals(pq.read_table(target)):
            raise ValueError(f"Parquet round trip failed for {rel}")
    with (meta / "episodes_stats.jsonl").open("w") as out:
        for item in stats:
            print(json.dumps(item, allow_nan=False), file=out)
    for directory in ("videos", "raw"):
        shutil.copytree(src / directory, work / directory)
    update_features(info["features"])
    write_json(meta / "conversion.json", dict(mode="parquet_only", source=src.name,
               state_fields=opts["state_fields"], time_alignment_changed=False,
               video_reencoded=False, exposure_synchronization_verified=False))
    write_json(meta / "info.json", info)


def convert(src, dest, config, workers, limit=None, *, only_columns=False):
    src, dest = src.resolve(), dest.resolve()
    if dest.exists() or dest.is_relative_to(src):
        raise ValueError("Use a new output directory outside the original dataset")
    info = json.loads((src / "meta/info.json").read_text())
    opts = tomllib.loads(config.read_text())["episode"]["lerobot"]
    if (info["codebase_version"] != "v2.1" or info["fps"] != 30 or info["total_tasks"] != 1
            or info["features"]["action"]["shape"] != [16] or "observation.state" in info["features"]
            or opts["state_fields"] != STATE_FIELDS):
        raise ValueError("Expected legacy single-task 30 Hz PiPER data with dual-arm configuration")
    episodes = [json.loads(s) for s in (src / "meta/episodes.jsonl").read_text().splitlines() if s.strip()]
    if ([ep["episode_index"] for ep in episodes] != list(range(info["total_episodes"]))
            or sum(ep["length"] for ep in episodes) != info["total_frames"]):
        raise ValueError("Invalid source episode metadata")
    if info["splits"] != {"train": f"0:{len(episodes)}"}:
        raise ValueError("Only the Rollio all-training split is supported")
    if only_columns and limit is not None:
        raise ValueError("--parquet-only expects a complete dataset")
    episodes = episodes[:limit]
    if not episodes:
        raise ValueError("No episodes to convert")
    dest.parent.mkdir(parents=True, exist_ok=True)
    work = Path(tempfile.mkdtemp(prefix="."+dest.name+".", dir=dest.parent))
    print(f"Staging: {work}", flush=True)
    meta = work / "meta"
    meta.mkdir()
    shutil.copyfile(src / "meta/tasks.jsonl", meta / "tasks.jsonl")
    if only_columns:
        parquet_only(src, work, info, episodes, opts)
        if dest.exists():
            raise FileExistsError(dest)
        work.rename(dest)
        print(f"Published {dest}: {len(episodes)} episodes, {info['total_frames']} original rows")
        return
    sizes, pending = [], []
    count = 0
    with ProcessPoolExecutor(workers, mp_context=multiprocessing.get_context("spawn")) as pool, (
        meta / "episodes.jsonl").open("w") as records, (meta / "episodes_stats.jsonl").open("w") as stats_out:
        def finish():
            ep, stats, jobs = pending.pop(0)
            for name, job in jobs.items():
                stats[name] = job.result()
            print(json.dumps(ep, ensure_ascii=False), file=records, flush=True)
            print(json.dumps(dict(episode_index=ep["episode_index"],
                                  recording_episode_index=ep["recording_episode_index"], stats=stats),
                             allow_nan=False), file=stats_out, flush=True)
            print(f"Verified {ep['episode_index']+1}/{len(episodes)}: {ep['length']} rows", flush=True)

        for ep in episodes:
            old_length = ep["length"]
            stats, jobs = convert_episode(src, work, info, ep, count, opts, pool)
            count += ep["length"]
            sizes.append([old_length, ep["length"]])
            pending.append((ep, stats, jobs))
            if len(pending)*3 >= 2*workers:
                finish()
        while pending:
            finish()
    update_features(info["features"])
    info.update(total_episodes=len(episodes), total_frames=count, total_videos=3*len(episodes),
                total_chunks=1+(len(episodes)-1)//info["chunks_size"], splits={"train":f"0:{len(episodes)}"})
    # Preserve the embedded acquisition config verbatim. Record the distinct
    # offline conversion settings and the timing approximation explicitly.
    write_json(meta / "conversion.json", dict(source=src.name, episode_lerobot=opts,
               camera_timestamp_source=TIME_SOURCE, exposure_synchronization_verified=False,
               lengths_before_after=sizes, action_max_age_ms=100))
    write_json(meta / "info.json", info)
    if dest.exists():
        raise FileExistsError(dest)
    work.rename(dest)
    print(f"Published {dest}: {len(episodes)} episodes, {count} frames", flush=True)


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("src", type=Path)
    parser.add_argument("dest", type=Path)
    parser.add_argument("--config", type=Path, default=DEFAULT_CONFIG)
    parser.add_argument("--workers", type=int, default=4)
    parser.add_argument("--parquet-only", action="store_true",
                        help="Convert columns without resampling. Copy raw data and videos unchanged.")
    parser.add_argument("--limit", type=int, help="Convert only the first N episodes as a separate trial")
    args = parser.parse_args()
    if args.limit is not None and args.limit <= 0:
        parser.error("limit must be positive")
    convert(args.src, args.dest, args.config, args.workers, args.limit, only_columns=args.parquet_only)


if __name__ == "__main__":
    main()
