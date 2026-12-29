"""Trim Home idling in PiPER v2.1 dual-grasp recordings (numpy, pyarrow, av).

Keep a short lead-in and the full task through release and most of the Home
return. Reject ambiguous episodes instead of silently dropping demonstrations.
All frame intervals are zero-based, with an exclusive end.
"""

import argparse
from concurrent.futures import ThreadPoolExecutor
from dataclasses import asdict, dataclass
from fractions import Fraction
import hashlib
import json
from pathlib import Path
import shutil
from statistics import median
from tempfile import TemporaryDirectory

import av
import numpy as np
import pyarrow as pa
import pyarrow.parquet as pq


CAMERAS = tuple("observation.images." + name + "__color" for name in ("third_person", "wrist_left", "wrist_right"))
FPS = 30


@dataclass(frozen=True)
class Criteria:
    lead_in: int = 4
    state_motion: float = 0.015
    action_motion: float = 0.020
    return_radius: float = 0.080
    open_width: float = 0.090
    min_length: int = 100

    def __post_init__(self):
        values = (self.state_motion, self.action_motion, self.return_radius, self.open_width)
        if self.lead_in < 0 or self.min_length < 100 or self.return_radius < 0.05 or not all(
            np.isfinite(x) and x > 0 for x in values
        ):
            raise ValueError("Invalid thresholds, lead-in or minimum length")


def peak(v):
    return np.abs(v).max(axis=1)


def onset(s, a, criteria):
    moving = (peak(s - s[0]) > criteria.state_motion) | (peak(a - s[0]) > criteria.action_motion)
    if not moving.any():
        raise ValueError("No motion onset")
    return int(moving.argmax())


def metrics(s, a, criteria):
    # Split at peak excursion so a brief recrossing on departure stays at the start.
    radius = peak(s)
    home = radius < 0.05
    start = home & (np.arange(len(s)) < radius.argmax())
    end = home & ~start
    quiet = sum(np.abs(a[i:i + 50] - s[i]).max() < 0.02 for i in np.flatnonzero(home))
    tail_quiet = sum(np.abs(a[i:i + 50] - s[i]).max() < 0.02 for i in np.flatnonzero(end))
    return dict(frames=len(s), onset=onset(s, a, criteria),
                delta15_deg=float(np.degrees(np.abs(a[15] - s[0]).max())),
                home_start=int(start.sum()), home_end=int(end.sum()),
                home_quiet=int(quiet), end_quiet=int(tail_quiet))


def plan(state, action, criteria):
    if (state.shape != (len(state), 14) or action.shape != (len(state), 16)
            or len(state) < criteria.min_length or not np.isfinite(state).all() or not np.isfinite(action).all()):
        raise ValueError("Invalid PiPER state/action dimensions, values or episode length")
    s = state[:, np.r_[0:6, 7:13]]
    a = action[:, np.r_[0:6, 8:14]]
    enabled = action[:, [7, 15]]
    if not np.isin(enabled, [0, 1]).all():
        raise ValueError("Invalid gripper enable bits")
    before = metrics(s, a, criteria)
    start = max(0, before["onset"] - criteria.lead_in)
    outside = np.flatnonzero(peak(s) >= criteria.return_radius)
    if not len(outside) or peak(s)[0] >= 0.05 or peak(s)[-1] >= 0.05:
        raise ValueError("Missing Home departure or return")
    end = int(outside[-1]) + 1
    if end - start < criteria.min_length:
        raise ValueError("Trim would leave a short episode")

    # Require both measured and commanded grasp/release cycles within the cut.
    # Never use disable itself as a cut, as it precedes the Home trajectory.
    disabled = np.flatnonzero(enabled.any(axis=1))
    if not len(disabled) or disabled[-1] + 1 >= end:
        raise ValueError("Missing final gripper disable before the cut")
    disable_frame = int(disabled[-1]) + 1
    releases = []
    for measured, target in zip(state[:, [6, 13]].T, action[:, [6, 14]].T, strict=True):
        closed = np.flatnonzero(measured < criteria.open_width)
        commanded = np.flatnonzero(target < criteria.open_width)
        if (not len(closed) or not len(commanded) or min(closed[0], commanded[0]) < start
                or max(closed[-1], commanded[-1]) + 1 >= end):
            raise ValueError("Missing or truncated grasp/release")
        releases.append(int(closed[-1]) + 1)
    after = metrics(s[start:end], a[start:end], criteria)
    if after["home_end"] or not after["home_start"]:
        raise ValueError("Ambiguous near-Home boundary")
    hold = (peak(s) < 0.05) & (peak(a - s) < 0.01)
    holds = np.flatnonzero(hold[end:])
    return dict(trim_start=start, trim_end=end, release_frames=releases, disable_frame=disable_frame,
                first_home_hold=end + int(holds[0]) if len(holds) else None, before=before, after=after)


def summarize(episodes, key):
    rows = [ep[key] for ep in episodes]
    result = {k: sum(r[k] for r in rows) for k in ("frames", "home_start", "home_end", "home_quiet", "end_quiet")}
    home = result["home_start"] + result["home_end"]
    end = result["home_end"]
    result.update(home_start_fraction=result["home_start"] / home,
                  end_quiet_fraction=result["end_quiet"] / end if end else None,
                  onset_median=median(r["onset"] for r in rows),
                  delta15_deg_median=median(r["delta15_deg"] for r in rows))
    return result


def reindex(table, start, end, offset):
    part = table.slice(start, end - start)
    i = np.arange(len(part))
    for name, values in (("frame_index", i), ("index", offset + i), ("global_index", offset + i),
                         ("timestamp", i / FPS), ("done", i == len(i) - 1)):
        if name in ("global_index", "done") and name not in part.column_names:
            continue
        field = part.schema.field(name)
        part = part.set_column(part.schema.get_field_index(name), field, pa.array(values, type=field.type))
    times = part["timestamp"].to_numpy()
    if not (np.all(np.diff(times) > 0) and np.allclose(times, i / FPS, rtol=0, atol=1e-5)):
        raise ValueError("Invalid output timestamp grid")
    return part


def stats(values):
    result = {k: getattr(values, k)(axis=0).tolist() for k in ("min", "max", "mean", "std")}
    result["count"] = [len(values)]
    return result


def trim_video(src, dst, n, start, end):
    """Lossless CPU encode, then verify every decoded YUV frame and timestamp."""
    dst.parent.mkdir(parents=True, exist_ok=True)
    original = hashlib.sha256()
    with av.open(str(src)) as inp, av.open(str(dst), "w") as out:
        stream = inp.streams.video[0]
        stream.thread_count = 1
        encoder = out.add_stream("libx264", rate=FPS, options={"preset": "ultrafast", "qp": "0"})
        encoder.width, encoder.height = stream.width, stream.height
        encoder.pix_fmt = "yuv420p"
        encoder.thread_count = 1
        encoder.gop_size = FPS
        count = 0
        for i, frame in enumerate(inp.decode(stream)):
            count += 1
            if start <= i < end:
                if frame.format.name != "yuv420p":
                    raise ValueError(f"Expected YUV420P in {src}")
                original.update(frame.to_ndarray())
                frame.pts, frame.time_base = i - start, Fraction(1, FPS)
                frame.pict_type = 0
                out.mux(encoder.encode(frame))
        out.mux(encoder.encode())
        if count != n:
            raise ValueError(f"{src} decoded {count} frames for {n} rows")

    # Use the pinned LeRobot v2.1 sample_indices and spatial stride conventions.
    length = end - start
    samples = min(length, max(100, min(10000, int(length**0.75))))
    indices = set(np.rint(np.linspace(0, length - 1, samples)).astype(int))
    rgb = []
    decoded = hashlib.sha256()
    with av.open(str(dst)) as video:
        video.streams.video[0].thread_count = 1
        count = 0
        for i, frame in enumerate(video.decode(video=0)):
            if frame.pts is None or frame.pts * frame.time_base != Fraction(i, FPS):
                raise ValueError(f"Bad frame timestamp in {dst} at {i}")
            count += 1
            decoded.update(frame.to_ndarray())
            if i in indices:
                size = max(frame.width, frame.height)
                stride = size // 150 if size >= 300 else 1
                rgb.append(frame.to_ndarray(format="rgb24")[::stride, ::stride].copy())
    if count != length or decoded.digest() != original.digest():
        raise ValueError(f"Decoded video mismatch in {dst}, got {count} frames, expected {length}")
    pixels = np.stack(rgb).reshape(-1, 3)
    image_stats = {k: (getattr(pixels, k)(axis=0) / 255).reshape(3, 1, 1).tolist()
                   for k in ("min", "max", "mean", "std")}
    image_stats["count"] = [len(rgb)]
    return image_stats, dict(decoded_frames=count, yuv420p_sha256=decoded.hexdigest())

def write_json(path, value):
    path.write_text(json.dumps(value, indent=2, allow_nan=False) + "\n")


def write_rows(path, rows):
    path.write_text("".join(json.dumps(row, allow_nan=False) + "\n" for row in rows))


def build(src, dst, criteria, workers):
    info = json.loads((src / "meta/info.json").read_text())
    cameras = {key for key, feature in info["features"].items() if feature["dtype"] == "video"}
    if info["codebase_version"] != "v2.1" or info["fps"] != FPS or cameras != set(CAMERAS):
        raise ValueError("Expected 30 Hz PiPER LeRobot v2.1 with three cameras")
    rows = [json.loads(line) for line in (src / "meta/episodes.jsonl").read_text().splitlines() if line.strip()]
    if not rows or len(rows) != info["total_episodes"]:
        raise ValueError("Episode count mismatch")

    def relative_path(template, ep, camera=None):
        path = Path(info[template].format(episode_chunk=ep // info["chunks_size"],
                                          episode_index=ep, video_key=camera))
        if path.is_absolute() or ".." in path.parts:
            raise ValueError("Expected dataset-relative path")
        return path

    episodes, statistics = [], []
    offset = 0
    for ep, row in enumerate(rows):
        path = relative_path("data_path", ep)
        table = pq.read_table(src / path)
        if (row["episode_index"] != ep or len(table) != row["length"]
                or not np.all(table["episode_index"].to_numpy() == ep)
                or not np.array_equal(table["frame_index"].to_numpy(), np.arange(len(table)))):
            raise ValueError(f"Episode metadata or frame order mismatch in {path}")
        try:
            item = plan(*(np.array(table[k].to_pylist()) for k in ("observation.state", "action")), criteria)
        except ValueError as exc:
            raise ValueError(f"{path}: {exc}") from exc
        start, end = item["trim_start"], item["trim_end"]
        print(f"Episode {ep}: {len(table)} -> [{start}, {end}) = {end-start}", flush=True)
        item.update(episode_index=ep, videos={})
        episodes.append(item)
        part = reindex(table, start, end, offset)
        offset += len(part)
        (dst / path).parent.mkdir(parents=True, exist_ok=True)
        pq.write_table(part, dst / path)
        row["length"] = len(part)
        if "training_start_us" in row:
            origin = row["training_start_us"]
            row["training_start_us"] = origin + round(start * 1e6 / FPS)
            row["training_last_sample_us"] = origin + round((end - 1) * 1e6 / FPS)
        features = {k: stats(np.asarray(part[k].to_pylist()).reshape(len(part), -1)) for k in part.column_names}
        statistics.append(dict(episode_index=ep, stats=features))

    before, after = (summarize(episodes, key) for key in ("before", "after"))
    if before["frames"] != info["total_frames"] or after["frames"] != offset:
        raise ValueError("Frame count mismatch")
    print(before, after, flush=True)
    with ThreadPoolExecutor(max_workers=workers) as pool:
        jobs = []
        for ep, item in enumerate(episodes):
            for camera in CAMERAS:
                path = relative_path("video_path", ep, camera)
                future = pool.submit(trim_video, src / path, dst / path, item["before"]["frames"],
                                     item["trim_start"], item["trim_end"])
                jobs.append((ep, camera, future))
        for i, (ep, camera, future) in enumerate(jobs, 1):
            statistics[ep]["stats"][camera], episodes[ep]["videos"][camera] = future.result()
            print(f"Verified {i}/{len(jobs)} videos", flush=True)

    info.update(total_frames=offset, total_episodes=len(rows), total_videos=len(jobs),
                splits={"train": f"0:{len(rows)}"})
    (dst / "meta").mkdir()
    write_json(dst / "meta/info.json", info)
    write_rows(dst / "meta/episodes.jsonl", rows)
    write_rows(dst / "meta/episodes_stats.jsonl", statistics)
    shutil.copyfile(src / "meta/tasks.jsonl", dst / "meta/tasks.jsonl")
    manifest = dict(source=str(src), criteria=asdict(criteria), before=before, after=after,
                    leading_removed_median=median(e["trim_start"] for e in episodes),
                    trailing_removed_median=median(e["before"]["frames"] - e["trim_end"] for e in episodes),
                    verified_videos=len(jobs), episodes=episodes)
    write_json(dst / "trim_manifest.json", manifest)
    return manifest


def curate(src, dst, criteria=Criteria(), *, workers=3, overwrite=False):
    src, dst = src.resolve(), dst.absolute()
    if dst.is_symlink() or src.is_relative_to(dst.resolve()) or dst.resolve().is_relative_to(src):
        raise ValueError("Source and destination must be disjoint directories")
    if dst.exists() and (not overwrite or not (dst / "trim_manifest.json").is_file()):
        raise FileExistsError(f"{dst}: overwrite requires --overwrite and an existing trim manifest")
    dst.parent.mkdir(parents=True, exist_ok=True)
    with TemporaryDirectory(dir=dst.parent, prefix=f".{dst.name}-") as stage:
        output = Path(stage) / "dataset"
        manifest = build(src, output, criteria, workers)
        backup = Path(stage) / "old"
        if dst.exists():
            if not overwrite or not (dst / "trim_manifest.json").is_file():
                raise FileExistsError(dst)
            dst.rename(backup)
        try:
            output.rename(dst)
        except OSError:
            if backup.exists():
                backup.rename(dst)
            raise
    return manifest


def main():
    parser = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.ArgumentDefaultsHelpFormatter)
    parser.add_argument("--src", type=Path, required=True)
    parser.add_argument("--dst", type=Path, required=True)
    parser.add_argument("--overwrite", action="store_true", help="Replace a previously curated dataset")
    parser.add_argument("--workers", type=int, default=3, help="Concurrent CPU video jobs")
    for name, default in asdict(Criteria()).items():
        parser.add_argument("--" + name.replace("_", "-"), type=type(default), default=default,
                            help="Frames for lengths, meters for width, radians for arm thresholds")
    args = vars(parser.parse_args())
    criteria = Criteria(**{name: args.pop(name) for name in asdict(Criteria())})
    curate(criteria=criteria, **args)


if __name__ == "__main__":
    main()
