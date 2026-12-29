"""Read only recorded observations. Never replay onto the device bus."""

import hashlib
import json
import math
import os
import subprocess
import tempfile
import xml.etree.ElementTree as ET
from pathlib import Path

import numpy as np

from ..core.types import CAMERAS
from ..data.extract_keyframes import transitions


def joints(root: Path):
    path = root / "robots/piper/src/rollio_device_piper/assets/piper_no_gripper_description.urdf"
    result = []
    for j in ET.parse(path).findall('joint[@type="revolute"]'):

        def vector(tag, name, joint=j):
            return list(map(float, joint.find(tag).attrib[name].split()))

        result.append(
            dict(
                name=j.attrib["name"],
                xyz=vector("origin", "xyz"),
                rpy=vector("origin", "rpy"),
                axis=vector("axis", "xyz"),
            )
        )
    if [r["name"] for r in result] != [f"joint{i}" for i in range(1, 7)]:
        raise ValueError("Expected a PiPER 6-axis URDF")
    return result


def video_for_browser(path: Path, cache: Path):
    """Transcode normally unsupported camera pixelformats into browser H.264."""
    import av

    stat = path.stat()
    key = hashlib.sha256(
        f"v1:{path.resolve()}:{stat.st_size}:{stat.st_mtime_ns}".encode()
    ).hexdigest()
    cache.mkdir(parents=True, exist_ok=True)
    dest = cache / (key + ".mp4")
    with av.open(str(path)) as video:
        stream = video.streams.video[0]
        count = stream.frames
        rate = float(stream.average_rate)
        if not rate or not count:
            raise ValueError("Cannot determine camera duration")
    if not dest.exists():
        with tempfile.NamedTemporaryFile(dir=cache, suffix=".mp4", delete=False) as out:
            try:
                subprocess.run(
                    [
                        "ffmpeg",
                        "-y",
                        "-nostdin",
                        "-v",
                        "error",
                        "-threads",
                        "2",
                        "-i",
                        str(path),
                        "-map",
                        "0:v:0",
                        "-an",
                        "-vf",
                        "format=yuv420p",
                        "-c:v",
                        "libx264",
                        "-threads",
                        "2",
                        "-preset",
                        "veryfast",
                        "-crf",
                        "20",
                        "-g",
                        "15",
                        "-vsync",
                        "0",
                        "-movflags",
                        "+faststart",
                        out.name,
                    ],
                    timeout=240,
                    check=True,
                )
                with av.open(out.name) as encoded:
                    if encoded.streams.video[0].frames != count:
                        raise ValueError("Camera frame count changed")
                os.replace(out.name, dest)
            except subprocess.SubprocessError as exc:
                raise ValueError(f"ffmpeg failed to transcode {path.name}") from exc
            finally:
                Path(out.name).unlink(missing_ok=True)
    return dest, dict(frames=count, fps=rate)


def episode(root: Path, index: int, cache: Path):
    import pyarrow.parquet as pq

    info = json.loads((root / "meta/info.json").read_bytes())
    if not 0 <= index < info["total_episodes"]:
        raise ValueError("Episode index out of range")
    name = f"chunk-{index // info['chunks_size']:03d}/episode_{index:06d}"
    path = root / "data" / (name + ".parquet")
    table = pq.read_table(path)
    if not len(table) or table["frame_index"].to_pylist() != list(range(len(table))):
        raise ValueError("Invalid episode frame indices")
    if table["episode_index"].to_pylist() != [index] * len(table):
        raise ValueError("Invalid episode identity")
    keys = [
        f"observation.state.piper_{side}__{field}"
        for side in ("left", "right")
        for field in ("arm.joint_position", "gripper.parallel_position")
    ]
    if not all(k in table.column_names for k in keys):
        keys = ["observation.state"]
    state = np.hstack(
        [np.asarray(table[k].to_pylist(), float).reshape(len(table), -1) for k in keys]
    )
    edges = transitions(state)
    fps = float(info["fps"])
    if not 1 <= fps <= 240:
        raise ValueError("Invalid FPS")
    cams, files = [], []
    for camera in CAMERAS:
        src = (
            root
            / "videos"
            / path.parent.name
            / f"observation.images.{camera}__color"
            / (path.stem + ".mp4")
        )
        if not src.exists():
            cams.append(None)
            files.append(None)
            continue
        video, meta = video_for_browser(src, cache)
        cams.append(meta)
        files.append(video)
    return dict(
        name=root.name,
        index=index,
        fps=fps,
        states=state.round(6).tolist(),
        edges=edges,
        cameras=cams,
    ), files


def startup_log(path: Path):
    """Only runs starting near home. A censored duration is not a successful start."""
    start = None
    chunks = 0
    trace = []
    checkpoint = None
    with path.open() as f:
        for line in f:
            row = json.loads(line)
            if row["event"] == "start":
                checkpoint = row["args"].get("expected_checkpoint_step")
            if row["event"] == "chunk":
                chunks += 1
            if "state" not in row or "cmd" not in row:
                continue
            ts = float(row["ts"])
            if start is None:
                start = ts
            values = [np.asarray(row[k], float) for k in ("state", "cmd")]
            if any(x.shape != (14,) or not np.isfinite(x).all() for x in values):
                return
            if not math.isfinite(ts) or ts < start or (trace and ts - start < trace[-1][0]):
                return
            radius, command = (float(abs(x.reshape(2, 7)[:, :6]).max()) for x in values)
            if not trace and radius >= 0.05:
                return
            trace.append([ts - start, radius, command, *list(values[0][6::7] * 1000)])
            if radius >= 0.05 or len(trace) >= 18000:
                break
    if not trace:
        return
    samples = np.asarray(trace)
    return dict(
        name=path.stem,
        checkpoint=checkpoint,
        elapsed=round(trace[-1][0], 2),
        exited=trace[-1][1] >= 0.05,
        chunks=chunks,
        initial=samples[0, 3:].round(1).tolist(),
        minimum=samples[:, 3:].min(axis=0).round(1).tolist(),
        trace=samples[np.linspace(0, len(samples) - 1, min(450, len(samples)), dtype=int)]
        .round(5)
        .tolist(),
    )


def diagnostics(root):
    paths = (root / "output/infer_logs/rtc_compare/tasks").glob("*water*/*/run_*_execute_*.jsonl")
    runs = []
    for path in sorted(paths, key=lambda p: p.name, reverse=True)[:36]:
        try:
            entry = startup_log(path)
        except (KeyError, ValueError, TypeError, OSError):
            continue
        if entry:
            runs.append(entry)
    return runs


def review_state(folder: Path):
    """Read existing shadow records without creating a store, lock, or run."""
    result = {"marker": (folder / "scene.running").exists(), "barrier": None, "last": None}
    scene = folder / "scene.json"
    log = folder / "shadow/evaluation-api-requests.jsonl"
    try:
        if scene.is_file():
            barrier = json.loads(scene.read_bytes())["barrier"]
            if barrier is not None:
                result["barrier"] = str(barrier.get("fault") or barrier["reason"])[:80]
        if log.is_file():
            with log.open("rb") as f:
                f.seek(max(0, log.stat().st_size - 16384))
                record = json.loads(f.read().splitlines()[-1])
            ts = float(record["ts"])
            if not math.isfinite(ts):
                raise ValueError("invalid timestamp")
            result["last"] = dict(
                ts=ts,
                phase=str(record["phase"])[:40],
                verdict=str(record["verdict"])[:40],
                reason=str(record["reason"])[:80],
            )
    except (ValueError, OSError, IndexError, KeyError, TypeError, AttributeError):
        result["unreadable"] = True
    return result
