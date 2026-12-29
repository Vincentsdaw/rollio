"""Extract candidates from already frame-aligned LeRobot v2.1 only."""

import json
from pathlib import Path

import numpy as np

from ..core.types import CAMERAS


def transitions(states, left_mm: float = 85, right_mm: float = 85) -> dict[int, list[str]]:
    data = np.asarray(states, dtype=float)
    limits = np.array([left_mm, right_mm])
    if (
        data.ndim != 2
        or data.shape[1] != 14
        or not np.isfinite(data).all()
        or not ((limits > 0) & (limits <= 110)).all()
    ):
        raise ValueError("expected Nx14 finite state and valid mm thresholds")
    widths = data[:, [6, 13]] * 1000
    if (widths < 0).any() or (widths > 110).any():
        raise ValueError("expected grippers in metres")
    flags = widths >= limits
    events = {}
    for idx, side in np.argwhere(flags[1:] != flags[:-1]):
        frame = int(idx) + 1
        events.setdefault(frame, []).append(
            ("left", "right")[side] + ("_open" if flags[frame, side] else "_close")
        )
    return events


def sample_frames(
    states, fps: float, left_mm=85.0, right_mm=85.0, offsets_s=(1.0, 3.0)
) -> dict[int, list[str]]:
    """Merge reasons at each frame. A clipped offset is not proof of stability."""
    if (
        not len(states)
        or not np.isfinite(fps)
        or fps <= 0
        or any(not np.isfinite(t) or t < 0 for t in offsets_s)
    ):
        raise ValueError("invalid episode or sampling times")
    edges = transitions(states, left_mm, right_mm)
    last = len(states) - 1
    samples = {i: list(tags) for i, tags in edges.items()}
    samples.setdefault(0, []).append("initial")
    samples.setdefault(last, []).append("final")
    for i, tags in edges.items():
        if any(tag.endswith("_open") for tag in tags):
            for delay in offsets_s:
                target = min(last, i + round(delay * fps))
                reason = f"post_open_{delay:g}s"
                if target != i + round(delay * fps):
                    reason += "_clipped"
                if reason not in samples.setdefault(target, []):
                    samples[target].append(reason)
    return dict(sorted(samples.items()))


def extract(root: Path, out: Path, left_mm=85.0, right_mm=85.0, offsets_s=(1.0, 3.0)) -> Path:
    import av
    import pyarrow.parquet as pq

    info = json.loads((root / "meta/info.json").read_bytes())
    if info["codebase_version"] != "v2.1" or info["features"]["observation.state"]["shape"] != [14]:
        raise ValueError("expected aligned v2.1 with 14D state")
    frames = out / "frames"
    frames.mkdir(parents=True, exist_ok=False)
    index = out / "candidates.jsonl"
    with index.open("x") as stream:
        for path in sorted((root / "data").glob("chunk-*/episode_*.parquet")):
            ep = int(path.stem.removeprefix("episode_"))
            cols = ["episode_index", "frame_index", "observation.state"]
            poses = [
                f"observation.state.piper_{side}__arm.end_effector_pose"
                for side in ("left", "right")
            ]
            have_poses = all(k in info["features"] for k in poses)
            tab = pq.read_table(path, columns=cols + (poses if have_poses else []))
            if tab[cols[0]].to_pylist() != [ep] * len(tab) or tab[cols[1]].to_pylist() != list(
                range(len(tab))
            ):
                raise ValueError("misaligned episode/frame indices")
            states = tab[cols[2]].to_pylist()
            events = sample_frames(states, info["fps"], left_mm, right_mm, offsets_s)
            rows = {
                i: dict(
                    group_id=f"ep{ep:03d}_f{i:04d}",
                    episode_index=ep,
                    frame_index=i,
                    grippers_mm=[1000 * x for x in states[i][6::7]],
                    events=e,
                    images=[],
                )
                for i, e in events.items()
            }
            if have_poses:
                for i, row in rows.items():
                    row["ee_z_m"] = [tab[k][i].as_py()[2] for k in poses]
                    if not np.isfinite(row["ee_z_m"]).all():
                        raise ValueError("invalid height")
            for camera in CAMERAS:
                key = f"observation.images.{camera}__color"
                video = root / "videos" / path.parent.name / key / (path.stem + ".mp4")
                with av.open(str(video)) as src:
                    count = 0
                    for i, frame in enumerate(src.decode(video=0)):
                        count += 1
                        if (
                            (frame.width, frame.height) != (640, 480)
                            or frame.time is None
                            or abs(frame.time - i / info["fps"]) > 0.5 / info["fps"]
                        ):
                            raise ValueError("not a frame-aligned RGB video")
                        if i in rows:
                            row = rows[i]
                            rel = f"frames/{row['group_id']}_{camera}.jpg"
                            frame.to_image().save(out / rel, quality=95)
                            row["images"].append(rel)
                    if count != len(tab):
                        raise ValueError("video length mismatch")
            for row in rows.values():
                stream.write(json.dumps(row) + "\n")
    if not index.stat().st_size:
        raise ValueError("no episodes")
    return index
