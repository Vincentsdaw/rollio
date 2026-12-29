import json
import math
import random
from pathlib import Path

from PIL import Image

from ..core.config_validator import Contract
from ..core.types import CAMERAS
from ..evaluators.base import build_request
from ..evaluators.consistency import bbox, distribution
from ..state.audit import digest


def split_episodes(episodes, seed: int = 42) -> dict[int, str]:
    ids = sorted(set(episodes))
    if len(ids) < 3:
        raise ValueError("need >=3 labelled episodes for independent train/calib/test")
    random.Random(seed).shuffle(ids)
    n = max(1, round(0.15 * len(ids)))
    return {ep: "test" if i < n else "calib" if i < 2 * n else "train" for i, ep in enumerate(ids)}


def make_record(row: dict, targets: dict, root: Path, contract: Contract) -> dict:
    ep, i = row["episode_index"], row["frame_index"]
    if (
        any(type(v) is not int or v < 0 for v in (ep, i))
        or row["group_id"] != f"ep{ep:03d}_f{i:04d}"
    ):
        raise ValueError("bad episode identity")
    urls = row["images"]
    mm = row["grippers_mm"]
    if len(mm) != 2 or not all(type(v) in (float, int) and 0 <= v <= 110 for v in mm):
        raise ValueError("invalid grippers")
    z = row.get("ee_z_m")
    if z is not None and (len(z) != 2 or not all(map(math.isfinite, z))):
        raise ValueError("invalid height")
    request = build_request(contract, urls, mm, z, initial=i == 0)
    if set(targets) != set(request["questions"]):
        raise ValueError("missing/extra targets")
    for key, q in request["questions"].items():
        target = targets[key]
        if q["type"] == "bbox":
            if set(target) != {"bbox"}:
                raise ValueError("invalid bbox target")
            bbox(target["bbox"])
        else:
            if set(target) != {"probabilities"}:
                raise ValueError("invalid probabilities target")
            distribution(target["probabilities"], set(q.get("criteria", ["true", "false"])))
    assets = []
    for camera, url in zip(CAMERAS, urls, strict=True):
        path = root / url
        if url != f"frames/{row['group_id']}_{camera}.jpg" or not path.resolve().is_relative_to(
            root.resolve()
        ):
            raise ValueError("invalid asset order/path")
        with Image.open(path) as img:
            if img.format != "JPEG" or img.size != (640, 480) or img.mode != "RGB":
                raise ValueError("invalid frame")
            img.load()
        assets.append(dict(path=url, sha256=digest(path)))
    return dict(group_id=row["group_id"], request=request, targets=targets, assets=assets)


def export(index: Path, labels: Path, contract: Contract, seed=42):
    """Join reviewed targets only. Never synthesize supervision from a gripper edge."""

    def keyed(path):
        rows = {}
        for line in path.read_text().splitlines():
            item = json.loads(line)
            key = item["group_id"]
            if key in rows:
                raise ValueError("duplicate group")
            rows[key] = item
        return rows

    candidates, reviewed = keyed(index), keyed(labels)
    if not reviewed.keys() <= candidates.keys():
        raise ValueError("unknown label")
    split = split_episodes((candidates[k]["episode_index"] for k in reviewed), seed)
    records = {"train": [], "calib": [], "test": []}
    for key, item in reviewed.items():
        row = candidates[key]
        record = make_record(row, item["targets"], index.parent, contract)
        records[split[row["episode_index"]]].append(json.dumps(record, allow_nan=False))
    for name, lines in records.items():
        with (index.parent / f"{name}.jsonl").open("x") as stream:
            stream.write("\n".join(lines) + "\n")
    return split
