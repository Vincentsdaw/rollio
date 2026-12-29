import json

import av
import pyarrow as pa
import pyarrow.parquet as pq
import pytest
from PIL import Image

from rollio_harness.core.types import CAMERAS
from rollio_harness.data.export_valen_jsonl import export, make_record
from rollio_harness.data.extract_keyframes import extract, sample_frames, transitions
from rollio_harness.state.audit import digest


def episode(root, ep):
    name = f"episode_{ep:06d}"
    states = [
        [0.0] * 6 + [left] + [0.0] * 6 + [right]
        for left, right in ((0.1, 0.1), (0.02, 0.1), (0.1, 0.03))
    ]
    assert transitions(states, 85, 25) == {1: ["left_close"], 2: ["left_open"]}
    path = root / "data/chunk-000"
    path.mkdir(parents=True, exist_ok=True)
    pq.write_table(
        pa.table(
            {"episode_index": [ep] * 3, "frame_index": [0, 1, 2], "observation.state": states}
        ),
        path / (name + ".parquet"),
    )
    for camera in CAMERAS:
        folder = root / "videos/chunk-000" / f"observation.images.{camera}__color"
        folder.mkdir(parents=True, exist_ok=True)
        with av.open(str(folder / (name + ".mp4")), "w") as f:
            stream = f.add_stream("mpeg4", rate=30)
            stream.codec_context.width, stream.codec_context.height = 640, 480
            for i in range(3):
                for packet in stream.encode(
                    av.VideoFrame.from_image(Image.new("RGB", (640, 480), (i, 0, 0)))
                ):
                    f.mux(packet)
            for packet in stream.encode():
                f.mux(packet)


def test_export(cfg, tmp_path):
    root = tmp_path / "aligned"
    (root / "meta").mkdir(parents=True)
    (root / "meta/info.json").write_text(
        json.dumps(
            dict(codebase_version="v2.1", fps=30, features={"observation.state": {"shape": [14]}})
        )
    )
    for ep in range(4):
        episode(root, ep)
    contract = cfg.task_contracts.arrange_book_and_cup
    index = extract(root, tmp_path / "out")
    rows = list(map(json.loads, index.read_text().splitlines()))
    assert len(rows) == 12
    assert rows[0]["events"] == ["initial"]
    assert rows[2]["events"] == [
        "left_open",
        "right_close",
        "final",
        "post_open_1s_clipped",
        "post_open_3s_clipped",
    ]
    targets = {}
    for k, q in contract.questions.items():
        if q.type == "bbox":
            targets[k] = {"bbox": [0, 0.1, 0.4, 1]}
        else:
            targets[k] = {
                "probabilities": {
                    key: float(i == 0)
                    for i, key in enumerate(getattr(q, "criteria", ["true", "false"]))
                }
            }
    labels = tmp_path / "labels.jsonl"
    labels.write_text(
        "".join(json.dumps(dict(group_id=r["group_id"], targets=targets)) + "\n" for r in rows)
    )
    export(index, labels, contract)
    seen = {}
    for name in ("train", "calib", "test"):
        lines = (index.parent / (name + ".jsonl")).read_text().splitlines()
        assert lines
        for line in lines:
            record = json.loads(line)
            assert set(record) == {"request", "group_id", "targets", "assets"}
            assert record["targets"] == targets and len(record["request"]["questions"]) == 5
            ep = record["group_id"].split("_")[0]
            assert seen.setdefault(ep, name) == name
            content = record["request"]["state"]["messages"][0]["content"]
            assert len(content) == 4 and len(record["assets"]) == 3
            for image, asset in zip(content[1:], record["assets"], strict=True):
                assert asset["path"] == image["image_url"]["url"] and asset["sha256"] == digest(
                    index.parent / asset["path"]
                )
    assert len(seen) == 4
    for bad in (
        [0.0, 0.0, 1.01, 0.5],
        [0.0, 0.0, 0.0, 0.5],
        [True, 0.0, 1.0, 1.0],
        [0.0, 0.0, float("nan"), 1.0],
    ):
        with pytest.raises(ValueError):
            make_record(rows[0], dict(targets, cup_box={"bbox": bad}), index.parent, contract)
    with pytest.raises(ValueError):
        make_record(
            rows[0],
            dict(targets, bimanual_safe_clear={"probabilities": {"true": 1}}),
            index.parent,
            contract,
        )


def test_sampling_offsets():
    closed = [0.0] * 14
    opened = ([0.0] * 6 + [0.1]) * 2
    assert sample_frames([closed], 30) == {0: ["initial", "final"]}
    assert sample_frames([closed] * 5, 30) == {0: ["initial"], 4: ["final"]}
    frames = sample_frames([closed] * 5 + [opened] * 100, 30)
    assert list(frames) == [0, 5, 35, 95, 104]
    assert frames[5] == ["left_open", "right_open"]
    assert frames[35] == ["post_open_1s"] and frames[95] == ["post_open_3s"]
    frames = sample_frames([closed, opened, closed, opened, opened], 2)
    assert set(frames[3]) == {"left_open", "right_open", "post_open_1s"}
    assert frames[4].count("post_open_3s_clipped") == 1
