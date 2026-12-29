"""Offline tests for the legacy PiPER dataset converter."""
import json
import tempfile
from pathlib import Path
import unittest

import numpy as np
import pyarrow as pa
import pyarrow.parquet as pq

from scripts import convert_piper_lerobot_aligned as aligned


class AlignedConversionTests(unittest.TestCase):
    def test_selection_uses_latest_past_even_when_future_is_closer(self):
        targets = np.array([1000, 2000, 3000, 4000])
        source = np.array([100, 2100, 2100, 4000])
        idx, audit = aligned.select(targets, source, 2, "test")
        self.assertEqual(idx.tolist(), [0, 0, 2, 3])
        self.assertEqual(audit["age_us"], [900, 1900, 900, 0])
        self.assertEqual(audit["repeated_rows"], 1)
        for invalid in ([1010], [-1100], [800, 700], []):
            with self.subTest(invalid=invalid), self.assertRaises(ValueError):
                aligned.select(targets, np.array(invalid), 2, "test")

    def test_never_overwrites_existing_or_source_directories(self):
        with tempfile.TemporaryDirectory() as tmp:
            src = Path(tmp) / "source"
            src.mkdir()
            for dest in (src, src / "new", Path(tmp)):
                with self.assertRaisesRegex(ValueError, "new output directory"):
                    aligned.convert(src, dest, aligned.DEFAULT_CONFIG, 1)

    def test_rows_keep_state_order_enable_bits_and_global_indices(self):
        obs = {aligned.state_key(key): np.full((3, width), i + 0.25)
               for i, (key, width) in enumerate(zip(aligned.STATE_FIELDS, (6, 1, 6, 1)))}
        action = np.zeros((3, 16))
        action[0, 7] = action[1, 15] = 1
        with tempfile.TemporaryDirectory() as tmp:
            path = Path(tmp) / "rows.parquet"
            stats = aligned.write_rows(path, 3, 87, 30, aligned.STATE_FIELDS, obs, [action])
            table = pq.read_table(path)
        self.assertEqual(table["index"].to_pylist(), [87, 88, 89])
        self.assertEqual(table["done"].to_pylist(), [False, False, True])
        self.assertEqual(table["observation.state"][0].as_py(), [0.25]*6+[1.25]+[2.25]*6+[3.25])
        self.assertEqual(table["action"].to_pylist(), action.tolist())
        self.assertEqual(stats["action"]["count"], [3])

    def test_parquet_only_keeps_timestamps_and_original_video(self):
        with tempfile.TemporaryDirectory() as tmp:
            src, dest = Path(tmp) / "before", Path(tmp) / "after"
            meta = src / "meta"
            meta.mkdir(parents=True)
            (src / "raw").mkdir()
            (src / "videos").mkdir()
            (src / "videos/fixture.mp4").write_bytes(b"no video decoder needed")
            fields = aligned.STATE_FIELDS
            observations = {aligned.state_key(f): np.full((3, w), i + .1)
                            for i, (f, w) in enumerate(zip(fields, [6, 1, 6, 1]))}
            action = np.zeros((3, 16))
            action[:, 7] = [1, 1, 0]
            rel = "data/chunk-000/episode_000000.parquet"
            stats = aligned.write_rows(src / rel, 0, 0, 30, fields, observations, [action])
            original = pq.read_table(src / rel).drop(["observation.state"])
            original = original.set_column(original.column_names.index("action"), "action",
                                           pa.array(action.tolist(), type=pa.list_(pa.float64())))
            pq.write_table(original, src / rel)
            stats.pop("observation.state")
            features = {k: dict(shape=[v.shape[1]], names=list(map(str, range(v.shape[1]))))
                        for k, v in observations.items()}
            features["action"] = dict(shape=[16], dtype="float64")
            aligned.write_json(meta / "info.json", dict(
                codebase_version="v2.1", fps=30, total_tasks=1, total_episodes=1, chunks_size=1000,
                total_frames=3, splits={"train": "0:1"}, features=features))
            aligned.write_json(meta / "tasks.jsonl", {"task_index": 0, "task": "Test"})
            aligned.write_json(meta / "episodes.jsonl", {"episode_index": 0, "length": 3})
            aligned.write_json(meta / "episodes_stats.jsonl", {"episode_index": 0, "stats": stats})
            aligned.convert(src, dest, aligned.DEFAULT_CONFIG, 1, only_columns=True)
            new = pq.read_table(dest / rel)
            self.assertTrue(new.drop(["observation.state", "action"]).equals(original.drop(["action"])))
            self.assertEqual(new["action"].type.value_type, pa.float32())
            self.assertEqual(new["action"].to_pylist(), action.tolist())
            self.assertEqual(new["observation.state"][0].as_py(),
                             np.column_stack(list(observations.values()))[0].astype("float32").tolist())
            self.assertEqual((dest / "videos/fixture.mp4").read_bytes(), b"no video decoder needed")
            self.assertTrue(pq.read_table(src / rel).equals(original))

    def test_video_repeats_and_skips_selected_source_frames(self):
        try:
            import av
        except ImportError:
            self.skipTest("PyAV required for aligned video tests")
        with tempfile.TemporaryDirectory() as tmp:
            src, dest = Path(tmp) / "in.mp4", Path(tmp) / "out.mp4"
            with av.open(str(src), "w") as f:
                stream = f.add_stream("libx264", rate=30)
                stream.width = stream.height = 64
                for level in (15, 130, 215):
                    frame = av.VideoFrame.from_ndarray(np.full((64, 64, 3), level, np.uint8), format="rgb24")
                    for packet in stream.encode(frame):
                        f.mux(packet)
                for packet in stream.encode():
                    f.mux(packet)
            stats = aligned.transcode(src, dest, aligned.video_pts(src), [0, 0, 2], 30, [64, 64, 3])
            self.assertEqual(stats["count"], [3])
            with av.open(str(dest)) as f:
                values = [frame.to_ndarray(format="rgb24").mean() for frame in f.decode(video=0)]
            np.testing.assert_allclose(values, [15, 15, 215], atol=6)
            np.testing.assert_allclose(aligned.video_pts(dest), [0, 33333, 66667], atol=1)
