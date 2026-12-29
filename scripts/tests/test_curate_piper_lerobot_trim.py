"""Small CPU-only end-to-end trim, metadata and failure tests."""

import json
from pathlib import Path
from tempfile import TemporaryDirectory
import unittest

import av
import numpy as np
import pyarrow as pa
import pyarrow.parquet as pq

from scripts import curate_piper_lerobot_trim as trim


def example():
    state = np.zeros((150, 14))
    action = np.zeros((150, 16))
    state[13:130, 7] = 0.2
    state[130:132, 7] = 0.07
    action[10:130, 8] = 0.2
    state[:, [6, 13]] = action[:, [6, 14]] = 0.1
    state[30:100, [6, 13]] = action[29:99, [6, 14]] = 0.04
    action[:110, [7, 15]] = 1
    return state, action


class TrimTests(unittest.TestCase):
    def test_earliest_onset_and_final_suffix(self):
        s, a = example()
        s[80, 7] = .07  # A momentary return during the task cannot end it.
        item = trim.plan(s, a, trim.Criteria())
        self.assertEqual((item["trim_start"], item["trim_end"]), (6, 130))
        self.assertEqual(item["disable_frame"], 110)
        self.assertEqual(item["release_frames"], [100, 100])
        self.assertEqual(item["after"]["onset"], 4)
        s[2, 0] = .016
        self.assertEqual(trim.plan(s, a, trim.Criteria())["trim_start"], 0)
        self.assertEqual(trim.plan(s, a, trim.Criteria(return_radius=.05))["trim_end"], 132)

    def test_reject_ambiguous_or_short(self):
        for case in ("static", "no_return", "no_release", "no_disable", "bad", "short", "early_grip"):
            with self.subTest(case=case), self.assertRaises(ValueError):
                s, a = example()
                if case == "static":
                    a[:, 8] = s[:, 7] = 0
                if case == "no_return":
                    s[-1, 7] = .3
                if case == "no_release":
                    s[-1, 6] = .03
                if case == "no_disable":
                    a[-1, 15] = 1
                if case == "bad":
                    s[4, 0] = np.nan
                if case == "short":
                    s[98:, 7] = 0
                if case == "early_grip":
                    a[1, 14] = 0
                trim.plan(s, a, trim.Criteria())
        for kw in (dict(min_length=20), dict(return_radius=.04), dict(lead_in=-1)):
            with self.assertRaises(ValueError):
                trim.Criteria(**kw)

    def test_protect_directories(self):
        with TemporaryDirectory() as tmp:
            src = Path(tmp) / "src"
            src.mkdir()
            for dst in (src, src / "child", src.parent):
                with self.assertRaises(ValueError):
                    trim.curate(src, dst, overwrite=True)
            dst = Path(tmp) / "existing"
            dst.mkdir()
            for overwrite in (False, True):
                with self.assertRaises(FileExistsError):
                    trim.curate(src, dst, overwrite=overwrite)

    def test_dataset(self):
        with TemporaryDirectory() as tmp:
            src, dst = Path(tmp) / "src", Path(tmp) / "dst"
            (src / "meta").mkdir(parents=True)
            info = dict(codebase_version="v2.1", fps=30, total_episodes=2, total_frames=300, chunks_size=1000,
                        data_path="{episode_index}.parquet", video_path="{episode_index}-{video_key}.mp4",
                        features={camera: dict(dtype="video") for camera in trim.CAMERAS})
            trim.write_json(src / "meta/info.json", info)
            trim.write_rows(src / "meta/episodes.jsonl", [dict(episode_index=i, length=150) for i in range(2)])
            trim.write_rows(src / "meta/tasks.jsonl", [dict(task_index=0, task="pour")])
            s, a = example()
            for ep in range(2):
                i = np.arange(150)
                table = pa.table({"observation.state": s.tolist(), "action": a.tolist(),
                                  "frame_index": i, "index": i, "global_index": i, "timestamp": i / 30,
                                  "episode_index": i * 0 + ep, "done": i == 149})
                pq.write_table(table, src / f"{ep}.parquet")
                for key in trim.CAMERAS:
                    with av.open(str(src / f"{ep}-{key}.mp4"), "w") as video:
                        stream = video.add_stream("libx264", rate=30)
                        stream.width = stream.height = 16
                        for j in i:
                            frame = av.VideoFrame.from_ndarray(np.full((16, 16, 3), j, np.uint8), format="rgb24")
                            video.mux(stream.encode(frame))
                        video.mux(stream.encode())
            manifest = trim.curate(src, dst)
            self.assertEqual(manifest, json.loads((dst / "trim_manifest.json").read_text()))
            self.assertEqual(manifest["verified_videos"], 6)
            self.assertEqual(manifest["before"]["home_end"], 36)
            self.assertEqual(manifest["after"]["home_start_fraction"], 1)
            self.assertIsNone(manifest["after"]["end_quiet_fraction"])
            self.assertEqual(manifest["after"]["frames"], 248)
            self.assertEqual(manifest["leading_removed_median"], 6)
            self.assertEqual(manifest["trailing_removed_median"], 20)
            rows = pq.read_table(dst / "1.parquet")
            self.assertEqual(rows["index"].to_pylist(), list(range(124, 248)))
            self.assertEqual(rows["global_index"].to_pylist(), rows["index"].to_pylist())
            self.assertEqual(rows["frame_index"].to_pylist(), list(range(124)))
            self.assertEqual(rows["done"].to_pylist(), [False] * 123 + [True])
            np.testing.assert_allclose(rows["timestamp"].to_numpy(), np.arange(124) / 30)
            np.testing.assert_array_equal(rows["action"].to_pylist(), a[6:130])
            stats = json.loads((dst / "meta/episodes_stats.jsonl").read_text().splitlines()[1])["stats"]
            self.assertEqual(stats["index"]["min"], [124])
            self.assertEqual(stats["index"]["count"], [124])
            self.assertEqual(np.shape(stats[trim.CAMERAS[0]]["mean"]), (3, 1, 1))
            with self.assertRaises(FileExistsError):
                trim.curate(src, dst)
            with self.assertRaisesRegex(ValueError, "decoded 150"):
                trim.trim_video(src / f"0-{trim.CAMERAS[0]}.mp4", src / "bad.mp4", 149, 6, 130)


if __name__ == "__main__":
    unittest.main()
