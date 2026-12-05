import importlib.util
import json
import shutil
import subprocess
import tempfile
import unittest
from pathlib import Path

import pyarrow as pa
import pyarrow.parquet as pq

SCRIPT = Path(__file__).resolve().parents[1] / "check_episode_alignment.py"
spec = importlib.util.spec_from_file_location("alignment", SCRIPT)
alignment = importlib.util.module_from_spec(spec)
spec.loader.exec_module(alignment)


class AlignmentTests(unittest.TestCase):
    def fixture(self, root, widths):
        features = {}
        names, actions = [], []
        columns = {"timestamp": [i / 30 for i in range(3)]}
        raw = root / "raw/chunk-000/episode_000000"
        raw.mkdir(parents=True)
        for device, width in enumerate(widths):
            channel = f"arbitrary_{device}__arm"
            values = [[float(device + i)] * width for i in range(3)]
            columns[f"observation.state.{channel}.joint_position"] = values
            features[f"observation.state.{channel}.joint_position"] = {"shape": [width]}
            names += [f"{channel}.target.{i}" for i in range(width)]
            actions.append(values)
            for kind in ("target", "joint_position"):
                pq.write_table(
                    pa.table({"timestamp_us_rel": [0, 33333, 66667], "values": values}),
                    raw / f"{channel}__{kind}.parquet",
                )
        columns["action"] = [[v for values in actions for v in values[i]] for i in range(3)]
        features["action"] = {"names": names, "shape": [len(names)]}
        (root / "data/chunk-000").mkdir(parents=True)
        (root / "meta").mkdir()
        pq.write_table(pa.table(columns), root / "data/chunk-000/episode_000000.parquet")
        info = {"codebase_version": "v2.1", "fps": 30, "chunks_size": 1000, "features": features}
        (root / "meta/info.json").write_text(json.dumps(info))
        return info

    def test_single_six_seven_and_dual_arm_metadata_and_mismatch(self):
        for widths in ([6], [7], [6, 6]):
            with self.subTest(widths=widths), tempfile.TemporaryDirectory() as directory:
                root = Path(directory)
                self.fixture(root, widths)
                report = alignment.check(root, 0)
                self.assertTrue(report["passed"])
                self.assertEqual(len(report["joint_feedback_skew"]), len(widths) - 1)
                target = root / "raw/chunk-000/episode_000000/arbitrary_0__arm__target.parquet"
                data = pq.read_table(target).to_pydict()
                data["values"][1][0] += 1
                pq.write_table(pa.table(data), target)
                self.assertFalse(alignment.check(root, 0)["passed"])

    def test_trimmed_training_origin_and_float32_actions(self):
        with tempfile.TemporaryDirectory() as directory:
            root = Path(directory)
            self.fixture(root, [6, 6])
            (root / "meta/episodes.jsonl").write_text(
                json.dumps(
                    {
                        "episode_index": 0,
                        "controller_start_us": 1000000,
                        "training_start_us": 1034000,
                    }
                )
                + "\n"
            )
            for path in (root / "raw/chunk-000/episode_000000").glob("*.parquet"):
                data = pq.read_table(path).to_pydict()
                data["timestamp_us_rel"] = [t + 34000 for t in data["timestamp_us_rel"]]
                pq.write_table(pa.table(data), path)
            self.assertTrue(alignment.check(root, 0)["passed"])
        rounded = alignment.struct.unpack("f", alignment.struct.pack("f", 0.123456789))[0]
        metrics, _ = alignment.compare_stream(
            [0], [[0.123456789]], [[rounded]], [0], 1, 100, "float32"
        )
        self.assertEqual(metrics["row_value_mismatch"], 0)

    def test_missing_prior_and_stale_feedback_are_detected(self):
        metrics, _ = alignment.compare_stream([1000], [[1.0]], [[1.0], [1.0]], [0, 100000], 1, 15)
        self.assertEqual(metrics["frames_without_prior"], 1)
        self.assertEqual(metrics["frames_over_age_limit"], 1)

    @unittest.skipUnless(shutil.which("ffmpeg") and shutil.which("ffprobe"), "FFmpeg required")
    def test_three_rgb_videos_and_missing_view(self):
        with tempfile.TemporaryDirectory() as directory:
            root = Path(directory)
            info = self.fixture(root, [6, 6])
            info["video_path"] = (
                "videos/chunk-{episode_chunk:03d}/{video_key}/episode_{episode_index:06d}.mp4"
            )
            paths = []
            for name, color in (
                ("wrist_left", "red"),
                ("wrist_right", "green"),
                ("third_person", "blue"),
            ):
                channel = f"{name}__color"
                path = root / f"videos/chunk-000/observation.images.{channel}/episode_000000.mp4"
                path.parent.mkdir(parents=True)
                subprocess.run(
                    [
                        "ffmpeg",
                        "-v",
                        "error",
                        "-f",
                        "lavfi",
                        "-i",
                        f"color=c={color}:s=64x48:r=30",
                        "-frames:v",
                        "3",
                        "-c:v",
                        "libx264",
                        "-bf",
                        "0",
                        str(path),
                    ],
                    check=True,
                    timeout=30,
                )
                info["features"][f"observation.images.{channel}"] = {
                    "dtype": "video",
                    "shape": [48, 64, 3],
                }
                paths.append(path)
            (root / "meta/info.json").write_text(json.dumps(info))
            report = alignment.check(root, 0)
            self.assertTrue(report["passed"])
            self.assertEqual(len(report["videos"]), 3)
            paths[1].unlink()
            with self.assertRaisesRegex(ValueError, "expected one recorded video"):
                alignment.check(root, 0)


if __name__ == "__main__":
    unittest.main()
