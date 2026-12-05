import importlib.util
import json
import shutil
import subprocess
import sys
import tempfile
import unittest
from pathlib import Path
from unittest.mock import Mock, patch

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
        (root / "meta/episodes.jsonl").write_text(json.dumps({
            "episode_index": 0, "controller_start_us": 1000000,
            "controller_stop_us": 1100000, "length": 3,
        }) + "\n")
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
                        "controller_stop_us": 1101000,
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

    def test_missing_window_requires_review(self):
        with tempfile.TemporaryDirectory() as directory:
            root = Path(directory)
            self.fixture(root, [6])
            (root / "meta/episodes.jsonl").unlink()
            report = alignment.check(root, 0)
            self.assertTrue(report["alignment_passed"])
            self.assertFalse(report["passed"])
            self.assertEqual(report["technical_status"], "review")
            self.assertIn("window unavailable", report["warnings"][0])

    def test_raw_stop_boundary_and_nontraining_disorder_are_reported(self):
        with tempfile.TemporaryDirectory() as directory:
            root = Path(directory)
            self.fixture(root, [6])
            raw = root / "raw/chunk-000/episode_000000/extra__end_pose.parquet"
            pq.write_table(pa.table({
                "timestamp_us_rel": [-5000, 5000, 4000, 100001],
                "values": [[0.0], [1.0], [2.0], [3.0]],
            }), raw)
            report = alignment.check(root, 0)
            metrics = report["raw_streams"]["extra__end_pose"]
            self.assertEqual(metrics["samples_before_start"], 1)
            self.assertEqual(metrics["samples_after_stop"], 1)
            self.assertEqual(metrics["out_of_order"], 1)
            self.assertTrue(report["alignment_passed"])
            self.assertFalse(report["passed"])
            self.assertEqual(report["technical_status"], "review")

    def test_video_short_gap_and_window_boundaries_are_visible(self):
        frames = [-0.002, 0.0, 0.033, 0.100, 0.105]
        ffprobe = {"frames": [{"best_effort_timestamp_time": str(t)} for t in frames],
                   "streams": [{"width": 64, "height": 48}]}
        with patch.object(alignment.subprocess, "run", return_value=Mock(stdout=json.dumps(ffprobe))):
            metrics = alignment.video_metrics(
                "example.mp4", [0, 33333, 66667], {"shape": [48, 64, 3]}, 100,
                warning_gap_ms=50, duration_us=100000,
            )
        self.assertTrue(metrics["passed"])
        self.assertEqual(metrics["frame_gaps_over_warning_limit"], 1)
        self.assertEqual(metrics["frame_gap_examples"][0]["gap_ms"], 67.0)
        self.assertEqual(metrics["frames_before_start"], 1)
        self.assertEqual(metrics["frames_after_stop"], 1)

    def test_video_warning_changes_episode_status(self):
        with tempfile.TemporaryDirectory() as directory:
            root = Path(directory)
            info = self.fixture(root, [6])
            channel = "observation.images.wrist_left__color"
            info["features"][channel] = {"dtype": "video", "shape": [48, 64, 3]}
            info["video_path"] = "videos/{video_key}/episode_{episode_index:06d}.mp4"
            (root / "meta/info.json").write_text(json.dumps(info))
            path = root / f"videos/{channel}/episode_000000.mp4"
            path.parent.mkdir(parents=True)
            path.touch()
            ffprobe = {
                "frames": [{"best_effort_timestamp_time": str(t)} for t in (0, .033, .100)],
                "streams": [{"width": 64, "height": 48}],
            }
            with patch.object(alignment.subprocess, "run", return_value=Mock(stdout=json.dumps(ffprobe))):
                report = alignment.check(root, 0)
            self.assertTrue(report["alignment_passed"])
            self.assertEqual(report["technical_status"], "review")
            self.assertFalse(report["passed"])
            self.assertIn("video has a gap", report["warnings"][0])

    def test_batch_audit_continues_after_missing_episode_files(self):
        with tempfile.TemporaryDirectory() as directory:
            root = Path(directory)
            self.fixture(root, [6])
            with (root / "meta/episodes.jsonl").open("a") as output:
                output.write(json.dumps({"episode_index": 1, "length": 3}) + "\n")
            report = alignment.check_all(root)
            self.assertEqual(report["episodes_checked"], 2)
            self.assertEqual(report["status_counts"], {"passed": 1, "review": 0, "failed": 1})
            self.assertFalse(report["passed"])
            self.assertIn("error", report["episodes"][1])

    def test_batch_command_exit_code_and_json(self):
        with tempfile.TemporaryDirectory() as directory:
            root = Path(directory)
            self.fixture(root, [6])
            cmd = [sys.executable, str(SCRIPT), str(root), "--all"]
            result = subprocess.run(cmd, capture_output=True, text=True, timeout=30)
            self.assertEqual(result.returncode, 0, result.stderr)
            self.assertEqual(json.loads(result.stdout)["status_counts"]["passed"], 1)
            with (root / "meta/episodes.jsonl").open("a") as output:
                output.write(json.dumps({"episode_index": 1, "length": 3}) + "\n")
            result = subprocess.run(cmd, capture_output=True, text=True, timeout=30)
            self.assertEqual(result.returncode, 1, result.stderr)
            self.assertEqual(json.loads(result.stdout)["status_counts"]["failed"], 1)

    def test_batch_flags_metadata_count_and_sparse_episode_ids(self):
        with tempfile.TemporaryDirectory() as directory:
            root = Path(directory)
            info = self.fixture(root, [6])
            info["total_episodes"] = 3
            (root / "meta/info.json").write_text(json.dumps(info))
            with (root / "meta/episodes.jsonl").open("a") as output:
                output.write(json.dumps({"episode_index": 2, "length": 3}) + "\n")
            report = alignment.check_all(root)
            self.assertFalse(report["passed"])
            self.assertEqual(len(report["dataset_warnings"]), 2)
            self.assertIn("not contiguous", report["dataset_warnings"][1])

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
