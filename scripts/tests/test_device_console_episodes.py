import fcntl
import json
import sys
import tempfile
import unittest
from pathlib import Path
from unittest.mock import patch

sys.path.insert(0, str(Path(__file__).resolve().parents[1]))
from device_console_episodes import LOCK, PENDING, discard_last_episode, json_line, last_save_receipt


class EpisodeUndoTests(unittest.TestCase):
    def setUp(self):
        temporary = tempfile.TemporaryDirectory()
        self.addCleanup(temporary.cleanup)
        self.root = Path(temporary.name).resolve()
        self.session = "a" * 32
        self.root.joinpath(LOCK).write_text(self.session)
        self.paths = []
        for episode in (0, 1):
            paths = [
                f"data/chunk-000/episode_{episode:06}.parquet",
                f"videos/chunk-000/camera/episode_{episode:06}.mp4",
                f"raw/chunk-000/episode_{episode:06}/feedback.parquet",
            ]
            for path in paths:
                target = self.root / path
                target.parent.mkdir(parents=True, exist_ok=True)
                target.write_text(path)
            self.paths.append(paths)
        info = {
            "codebase_version": "v2.1", "chunks_size": 1000, "total_episodes": 2,
            "splits": {"train": "0:2"}, "total_chunks": 1, "total_frames": 5, "total_videos": 2,
            "data_path": "data/chunk-{episode_chunk:03d}/episode_{episode_index:06d}.parquet",
            "video_path": "videos/chunk-{episode_chunk:03d}/{video_key}/episode_{episode_index:06d}.mp4",
            "raw_path": "raw/chunk-{chunk_index:03d}/episode_{episode_index:06d}",
            "features": {"camera": {"dtype": "video"}},
        }
        self.rows = [
            {"episode_index": 0, "recording_episode_index": 2, "length": 2, "controller_start_us": 20},
            {"episode_index": 1, "recording_episode_index": 5, "length": 3, "controller_start_us": 50},
        ]
        (self.root / "meta").mkdir()
        (self.root / "meta/info.json").write_bytes(json_line(info))
        (self.root / "meta/episodes.jsonl").write_bytes(b"".join(map(json_line, self.rows)))
        (self.root / "meta/episodes_stats.jsonl").write_bytes(b"".join(
            json_line({"episode_index": row["episode_index"]}) for row in self.rows
        ))
        log = ("rollio: timestamp_us=52 [RECORDING] episode=5 start_us=50; X stops recording\n"
               f"rollio: timestamp_us=85 [SAVED] episode=5 output={self.root}\n")
        self.receipt = last_save_receipt(log)

    def test_new_receipt_matches_recording_attempt_and_final_dataset_index(self):
        log = ("rollio: timestamp_us=52 [RECORDING] dataset_episode=2 recording_attempt=5 start_us=50; X stops recording\n"
               "rollio: timestamp_us=60 [RECORDING] dataset_episode=2 recording_attempt=6 start_us=59; X stops recording\n"
               f"rollio: timestamp_us=85 [SAVED] dataset_episode=1 recording_attempt=5 output={self.root}\n")
        receipt = last_save_receipt(log)
        self.assertEqual((receipt["recording_index"], receipt["dataset_index"], receipt["start_us"]), (5, 1, 50))
        with self.assertRaisesRegex(ValueError, "最新一集已变化"):
            discard_last_episode(self.root, {**receipt, "dataset_index": 2}, self.session)
        result = discard_last_episode(self.root, receipt, self.session)
        self.assertEqual((result["episode"], result["remaining"]), (1, 1))

    def test_moves_only_latest_episode_and_preserves_recovery_copy(self):
        result = discard_last_episode(self.root, self.receipt, self.session)
        self.assertEqual((result["episode"], result["remaining"]), (1, 1))
        backup = Path(result["backup"])
        for path in self.paths[0]:
            self.assertEqual((self.root / path).read_text(), path)
        for path in self.paths[1]:
            self.assertFalse((self.root / path).exists())
            self.assertEqual((backup / path).read_text(), path)
        info = json.loads((self.root / "meta/info.json").read_text())
        self.assertEqual((info["total_episodes"], info["total_frames"], info["total_videos"]), (1, 2, 1))
        self.assertEqual(info["splits"], {"train": "0:1"})
        self.assertEqual(json.loads((self.root / "meta/episodes.jsonl").read_text()), self.rows[0])
        with self.assertRaisesRegex(ValueError, "最新一集已变化"):
            discard_last_episode(self.root, self.receipt, self.session)

    def test_rejects_other_writer_and_concurrent_storage(self):
        with self.assertRaisesRegex(ValueError, "不支持在线撤销"):
            discard_last_episode(self.root, self.receipt, "b" * 32)
        with (self.root / LOCK).open("rb") as lock:
            fcntl.flock(lock, fcntl.LOCK_EX | fcntl.LOCK_NB)
            with self.assertRaisesRegex(ValueError, "正在写入"):
                discard_last_episode(self.root, self.receipt, self.session)
        self.assertTrue((self.root / self.paths[1][0]).exists())

    def test_rolls_back_moved_files_when_metadata_publish_fails(self):
        from device_console_episodes import replace_bytes
        stats_file = self.root / "meta/episodes_stats.jsonl"
        original = stats_file.read_bytes()
        def fail_once(path, content):
            if path == stats_file and content != original:
                raise OSError("injected write failure")
            replace_bytes(path, content)
        with patch("device_console_episodes.replace_bytes", side_effect=fail_once):
            with self.assertRaisesRegex(OSError, "injected write failure"):
                discard_last_episode(self.root, self.receipt, self.session)
        self.assertEqual(stats_file.read_bytes(), original)
        self.assertTrue(all((self.root / path).exists() for path in self.paths[1]))
        self.assertFalse((self.root / PENDING).exists())
