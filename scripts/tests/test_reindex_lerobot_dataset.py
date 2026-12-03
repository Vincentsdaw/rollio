import importlib.util
import json
from pathlib import Path
import tempfile
import unittest
from unittest import mock

import pyarrow as pa
import pyarrow.parquet as pq

spec = importlib.util.spec_from_file_location(
    "reindex", Path(__file__).resolve().parents[1] / "reindex_lerobot_dataset.py"
)
reindex = importlib.util.module_from_spec(spec)
spec.loader.exec_module(reindex)


class ReindexTests(unittest.TestCase):
    def fixture(self, root):
        (root / "meta").mkdir(parents=True)
        info = {"codebase_version": "v2.1", "chunks_size": 2, "total_episodes": 2,
                "total_frames": 4, "total_chunks": 3, "splits": {"train": "0:2"},
                "data_path": "data/chunk-{episode_chunk:03d}/episode_{episode_index:06d}.parquet"}
        (root / "meta/info.json").write_text(json.dumps(info))
        episodes, stats = [], []
        for ep in (1, 4):
            path = root / reindex.artifact_path(info, ep)
            path.parent.mkdir(parents=True)
            pq.write_table(pa.table({"episode_index": [ep, ep], "index": [99, 100],
                                     "global_index": [99, 100], "timestamp": [0., 1/30],
                                     "action": [[1., 2.], [3., 4.]]}), path)
            for tree, suffix in (("videos", ".mp4"), ("raw", "/joint.parquet")):
                path = root / f"{tree}/chunk-{ep//2:03}/episode_{ep:06}{suffix}"
                path.parent.mkdir(parents=True, exist_ok=True)
                path.write_bytes(f"original-{tree}-{ep}".encode())
            episodes.append({"episode_index": ep, "length": 2, "controller_start_us": ep*1000})
            stats.append({"episode_index": ep, "stats": {
                name: {"min": [ep], "max": [ep], "mean": [ep], "std": [0], "count": [2]}
                for name in ("episode_index", "index", "global_index")}})
        reindex.write_jsonl(root / "meta/episodes.jsonl", episodes)
        reindex.write_jsonl(root / "meta/episodes_stats.jsonl", stats)
        return info

    def test_sparse_ids_paths_statistics_and_source_preservation(self):
        with tempfile.TemporaryDirectory() as tmp:
            source, target = Path(tmp)/"source", Path(tmp)/"target"
            info = self.fixture(source)
            hashes = {p: reindex.digest(p) for p in source.rglob("*") if p.is_file()}
            manifest = reindex.normalize(source, target)
            self.assertEqual(manifest["mapping"], {1: 0, 4: 1})
            for old, new in manifest["mapping"].items():
                table = pq.read_table(target/reindex.artifact_path(info, new))
                self.assertEqual(table["episode_index"].to_pylist(), [new, new])
                self.assertEqual(table["index"].to_pylist(), [new*2, new*2+1])
                self.assertEqual(table["action"].to_pylist(), [[1., 2.], [3., 4.]])
                self.assertEqual((target/f"videos/chunk-000/episode_{new:06}.mp4").read_bytes(), f"original-videos-{old}".encode())
                self.assertTrue((target/f"raw/chunk-000/episode_{new:06}/joint.parquet").exists())
            stats = reindex.read_jsonl(target/"meta/episodes_stats.jsonl")
            self.assertEqual(stats[1]["recording_episode_index"], 4)
            self.assertEqual(stats[1]["stats"]["episode_index"]["mean"], [1.])
            self.assertEqual(stats[1]["stats"]["index"]["mean"], [2.5])
            self.assertEqual(json.loads((target/"meta/info.json").read_text())["total_chunks"], 1)
            self.assertEqual(hashes, {p: reindex.digest(p) for p in hashes})
            with self.assertRaises(FileExistsError):
                reindex.normalize(source, target)

    def test_source_change_prevents_publishing(self):
        with tempfile.TemporaryDirectory() as tmp:
            source, target = Path(tmp)/"source", Path(tmp)/"target"
            self.fixture(source)
            real_copy = reindex.shutil.copy2
            changed = False
            def copying(src, dst):
                nonlocal changed
                result = real_copy(src, dst)
                if not changed and Path(src).name == "info.json":
                    changed = True
                    Path(src).write_text(Path(src).read_text() + "\n")
                return result
            with mock.patch.object(reindex.shutil, "copy2", side_effect=copying):
                with self.assertRaisesRegex(RuntimeError, "source changed"):
                    reindex.normalize(source, target)
            self.assertFalse(target.exists())
            self.assertTrue(target.with_name("target.partial").exists())

    def test_length_mismatch_and_nested_output_are_rejected(self):
        with tempfile.TemporaryDirectory() as tmp:
            source, target = Path(tmp)/"source", Path(tmp)/"target"
            self.fixture(source)
            with self.assertRaisesRegex(ValueError, "separate"):
                reindex.normalize(source, source/"nested")
            rows = reindex.read_jsonl(source/"meta/episodes.jsonl")
            rows[0]["length"] = 99
            reindex.write_jsonl(source/"meta/episodes.jsonl", rows)
            with self.assertRaisesRegex(ValueError, "length"):
                reindex.normalize(source, target)
            self.assertFalse(target.exists())


if __name__ == "__main__":
    unittest.main()
