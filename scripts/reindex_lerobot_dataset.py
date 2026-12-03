"""Create a verified, dense-ID LeRobot v2.1 copy without modifying the source.

Run while collection is stopped. Source changes detected during copying abort
publication; the incomplete sibling directory is retained for inspection.
"""

import argparse
import hashlib
import json
import math
import re
import shutil
from pathlib import Path

import pyarrow as pa
import pyarrow.parquet as pq


def read_jsonl(path):
    return [json.loads(line) for line in path.read_text().splitlines() if line.strip()]


def write_jsonl(path, rows):
    path.write_text("".join(json.dumps(row, ensure_ascii=False) + "\n" for row in rows))


def digest(path):
    value = hashlib.sha256()
    with path.open("rb") as source:
        for block in iter(lambda: source.read(1024 * 1024), b""):
            value.update(block)
    return value.hexdigest()


def artifact_path(info, episode):
    chunk = episode // info["chunks_size"]
    return Path(info["data_path"].format(
        episode_chunk=chunk, chunk_index=chunk, episode_index=episode
    ))


def remap_path(path, mapping, chunks_size):
    if path.parts[0] not in ("data", "videos", "raw"):
        return path
    parts = list(path.parts)
    matched = []
    for i, part in enumerate(parts):
        match = re.fullmatch(r"episode_(\d+)(\..+)?", part)
        if match:
            old = int(match[1])
            if old not in mapping:
                raise ValueError(f"artifact has unlisted episode ID: {path}")
            matched.append(old)
            parts[i] = f"episode_{mapping[old]:06}{match[2] or ''}"
    if not matched or len(set(matched)) != 1:
        raise ValueError(f"unrecognized episode artifact: {path}")
    old = matched[0]
    expected_chunk = f"chunk-{old // chunks_size:03}"
    chunks = [i for i, part in enumerate(parts) if re.fullmatch(r"chunk-\d+", part)]
    if len(chunks) != 1 or parts[chunks[0]] != expected_chunk:
        raise ValueError(f"invalid chunk for episode: {path}")
    parts[chunks[0]] = f"chunk-{mapping[old] // chunks_size:03}"
    return Path(*parts)


def normalize(source, destination):
    source, destination = Path(source).resolve(), Path(destination).resolve()
    if source == destination or source in destination.parents or destination in source.parents:
        raise ValueError("source and destination must be separate directories")
    partial = destination.with_name(destination.name + ".partial")
    if destination.exists() or partial.exists():
        raise FileExistsError("destination or its .partial directory already exists")
    files = sorted(p.relative_to(source) for p in source.rglob("*") if p.is_file())
    if any((source / p).is_symlink() for p in files):
        raise ValueError("symlinked source files are unsupported")
    hashes = {str(p): digest(source / p) for p in files}
    info = json.loads((source / "meta/info.json").read_text())
    if info["codebase_version"] != "v2.1" or info["chunks_size"] <= 0:
        raise ValueError("requires a LeRobot v2.1 dataset with a positive chunks_size")
    episodes = sorted(read_jsonl(source / "meta/episodes.jsonl"), key=lambda row: row["episode_index"])
    ids = [row["episode_index"] for row in episodes]
    if not ids or len(ids) != len(set(ids)) or any(i < 0 for i in ids):
        raise ValueError("episode IDs must be unique nonnegative integers")
    if info["total_episodes"] != len(ids):
        raise ValueError("total_episodes disagrees with episodes metadata")
    mapping = {old: new for new, old in enumerate(ids)}
    stats = read_jsonl(source / "meta/episodes_stats.jsonl")
    if sorted(row["episode_index"] for row in stats) != ids:
        raise ValueError("episode statistics do not match episode metadata")
    # Custom train/validation partitions need an explicit policy; don't silently
    # convert them into a single all-training split.
    if info.get("splits") != {"train": f"0:{len(ids)}"}:
        raise ValueError("only the Rollio all-training split is supported")
    partial.mkdir(parents=True)
    for relative in files:
        target = partial / remap_path(relative, mapping, info["chunks_size"])
        if target.exists():
            raise ValueError(f"destination collision: {relative}")
        target.parent.mkdir(parents=True, exist_ok=True)
        shutil.copy2(source / relative, target)
        if digest(target) != hashes[str(relative)]:
            raise ValueError(f"copy verification failed: {relative}")
    offsets, total = {}, 0
    for episode in episodes:
        old, new = episode["episode_index"], mapping[episode["episode_index"]]
        original = pq.read_table(source / artifact_path(info, old))
        if original.num_rows != episode["length"] or original.num_rows == 0:
            raise ValueError(f"episode {old} length mismatch or empty")
        if set(original["episode_index"].to_pylist()) != {old}:
            raise ValueError(f"episode {old} table IDs disagree")
        updated = original
        for name in ("episode_index", "index", "global_index"):
            if name not in original.column_names:
                continue
            values = [new] * original.num_rows if name == "episode_index" else range(total, total + original.num_rows)
            updated = updated.set_column(updated.schema.get_field_index(name), updated.schema.field(name),
                                         pa.array(values, type=updated.schema.field(name).type))
        target = partial / artifact_path(info, new)
        pq.write_table(updated, target, compression="zstd")
        saved = pq.read_table(target)
        if not saved.equals(updated):
            raise ValueError(f"episode {old} parquet roundtrip failed")
        for name in original.column_names:
            if name not in ("episode_index", "index", "global_index") and not saved[name].equals(original[name]):
                raise ValueError(f"episode {old}: unexpected change in {name}")
        offsets[old] = (total, original.num_rows)
        total += original.num_rows
        episode.setdefault("recording_episode_index", old)
        episode["episode_index"] = new
    if total != info["total_frames"]:
        raise ValueError("total_frames disagrees with table rows")
    for row in stats:
        old = row["episode_index"]
        row.setdefault("recording_episode_index", old)
        row["episode_index"] = mapping[old]
        start, count = offsets[old]
        for name in ("episode_index", "index", "global_index"):
            if name not in row.get("stats", {}):
                continue
            first, last = (mapping[old], mapping[old]) if name == "episode_index" else (start, start + count - 1)
            row["stats"][name] = {"min": [first], "max": [last], "mean": [(first + last) / 2],
                                  "std": [0.0 if name == "episode_index" else math.sqrt((count * count - 1) / 12)], "count": [count]}
    info["total_chunks"] = (len(ids) - 1) // info["chunks_size"] + 1
    write_jsonl(partial / "meta/episodes.jsonl", episodes)
    write_jsonl(partial / "meta/episodes_stats.jsonl", sorted(stats, key=lambda row: row["episode_index"]))
    (partial / "meta/info.json").write_text(json.dumps(info, indent=2, ensure_ascii=False) + "\n")
    # Recheck *all* original files, including metadata, before publishing the copy.
    current = sorted(p.relative_to(source) for p in source.rglob("*") if p.is_file())
    if current != files or any(digest(source / p) != hashes[str(p)] for p in files):
        raise RuntimeError("source changed during migration; .partial copy retained, not published")
    manifest = {"source": str(source), "mapping": mapping, "total_frames": total,
                "source_sha256": hashes, "validation": "file copies hashed; only ID/index table columns changed; source rechecked"}
    (partial / "meta/episode_id_migration.json").write_text(json.dumps(manifest, indent=2) + "\n")
    partial.rename(destination)
    return manifest


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("source", type=Path)
    parser.add_argument("destination", type=Path)
    args = parser.parse_args()
    manifest = normalize(args.source, args.destination)
    print(json.dumps({key: manifest[key] for key in ("source", "mapping", "total_frames")}, indent=2))


if __name__ == "__main__":
    main()
