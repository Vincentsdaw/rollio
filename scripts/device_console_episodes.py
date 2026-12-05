"""Move the last committed LeRobot episode out of the dataset, with recovery data."""

import fcntl
import json
import os
import re
import tempfile
import time
from pathlib import Path


LOCK = ".rollio-dataset.lock"
PENDING = ".rollio-undo-pending"
DISCARDED = ".rollio-discarded"
METADATA = ("meta/episodes.jsonl", "meta/episodes_stats.jsonl", "meta/info.json")


def last_save_receipt(log):
    saved = list(re.finditer(
        r"(?m)^rollio: timestamp_us=(?P<id>\d+) \[SAVED\] "
        r"(?:dataset_episode=(?P<dataset>\d+) recording_attempt=|episode=)"
        r"(?P<attempt>\d+) output=(?P<output>.+)$", log,
    ))
    if not saved:
        return None
    receipt = saved[-1]
    recording = int(receipt["attempt"])
    start = list(re.finditer(
        rf"(?m)^rollio: timestamp_us=\d+ \[RECORDING\] "
        rf"(?:dataset_episode=(?:\d+|unknown) recording_attempt=|episode=){recording} start_us=(\d+);",
        log[:receipt.start()],
    ))
    if not start:
        return None
    result = {"id": receipt["id"], "recording_index": recording,
              "start_us": int(start[-1][1]), "output": receipt["output"]}
    if receipt["dataset"] is not None:
        result["dataset_index"] = int(receipt["dataset"])
    return result


def replace_bytes(path, content):
    with tempfile.NamedTemporaryFile(dir=path.parent, prefix=".rollio-", delete=False) as handle:
        temporary = Path(handle.name)
        try:
            if path.is_file():
                os.fchmod(handle.fileno(), path.stat().st_mode & 0o777)
            handle.write(content)
            handle.flush()
            os.fsync(handle.fileno())
            os.replace(temporary, path)
        finally:
            temporary.unlink(missing_ok=True)


def json_line(value):
    return (json.dumps(value, ensure_ascii=False) + "\n").encode()


def episode_artifacts(root, info, episode):
    chunk = episode // info["chunks_size"]
    fields = {"episode_chunk": chunk, "chunk_index": chunk, "episode_index": episode}
    data = Path(info["data_path"].format(**fields))
    videos = [Path(info["video_path"].format(video_key=name, **fields))
              for name, item in info["features"].items() if item["dtype"] == "video"]
    raw = [Path(info["raw_path"].format(**fields))] if info.get("raw_path") else []
    artifacts = [(data, "data"), *((path, "videos") for path in videos), *((path, "raw") for path in raw)]
    for path, tree in artifacts:
        candidate = root / path
        expected_type = candidate.is_dir() if tree == "raw" else candidate.is_file()
        if (not path.parts or path.parts[0] != tree or ".." in path.parts
                or candidate.resolve() != candidate or not expected_type):
            raise ValueError(f"撤销前无法核对该集的文件：{path}")
    return [path for path, _ in artifacts], len(videos)


def recover_pending(root):
    pending = root / PENDING
    if not pending.exists():
        return
    entry = json.loads(pending.read_text())
    if not re.fullmatch(r"episode_\d{6,}-\d+", entry["name"]):
        raise ValueError("撤销恢复记录无效。")
    backup = root / DISCARDED / entry["name"]
    if backup.resolve() != backup:
        raise ValueError("撤销恢复路径无效。")
    for relative in entry["files"]:
        relative = Path(relative)
        if not relative.parts or relative.parts[0] not in ("data", "videos", "raw") or ".." in relative.parts:
            raise ValueError("撤销恢复记录包含无效文件路径。")
        source, destination = backup / relative, root / relative
        if source.resolve() != source or destination.resolve() != destination:
            raise ValueError(f"撤销恢复路径无效：{relative}")
        if source.exists():
            if destination.exists():
                raise ValueError(f"撤销恢复文件发生冲突：{relative}")
            source.rename(destination)
        elif not destination.exists():
            raise ValueError(f"撤销后找不到原文件或恢复副本：{relative}")
    for relative in METADATA:
        replace_bytes(root / relative, (backup / relative).read_bytes())
    if entry.get("writer_session"):
        notice = undo_notice_path(root, entry["writer_session"])
        if entry["previous_notice"]:
            replace_bytes(notice, json_line(entry["previous_notice"]))
        else:
            notice.unlink(missing_ok=True)
    pending.unlink()


def undo_notice_path(root, writer_session):
    if not re.fullmatch(r"[0-9a-f]{32}", writer_session):
        raise ValueError("采集会话编号无效。")
    return root / DISCARDED / f"session-{writer_session}.json"


def recover_discard_if_needed(root):
    if root is None or not (root / PENDING).exists():
        return
    with (root / LOCK).open("a+b") as lock:
        fcntl.flock(lock, fcntl.LOCK_EX | fcntl.LOCK_NB)
        recover_pending(root)


def discard_last_episode(root, receipt, writer_session=None):
    root = root.resolve(strict=True)
    with (root / LOCK).open("a+b") as lock:
        try:
            fcntl.flock(lock, fcntl.LOCK_EX | fcntl.LOCK_NB)
        except BlockingIOError as exc:
            raise ValueError("正在写入采集数据，请等保存完成后重试。") from exc
        if writer_session is not None:
            lock.seek(0)
            if lock.read().decode() != writer_session:
                raise ValueError("当前采集进程不支持在线撤销，请停止采集后重试。")
        recover_pending(root)
        originals = {path: (root / path).read_bytes() for path in METADATA}
        episodes = [json.loads(line) for line in originals[METADATA[0]].splitlines() if line.strip()]
        stats = [json.loads(line) for line in originals[METADATA[1]].splitlines() if line.strip()]
        info = json.loads(originals[METADATA[2]])
        count = len(episodes)
        if (info.get("codebase_version") != "v2.1" or not count
                or info["total_episodes"] != count
                or info["splits"] != {"train": f"0:{count}"}
                or [row["episode_index"] for row in episodes] != list(range(count))
                or [row["episode_index"] for row in stats] != list(range(count))
                or info["total_frames"] != sum(row["length"] for row in episodes)):
            raise ValueError("数据集索引与当前撤销规则不匹配，请先检查元数据。")
        latest = episodes[-1]
        episode = latest["episode_index"]
        recording = latest.get("recording_episode_index", latest.get("controller_episode_index", episode))
        if (receipt.get("dataset_index", episode) != episode
                or recording != receipt["recording_index"]
                or latest.get("controller_start_us") != receipt["start_us"]):
            raise ValueError("数据集的最新一集已变化，请以最新保存回执为准。")
        artifacts, video_count = episode_artifacts(root, info, episode)
        if info["total_videos"] < video_count:
            raise ValueError("视频文件数量与数据集元数据不一致。")
        info["total_episodes"] = count - 1
        info["total_frames"] -= latest["length"]
        info["total_videos"] -= video_count
        info["total_chunks"] = (count - 2) // info["chunks_size"] + 1 if count > 1 else 0
        info["splits"]["train"] = f"0:{count - 1}"
        updates = (b"".join(map(json_line, episodes[:-1])),
                   b"".join(map(json_line, stats[:-1])), json_line(info))

        backup = root / DISCARDED / f"episode_{episode:06}-{time.time_ns()}"
        if backup.resolve() != backup:
            raise ValueError("撤销备份路径无效。")
        backup.mkdir(parents=True)
        entry = {"name": backup.name, "files": [str(path) for path in artifacts],
                 "receipt": receipt, "episode_index": episode}
        if writer_session is not None:
            notice = undo_notice_path(root, writer_session)
            entry["writer_session"] = writer_session
            entry["previous_notice"] = json.loads(notice.read_text()) if notice.exists() else []
        for path, content in originals.items():
            target = backup / path
            target.parent.mkdir(parents=True, exist_ok=True)
            replace_bytes(target, content)
        replace_bytes(backup / "manifest.json", json_line(entry))
        replace_bytes(root / PENDING, json_line(entry))
        try:
            for relative in artifacts:
                target = backup / relative
                target.parent.mkdir(parents=True, exist_ok=True)
                (root / relative).rename(target)
            for path, content in zip(METADATA, updates, strict=True):
                replace_bytes(root / path, content)
            if writer_session is not None:
                replace_bytes(notice, json_line([*entry["previous_notice"], receipt["recording_index"]]))
            (root / PENDING).unlink()
        except Exception:
            recover_pending(root)
            raise
        return {"receipt_id": receipt["id"], "episode": episode, "remaining": count - 1, "backup": str(backup)}
