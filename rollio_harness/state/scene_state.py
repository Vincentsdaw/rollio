"""Durable barriers. A crash during a run leaves a review marker."""

import fcntl
import json
import os
import tempfile
from contextlib import contextmanager
from pathlib import Path

from ..core.types import ARRANGE, EvaluatorVerdict, FaultKind, Verdict


class SceneStore:
    def __init__(self, path: Path):
        self.path = path
        path.parent.mkdir(parents=True, exist_ok=True)

    @contextmanager
    def exclusive(self):
        with self.path.with_suffix(".lock").open("a") as lock:
            fcntl.flock(lock, fcntl.LOCK_EX | fcntl.LOCK_NB)
            marker = self.path.with_suffix(".running")
            if marker.exists() and self.read()["barrier"] is None:
                self.block("interrupted_run")
            yield

    @contextmanager
    def attempt(self):
        marker = self.path.with_suffix(".running")
        marker.touch(exist_ok=False)
        try:
            yield
        except BaseException:
            self.block("interrupted_run")
            raise
        finally:
            marker.unlink()

    def read(self) -> dict:
        if not self.path.exists():
            return dict(confirmed=[], barrier=None)
        data = json.loads(self.path.read_bytes())
        if set(data) != {"confirmed", "barrier"} or not isinstance(data["confirmed"], list):
            raise ValueError("invalid scene store")
        if data["barrier"] is not None:
            barrier = data["barrier"]
            if barrier["fault"] is not None:
                FaultKind(barrier["fault"])
            if not barrier["reason"]:
                raise ValueError("invalid barrier")
        return data

    def _save(self, data):
        with tempfile.NamedTemporaryFile(dir=self.path.parent, mode="w", delete=False) as f:
            json.dump(data, f)
            f.flush()
            os.fsync(f.fileno())
        os.replace(f.name, self.path)
        fd = os.open(self.path.parent, os.O_DIRECTORY)
        try:
            os.fsync(fd)
        finally:
            os.close(fd)

    def block(self, reason: str, fault: FaultKind | None = None):
        data = self.read()
        if data["barrier"] and data["barrier"]["fault"]:
            return
        data["barrier"] = dict(reason=reason, fault=fault)
        self._save(data)

    def apply_confirmed_execution(self, task: str, result: EvaluatorVerdict):
        data = self.read()
        if task != ARRANGE or result.verdict is not Verdict.SUCCESS or data["barrier"] is not None:
            raise ValueError("unconfirmed or locked")
        if task not in data["confirmed"]:
            data["confirmed"].append(task)
            self._save(data)
