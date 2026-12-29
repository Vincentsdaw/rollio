import asyncio
import fcntl
import signal
import sys
import uuid
from collections.abc import AsyncGenerator
from pathlib import Path

from ..adapters.rtc_event_watcher import GracefulStop, RTCEventWatcher
from ..core.config_validator import Branch, Config
from ..core.rollio_paths import ROOT, ensure_rollio_root
from ..core.types import FaultKind, Mode, RTCEvent, RuntimeFaultError

DEFAULT_ROLLIO_URL = "ws://127.0.0.1:9100"


def validate_metadata(branch: Branch, meta: dict):
    ensure_rollio_root()
    from scripts import compare_piper_pi05_rtc as launcher
    from scripts import run_piper_pi05_rtc_client as rtc

    if branch.checkpoint_step is None or type(meta.get("checkpoint_step")) is not int:
        raise ValueError("missing checkpoint")
    args = rtc.parse_args(
        launcher.client_args(8, False, Path("."), adaptive=True, task=branch.model_dump())
    )
    info = rtc._get_rtc_metadata(meta, False)
    rtc._check_task_profile(args, meta, info)
    if info.get("horizon") != 50 or info.get("action_dim") != 14:
        raise ValueError("invalid RTC horizon/dimension")


async def probe_metadata(branch: Branch):
    import msgpack
    import websockets

    async with asyncio.timeout(5):
        async with websockets.connect(branch.policy_url, compression=None) as ws:
            meta = msgpack.unpackb(await ws.recv(), raw=False)
            validate_metadata(branch, meta)
            return meta


class ArrangeTool(GracefulStop):
    """Use the original launcher so its flock and interactive live gate remain authoritative."""

    def __init__(
        self,
        config: Config,
        directory: Path,
        mock_events: tuple[RTCEvent, ...] = (),
        *,
        rollio_url: str = DEFAULT_ROLLIO_URL,
    ):
        super().__init__()
        self.config = config
        self.directory = directory
        self.mock_events = mock_events
        self.rollio_url = rollio_url

    async def _launch_dry(self, task: Path, logs: Path):
        if self.rollio_url == DEFAULT_ROLLIO_URL:
            launcher = ROOT / "scripts/compare_piper_pi05_rtc.py"
            return await asyncio.create_subprocess_exec(
                sys.executable,
                "-B",
                str(launcher),
                "dry",
                "8",
                "--adaptive",
                "--task-config",
                str(task.resolve()),
                cwd=ROOT,
            )
        # compare has no --rollio-url. Reuse its profile, lock and client,
        # with an inherited lock descriptor for the lifetime of the dry child.
        ensure_rollio_root()
        from scripts import compare_piper_pi05_rtc as launcher

        options = launcher.client_args(8, False, logs, adaptive=True, task=launcher.load_task(task))
        logs.mkdir(parents=True, exist_ok=True)
        with (ROOT / "output/infer_logs/rtc_compare/.lock").open("a") as lock:
            fcntl.flock(lock, fcntl.LOCK_EX | fcntl.LOCK_NB)
            return await asyncio.create_subprocess_exec(
                sys.executable,
                "-B",
                "-u",
                str(launcher.CLIENT),
                *options,
                "--rollio-url",
                self.rollio_url,
                cwd=ROOT,
                pass_fds=(lock.fileno(),),
            )

    async def run(self, mode: Mode) -> AsyncGenerator[RTCEvent, None]:
        self.config.require_mode(mode)
        if mode == "prepare":
            for event in self.mock_events:
                yield event
            return
        branch = self.config.policies.book_cup_h50_pending.selected_branch()
        await probe_metadata(branch)
        self.directory.mkdir(parents=True, exist_ok=True)
        task = self.directory / f"harness-{uuid.uuid4().hex}.json"
        with task.open("x") as f:
            f.write(branch.model_dump_json())
        logs = ROOT / "output/infer_logs/rtc_compare/tasks" / task.name / "s8_adaptive_r070"
        proc = await self._launch_dry(task, logs)
        watcher = None
        signalled = False
        stopped = False
        try:
            while True:
                done = proc.returncode is not None
                if watcher is None:
                    path = next(logs.glob("run_*.jsonl"), None)
                    if path:
                        watcher = RTCEventWatcher(path)
                if watcher:
                    batch = watcher.poll()
                    fault = next((e for e in batch if e.fault), None)
                    if fault and not (
                        signalled
                        and fault.name == "stop"
                        and fault.fault == FaultKind.OPERATOR_STOP
                    ):
                        raise RuntimeFaultError(fault.fault)
                    for event in batch:
                        if event.name == "stop":
                            stopped = True
                        else:
                            yield event
                if done:
                    break
                if self.requested.is_set() and not signalled:
                    proc.send_signal(signal.SIGINT)
                    signalled = True
                await asyncio.sleep(0.03)
            if not stopped or (
                proc.returncode and not (signalled and proc.returncode in (-2, 130))
            ):
                raise RuntimeFaultError(FaultKind.RUNTIME)
        finally:
            if proc.returncode is None:
                if not signalled:
                    proc.send_signal(signal.SIGINT)
                await proc.wait()
