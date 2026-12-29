from pathlib import Path
from types import SimpleNamespace

import pytest

from rollio_harness.adapters.rollio_observer import RollioObserver
from rollio_harness.adapters.rtc_event_watcher import RTCEventWatcher, classify_fault
from rollio_harness.cli import main
from rollio_harness.core.config_validator import Config, load_config
from rollio_harness.core.types import CAMERAS, FaultKind, RuntimeFaultError, SubtaskNotReadyError
from rollio_harness.state.audit import digest, export_bundle, verify_bundle
from rollio_harness.tools.arrange_book_and_cup import validate_metadata


@pytest.mark.parametrize("mode", ["prepare", "dry", "shadow"])
def test_config(mode):
    cfg = load_config(mode=mode)
    with pytest.raises(SubtaskNotReadyError):
        cfg.require_mode("live")
    with pytest.raises(SubtaskNotReadyError):
        cfg.policies.book_cup_h50_pending.selected_branch()
    with pytest.raises(SystemExit):
        main(["live"])
    assert main(["prepare"]) == 0


@pytest.mark.parametrize(
    "key,value",
    [
        ("follow_redirects", True),
        ("timeout_s", 0),
        ("max_concurrent_questions", 7),
        ("base_url", "http://example.org"),
        ("backend", "unknown"),
    ],
)
def test_strict(cfg, key, value):
    data = cfg.model_dump()
    data["evaluator_valen"][key] = value
    with pytest.raises(ValueError):
        Config.model_validate(data)


def test_remote(cfg):
    data = cfg.model_dump()
    data["evaluator_valen"].update(mode="remote", base_url="http://192.0.2.10:18020")
    Config.model_validate(data)


def test_real_replay():
    path = (
        Path(__file__).resolve().parents[2]
        / "output/infer_logs/rtc_compare/s8/run_20261220_163618_execute_rtc.jsonl"
    )
    before = digest(path)
    watcher = RTCEventWatcher(path)
    events = watcher.poll()
    assert watcher.poll() == [] and digest(path) == before
    release, close = [e for e in events if e.side == "right"]
    assert release.name == "release_detected" and release.elapsed_s == pytest.approx(
        119.564, abs=0.005
    )
    assert close.name == "confirm_close" and close.elapsed_s == pytest.approx(120.931, abs=0.005)
    assert release.source == close.source == "feedback" and events[-1].name == "stop"


def test_incremental(tmp_path):
    path = tmp_path / "events"
    path.write_text('{"event":"release_detected","ts":1}\n{"event":"rtc_dispatch",')
    watcher = RTCEventWatcher(path)
    assert watcher.poll()[0].name == "release_detected"
    with path.open("a") as f:
        f.write(
            '"reason":"confirm_close","ts":2}\n{"event":"lag_hold","ts":3}\n{"event":"stop","ts":1}\n'
        )
    close, hold, jump = watcher.poll()
    assert close.name == "confirm_close" and close.source == "native"
    assert hold.fault is None and hold.name == "lag_hold" and jump.fault == FaultKind.CLOCK_JUMP
    path.write_text("")
    with pytest.raises(RuntimeFaultError):
        watcher.poll()


@pytest.mark.parametrize(
    "event,kind",
    [
        (dict(event="rtc_rejected"), None),
        (dict(event="lag_hold"), None),
        (dict(event="stop", error=None, reason="max_ticks"), None),
        (dict(event="stop", error="recovery exhausted"), FaultKind.RUNTIME),
        (dict(event="stop", error="CancelledError"), FaultKind.OPERATOR_STOP),
        (dict(event="stop", error="CAN fault"), FaultKind.CAN_FAULT),
        (dict(event="tick", cam_age_ms=251), FaultKind.STALE_FEEDBACK),
        (dict(event="ClockJump"), FaultKind.CLOCK_JUMP),
        (
            dict(
                event="stop",
                error="Adaptive RTC requires all camera and robot timestamps within the last 250 ms",
            ),
            FaultKind.STALE_FEEDBACK,
        ),
    ],
)
def test_fault(event, kind):
    assert classify_fault(event) == kind


@pytest.fixture
def snapshot(obs):
    return SimpleNamespace(
        images={
            k + "/color": SimpleNamespace(rgb_frame=a, decode_error=None, obs_ts_us=99990000)
            for k, a in zip(CAMERAS, obs.images, strict=True)
        },
        robots={
            s + k: SimpleNamespace(name=s, state_kind=k, values=v, obs_ts_us=99990000)
            for s in ("left", "right")
            for k, v in (("parallel_position", [0.099]), ("joint_position", [0] * 6))
        },
    )


def test_read_only(obs, snapshot):
    snap = snapshot
    observer = RollioObserver()
    value = observer.ingest(snap, 100.0)
    assert value.state == obs.state and not value.images[0].flags.writeable
    with pytest.raises(RuntimeFaultError) as err:
        RollioObserver().ingest(snap, 101.0)
    assert err.value.kind == FaultKind.STALE_FEEDBACK
    with pytest.raises(RuntimeFaultError) as err:
        observer.ingest(snap, 110.0)
    assert err.value.kind == FaultKind.CLOCK_JUMP
    snap.images["wrist_left/color"].obs_ts_us -= 1
    with pytest.raises(RuntimeFaultError) as err:
        observer.ingest(snap, 100.0)
    assert err.value.kind == FaultKind.CLOCK_JUMP


@pytest.mark.parametrize("trained", [True, False])
def test_metadata(cfg, trained):
    h = cfg.policies.book_cup_h50_pending
    branch = (h.training_rtc if trained else h.control).model_copy(
        update={"checkpoint_step": 24999}
    )
    rtc = dict(
        mode="guided",
        protocol_version=3,
        prefix_conditioning="soft-vjp-v1",
        hard_prefix_lock=False,
        attention_schedule="exp",
        guidance_extent="all_remaining",
        num_steps=5,
        supports_jpeg_images=True,
        horizon=50,
        action_dim=14,
    )
    if trained:
        rtc.update(
            mode="trained",
            prefix_conditioning="training-rtc-v1",
            hard_prefix_lock=True,
            attention_schedule="none",
            guidance_extent="none",
            max_delay=20,
            locked_action_dims=14,
        )
    meta = dict(
        checkpoint_step=24999,
        prompt=branch.prompt,
        exp_name=branch.exp_name,
        action_horizon=50,
        policy_hz=30,
        action_dim=14,
        camera_keys=[f"observation.images.{k}__color" for k in CAMERAS],
        action_space="delta",
        piper_rtc=rtc,
    )
    validate_metadata(branch, meta)
    with pytest.raises(RuntimeError):
        validate_metadata(branch, dict(meta, checkpoint_step=21000))


def test_bundle(tmp_path):
    file = tmp_path / "trace"
    file.write_bytes(b"test")
    dest = tmp_path / "bundle"
    expected = export_bundle([file], dest)
    assert verify_bundle(dest, expected)
    assert not (dest / "trace").stat().st_mode & 0o222
    (dest / "trace").chmod(0o644)
    (dest / "trace").write_bytes(b"changed")
    assert not verify_bundle(dest, expected)
    dest.chmod(0o755)


@pytest.mark.parametrize("mode", ["dry", "shadow"])
def test_launcher_without_actuation(mode, tmp_path, cfg, monkeypatch):
    import asyncio

    from rollio_harness.tools import arrange_book_and_cup as tool

    tool.ensure_rollio_root()
    from scripts.compare_piper_pi05_rtc import load_task

    data = cfg.model_dump()
    h = data["policies"]["book_cup_h50_pending"]
    h["selected"] = "training_rtc"
    h["training_rtc"].update(checkpoint_step=24999, policy_url="ws://mock.invalid")
    probes = []

    async def probe(branch):
        probes.append(branch.profile)

    async def launch(*args, cwd):
        assert args[3:7] == ("dry", "8", "--adaptive", "--task-config")
        assert Path(args[2]).name == "compare_piper_pi05_rtc.py" and cwd == tmp_path
        task = Path(args[7])
        assert load_task(task) == h["training_rtc"]
        logs = tmp_path / "output/infer_logs/rtc_compare/tasks" / task.name / "s8_adaptive_r070"
        logs.mkdir(parents=True)
        (logs / "run_mock.jsonl").write_text(
            '{"event":"start","ts":1}\n{"event":"stop","error":null,"ts":2}\n'
        )
        return SimpleNamespace(returncode=0)

    monkeypatch.setattr(tool, "ROOT", tmp_path)
    monkeypatch.setattr(tool, "probe_metadata", probe)
    monkeypatch.setattr(asyncio, "create_subprocess_exec", launch)

    async def run():
        client = tool.ArrangeTool(Config.model_validate(data), tmp_path)
        return [event async for event in client.run(mode)]

    assert asyncio.run(run()) == [] and probes == ["h50-trained-rtc"]


def test_subscription(snapshot, monkeypatch):
    import asyncio
    import sys
    import time

    calls = []

    class Subscriber:
        @classmethod
        async def connect(cls, **kwargs):
            calls.append(kwargs)
            return cls()

        async def snapshot(self, *, hz, decode_images):
            assert hz == 30 and decode_images
            for item in (*snapshot.images.values(), *snapshot.robots.values()):
                item.obs_ts_us = time.time_ns() // 1000
            yield snapshot
            await asyncio.Event().wait()

        async def close(self):
            calls.append("closed")

    monkeypatch.setitem(sys.modules, "rollio_policy_client", SimpleNamespace(Client=Subscriber))

    async def run():
        async with RollioObserver() as observer:
            assert (await observer.read()).open_grippers

    asyncio.run(run())
    assert calls == [
        dict(transport="websocket", url="ws://127.0.0.1:9100", report_latency=False),
        "closed",
    ]


@pytest.mark.parametrize(
    "file,rejected,releases",
    [
        ("s8/run_20261220_162154_dryrun_rtc.jsonl", 1, 0),
        ("s8_adaptive_r070/run_20261220_203156_execute_rtc.jsonl", 0, 2),
    ],
)
def test_recoverable_real_logs(file, rejected, releases):
    path = Path(__file__).resolve().parents[2] / "output/infer_logs/rtc_compare" / file
    before = digest(path)
    watcher = RTCEventWatcher(path)
    events = watcher.poll()
    assert not watcher.poll() and before == digest(path)
    assert events[-1].name == "stop" and not any(e.fault for e in events)
    assert sum(e.name == "rtc_rejected" for e in events) == rejected
    assert sum(e.name == "release_detected" and e.source == "native" for e in events) == releases


def test_watchdog_limits(tmp_path):
    watcher = RTCEventWatcher(tmp_path / "trace", lag_hold_timeout_s=1.0, max_rejections=2)

    def feed(name, ts):
        return watcher.feed(dict(event=name, ts=ts))

    assert feed("lag_hold", 0)[0].fault is None
    feed("tick", 0.5)
    assert feed("lag_hold", 1.0)[0].fault is None
    feed("rtc_dispatch", 1.5)
    assert feed("lag_hold", 1.99)[0].fault is None
    assert feed("lag_hold", 2.0)[0].fault is FaultKind.TRACKING_HOLD
    assert feed("rtc_rejected", 3.0)[0].fault is None
    feed("chunk", 3.5)
    assert feed("rtc_rejected", 4.0)[0].fault is None
    assert feed("rtc_rejected", 5.0)[0].fault is FaultKind.RUNTIME


def test_empty_decode_keeps_timestamp(snapshot):
    observer = RollioObserver()
    image = snapshot.images["wrist_left/color"]
    first = observer.ingest(snapshot, 100.0)
    image.rgb_frame = None
    for ts in (100.1, 100.20, 100.241):
        for item in (*snapshot.robots.values(), *snapshot.images.values()):
            item.obs_ts_us = int(ts * 1e6)
        if ts <= 100.20:
            reused = observer.ingest(snapshot, ts)
            assert reused.images[1] is first.images[1] and reused.ts == first.ts
            assert observer.stamps["wrist_left"] == 99990000
        else:
            with pytest.raises(RuntimeFaultError) as exc:
                observer.ingest(snapshot, ts)
            assert exc.value.kind is FaultKind.STALE_FEEDBACK


def test_decode_error_never_uses_fallback(snapshot):
    observer = RollioObserver()
    image = snapshot.images["wrist_left/color"]
    observer.ingest(snapshot, 100.0)
    image.rgb_frame = None
    with pytest.raises(LookupError):
        RollioObserver().ingest(snapshot, 100.0)
    image.decode_error = "corrupt"
    with pytest.raises(RuntimeFaultError):
        observer.ingest(snapshot, 100.0)


def test_decode_staggered_start(snapshot):
    observer = RollioObserver()
    left = snapshot.images["wrist_left/color"]
    right = snapshot.images["wrist_right/color"]
    frame = left.rgb_frame
    left.rgb_frame = None
    with pytest.raises(LookupError):
        observer.ingest(snapshot, 100.0)
    left.rgb_frame = frame
    right.rgb_frame = None
    right.obs_ts_us = 100020000
    observer.ingest(snapshot, 100.02)
    assert observer.stamps["wrist_right"] == 99990000


def test_custom_url_inherits_lock(cfg, monkeypatch, tmp_path):
    import asyncio
    import fcntl

    from rollio_harness.tools import arrange_book_and_cup as tool

    monkeypatch.setattr(tool, "ROOT", tmp_path)
    branch = cfg.policies.book_cup_h50_pending.control.model_copy(
        update={"policy_url": "ws://mock.invalid", "checkpoint_step": 24999}
    )
    task = tmp_path / "task.json"
    task.write_text(branch.model_dump_json())
    logs = tmp_path / "output/infer_logs/rtc_compare/tasks/task.json/s8_adaptive_r070"
    url = "ws://127.0.0.1:9107"

    async def launch(*args, pass_fds, cwd):
        assert cwd == tmp_path and args[-2:] == ("--rollio-url", url)
        assert "--dry-run" in args and "--execute" not in args
        assert "--no-open-grippers-on-start" in args and len(pass_fds) == 1
        with (
            (tmp_path / "output/infer_logs/rtc_compare/.lock").open("a") as other,
            pytest.raises(BlockingIOError),
        ):
            fcntl.flock(other, fcntl.LOCK_EX | fcntl.LOCK_NB)
        return "started"

    monkeypatch.setattr(asyncio, "create_subprocess_exec", launch)
    tool_instance = tool.ArrangeTool(cfg, tmp_path, rollio_url=url)
    assert asyncio.run(tool_instance._launch_dry(task, logs)) == "started"


def test_cli_isolates_scenes_and_routes_url(cfg, tmp_path, monkeypatch):
    from rollio_harness import cli
    from rollio_harness.core.types import DecisionResult, Status

    data = cfg.model_dump()
    h = data["policies"]["book_cup_h50_pending"]
    h["selected"] = "control"
    h["control"].update(checkpoint_step=24999, policy_url="ws://mock.invalid")
    selected = Config.model_validate(data)
    monkeypatch.setattr(cli, "load_config", lambda *args: selected)
    url = "ws://127.0.0.1:9109"
    paths = {}

    class Observer:
        def __init__(self, address):
            assert address == url

        async def __aenter__(self):
            return self

        async def __aexit__(self, *args):
            pass

        async def read(self):
            return "observed"

    async def run(self, mode):
        paths[mode] = self.scene.path
        assert self.arrange.rollio_url == url
        if mode == "shadow":
            assert await self.observe() == "observed"
        return DecisionResult(Status.DRY, "test")

    monkeypatch.setattr(cli, "RollioObserver", Observer)
    monkeypatch.setattr(cli.Orchestrator, "run", run)
    for mode in ("dry", "shadow"):
        assert main([mode, "--rollio-url", url, "--run-dir", str(tmp_path)]) == 0
    assert paths == {"dry": tmp_path / "dry/scene.json", "shadow": tmp_path / "scene.json"}
