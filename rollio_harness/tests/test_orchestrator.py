import asyncio
from dataclasses import replace
from pathlib import Path

import pytest

from rollio_harness.core.types import (
    ARRANGE,
    POUR,
    EvaluatorVerdict,
    FaultKind,
    RTCEvent,
    RuntimeFaultError,
    Status,
    SubtaskNotReadyError,
    Verdict,
)
from rollio_harness.evaluators.mock_backend import MockBackend
from rollio_harness.factory import Orchestrator
from rollio_harness.handoff.transition import ManualConfirmHandoff
from rollio_harness.state.scene_state import SceneStore
from rollio_harness.tools.arrange_book_and_cup import ArrangeTool
from rollio_harness.tools.pour_water_into_cup import StubPhysicalTool

OK = EvaluatorVerdict(Verdict.SUCCESS, "ok")
GO = EvaluatorVerdict(Verdict.IN_PROGRESS, "not_arranged")
RELEASE = RTCEvent("release_detected", source="mock")


def build(cfg, tmp_path, obs, results, events=(), confirmed=True):
    async def read():
        return replace(obs, ts=read.ts)

    read.ts = obs.ts

    async def advance(seconds):
        read.ts += seconds

    return Orchestrator(
        cfg,
        SceneStore(tmp_path / "scene.json"),
        MockBackend(*results),
        read,
        ArrangeTool(cfg, tmp_path, events),
        ManualConfirmHandoff(confirmed),
        sleep=advance,
    )


def test_path_a(calibrated, tmp_path, obs):
    runner = build(calibrated, tmp_path, obs, [GO, OK, OK, OK], [RELEASE])
    decision = asyncio.run(runner.run("prepare"))
    assert (
        decision.calls == (ARRANGE, POUR)
        and decision.early_stop
        and runner.arrange.requested.is_set()
    )
    assert decision.status == Status.BLOCKED and runner.scene.read()["confirmed"] == [ARRANGE]
    assert runner.review.calls == ["PRE_CHECK", "arrange_verify", "evaluate_run", "evaluate_run"]


def test_path_b(cfg, tmp_path, obs):
    runner = build(cfg, tmp_path, obs, [OK, OK])
    decision = asyncio.run(runner.run("prepare"))
    assert decision.calls == (POUR,) and decision.status == Status.BLOCKED
    assert not runner.arrange.requested.is_set() and not runner.scene.read()["confirmed"]
    with pytest.raises(SubtaskNotReadyError):
        StubPhysicalTool().run("live")


@pytest.mark.parametrize(
    "reason", ["edge_or_outside", "bad_placement", "insufficient_evidence", "bbox_conflict"]
)
def test_path_c(calibrated, tmp_path, obs, reason):
    bad = EvaluatorVerdict(
        Verdict.FAILURE if reason in ("edge_or_outside", "bad_placement") else Verdict.UNKNOWN,
        reason,
    )
    runner = build(calibrated, tmp_path, obs, [GO, OK, bad], [RTCEvent("confirm_close")])
    decision = asyncio.run(runner.run("prepare"))
    assert (
        decision.status == Status.REVIEW
        and decision.calls == (ARRANGE,)
        and decision.reason == reason
    )
    again = build(calibrated, tmp_path, obs, [OK, OK])
    assert asyncio.run(again.run("prepare")).calls == () and not again.review.calls
    assert not again.scene.read()["confirmed"]
    with pytest.raises(ValueError):
        again.scene.apply_confirmed_execution(ARRANGE, OK)


@pytest.mark.parametrize("kind", list(FaultKind))
def test_path_d(calibrated, tmp_path, obs, kind):
    runner = build(calibrated, tmp_path, obs, [GO, OK], [RTCEvent("stop", fault=kind), RELEASE])
    decision = asyncio.run(runner.run("prepare"))
    assert (
        decision.status == Status.FAULT
        and decision.fault == kind
        and runner.review.calls == ["PRE_CHECK"]
    )
    again = build(calibrated, tmp_path, obs, [OK])
    assert asyncio.run(again.run("prepare")).fault == kind and again.review.calls == []


def test_observer_fault_before_vision(cfg, tmp_path, obs):
    runner = build(cfg, tmp_path, obs, [OK])

    async def broken():
        raise RuntimeFaultError(FaultKind.CLOCK_JUMP)

    runner.observe = broken
    assert asyncio.run(runner.run("prepare")).fault == FaultKind.CLOCK_JUMP
    assert not runner.review.calls


@pytest.mark.parametrize(
    "results,confirmed,reason",
    [
        ([GO, OK, OK], True, "manual_commit_required"),
        ([OK, OK], False, "manual_handoff_required"),
        ([OK, GO], True, "unstable"),
        ([], True, "mock_exhausted"),
    ],
)
def test_gates(cfg, tmp_path, obs, results, confirmed, reason):
    runner = build(cfg, tmp_path, obs, results, confirmed=confirmed)
    result = asyncio.run(runner.run("prepare"))
    assert result.reason == reason and result.status == Status.REVIEW and POUR not in result.calls
    with pytest.raises(ValueError):
        SceneStore(tmp_path / "other.json").apply_confirmed_execution(ARRANGE, GO)


def test_live_before_observe(cfg, tmp_path, obs):
    runner = build(cfg, tmp_path, obs, [OK])
    with pytest.raises(SubtaskNotReadyError):
        asyncio.run(runner.run("live"))
    assert not runner.review.calls


def test_prioritize_fault_in_batch(calibrated, tmp_path, obs):
    runner = build(
        calibrated, tmp_path, obs, [GO, OK], [RELEASE, RTCEvent("stop", fault=FaultKind.CAN_FAULT)]
    )
    assert asyncio.run(runner.run("prepare")).fault == FaultKind.CAN_FAULT
    assert runner.review.calls == ["PRE_CHECK"]


def test_crash_lock(cfg, tmp_path, obs):
    runner = build(cfg, tmp_path, obs, [OK, OK])
    (tmp_path / "scene.running").touch()
    result = asyncio.run(runner.run("prepare"))
    assert result.status == Status.REVIEW and result.reason == "interrupted_run"
    assert not runner.review.calls


def test_during_review(calibrated, tmp_path, obs):
    import threading

    waiting = threading.Event()
    fault = threading.Event()

    class Tool:
        async def run(self, mode):
            yield RELEASE
            assert await asyncio.to_thread(waiting.wait, 1)
            fault.set()
            yield RTCEvent("lag_hold", fault=FaultKind.TRACKING_HOLD)

        def request_stop(self):
            raise AssertionError("unexpected successful early stop")

    class Review:
        def evaluate(self, req):
            if req.phase == "PRE_CHECK":
                return GO
            waiting.set()
            assert fault.wait(1)
            return OK

    runner = build(calibrated, tmp_path, obs, [])
    runner.review = Review()
    runner.arrange = Tool()
    result = asyncio.run(runner.run("prepare"))
    assert result.fault == FaultKind.TRACKING_HOLD and not result.early_stop


@pytest.mark.parametrize("is_calibrated", [False, True])
def test_valen_shadow_runs_arrange(
    is_calibrated, cfg, calibrated, tmp_path, obs, valen_response, monkeypatch
):
    import json
    from types import SimpleNamespace

    import httpx

    from rollio_harness.evaluators.valen_backend import ValenBackend
    from rollio_harness.tools import arrange_book_and_cup as tool

    data = (calibrated if is_calibrated else cfg).model_dump()
    profile = data["policies"]["book_cup_h50_pending"]
    profile["selected"] = "control"
    profile["control"].update(checkpoint_step=24999, policy_url="ws://mock.invalid")
    config = type(cfg).model_validate(data)
    initial = valen_response(config)
    moving = valen_response(config)
    for item, book, cup in [
        (initial, "bad_placement", "edge_or_outside"),
        (moving, "in_progress", "in_progress"),
    ]:
        answers = item["answers"]
        for key, label in (("book_status", book), ("cup_status", cup)):
            choice = answers[key]
            probs = choice["probabilities"]
            probs[choice["choice"]], probs[label] = probs[label], probs[choice["choice"]]
            choice["choice"] = label
        answers["coaster_box"].update(confidence=0.01, bbox=[0, 0, 0.01, 0.01])
        answers["bimanual_safe_clear"]["noul"] = 0.02
    replies = iter([initial, moving, valen_response(config), valen_response(config)])

    def respond(req):
        return httpx.Response(200, json=next(replies))

    started = []

    async def probe(branch):
        started.append(branch.profile)

    async def launch(*args, cwd):
        assert args[3] == "dry"
        directory = (
            tmp_path
            / "output/infer_logs/rtc_compare/tasks"
            / Path(args[-1]).name
            / "s8_adaptive_r070"
        )
        directory.mkdir(parents=True)
        (directory / "run_mock.jsonl").write_text(
            '{"event":"release_detected","ts":1}\n{"event":"stop","ts":2,"error":null}\n'
        )
        return SimpleNamespace(returncode=0)

    monkeypatch.setattr(tool, "ROOT", tmp_path)
    monkeypatch.setattr(tool, "probe_metadata", probe)
    monkeypatch.setattr(asyncio, "create_subprocess_exec", launch)
    runner = build(config, tmp_path, obs, [])
    runner.review = ValenBackend(config, tmp_path, httpx.MockTransport(respond))
    result = asyncio.run(runner.run("shadow"))
    assert started == ["h50-aligned"] and result.calls == (ARRANGE,)
    assert not result.early_stop and not runner.scene.read()["confirmed"]
    audit = list(
        map(json.loads, (tmp_path / "evaluation-api-requests.jsonl").read_text().splitlines())
    )
    assert [(a["phase"], a["verdict"]) for a in audit[:2]] == [
        ("PRE_CHECK", "in_progress"),
        ("arrange_verify", "in_progress"),
    ]
    assert audit[2]["phase"] == "evaluate_run"
    if is_calibrated:
        assert result.status == Status.SHADOW and [a["verdict"] for a in audit[2:]] == [
            "success",
            "success",
        ]
    else:
        assert result.status == Status.REVIEW and result.reason == "uncalibrated_or_below_tau"


def test_closed_grippers_during_motion(cfg, tmp_path, obs, valen_response):
    import httpx

    from rollio_harness.evaluators.valen_backend import ValenBackend

    data = valen_response(cfg)
    item = data["answers"]["book_status"]
    probs = item["probabilities"]
    probs["in_progress"], probs["upright_leaning"] = probs["upright_leaning"], probs["in_progress"]
    item["choice"] = "in_progress"
    data["answers"]["bimanual_safe_clear"]["noul"] = 0.0
    closed = replace(obs, state=(0.0,) * 14)
    runner = build(cfg, tmp_path, closed, [])
    runner.review = ValenBackend(
        cfg, tmp_path, httpx.MockTransport(lambda req: httpx.Response(200, json=data))
    )
    for phase in ("PRE_CHECK", "arrange_verify"):
        result, _ = asyncio.run(runner._review(phase))
        assert result.verdict is Verdict.IN_PROGRESS
