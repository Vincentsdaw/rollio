"""A single attempt. No automatic retries, home, or gripper commands."""

import asyncio
from collections.abc import Awaitable, Callable
from contextlib import aclosing, suppress
from pathlib import Path

from .core.config_validator import Config
from .core.protocols import HandoffControllerProtocol, PhysicalToolProtocol, ReviewBackend
from .core.types import (
    ARRANGE,
    POUR,
    DecisionResult,
    EvaluationRequest,
    EvaluatorVerdict,
    FaultKind,
    Mode,
    Observation,
    Phase,
    RuntimeFaultError,
    Status,
    SubtaskNotReadyError,
    Verdict,
)
from .evaluators.valen_backend import ValenBackend
from .handoff.transition import ManualConfirmHandoff
from .state.scene_state import SceneStore
from .tools.pour_water_into_cup import StubPhysicalTool


def make_backend(
    config: Config, directory: Path, providers: dict[str, ReviewBackend] | None = None
) -> ReviewBackend:
    key = config.evaluator_valen.backend
    if key in ("deepseek", "jev_api"):
        if not providers or key not in providers:
            raise SubtaskNotReadyError(f"PENDING {key} adapter")
        return providers[key]
    return ValenBackend(config, directory)


class Orchestrator:
    def __init__(
        self,
        config: Config,
        scene: SceneStore,
        review: ReviewBackend,
        observe: Callable[[], Awaitable[Observation]],
        arrange: PhysicalToolProtocol,
        handoff: HandoffControllerProtocol | None = None,
        pour: PhysicalToolProtocol | None = None,
        sleep: Callable[[float], Awaitable[None]] = asyncio.sleep,
    ):
        self.cfg = config
        self.scene = scene
        self.review = review
        self.observe = observe
        self.arrange = arrange
        self.handoff = handoff or ManualConfirmHandoff()
        self.pour = pour or StubPhysicalTool()
        self.sleep = sleep
        self.contract = config.task_contracts.arrange_book_and_cup

    async def _review(self, phase: Phase) -> tuple[EvaluatorVerdict, Observation]:
        obs = await self.observe()
        try:
            result = await asyncio.to_thread(self.review.evaluate, EvaluationRequest(phase, obs))
        except RuntimeFaultError:
            raise
        except Exception:
            result = EvaluatorVerdict(Verdict.UNKNOWN, "review_exception")
        current = await self.observe()
        if result.verdict is Verdict.SUCCESS and not (obs.open_grippers and current.open_grippers):
            result = EvaluatorVerdict(Verdict.UNKNOWN, "grippers_not_open")
        return result, obs

    async def _stable(self, phase: Phase) -> EvaluatorVerdict:
        first, obs = await self._review(phase)
        if first.verdict is not Verdict.SUCCESS:
            return first
        await self.sleep(self.contract.stable_s)
        last, new = await self._review(phase)
        if new.ts - obs.ts < self.contract.stable_s:
            return EvaluatorVerdict(Verdict.UNKNOWN, "stability_unverified")
        return (
            last
            if last.verdict is Verdict.SUCCESS
            else EvaluatorVerdict(Verdict.UNKNOWN, "unstable")
        )

    def _result(self, status, reason, fault=None):
        if status in (Status.REVIEW, Status.FAULT):
            self.scene.block(reason, fault)
        return DecisionResult(status, reason, fault, tuple(self.calls), self.early_stop)

    async def _run_arrange(self, mode: Mode):
        self.calls.append(ARRANGE)
        pending = asyncio.Queue()

        async def collect():
            # Read and classify faults even while the HTTP worker is waiting.
            try:
                async with aclosing(self.arrange.run(mode)) as events:
                    async for event in events:
                        if event.fault:
                            raise RuntimeFaultError(event.fault)
                        if mode != "dry" and event.name in ("release_detected", "confirm_close"):
                            pending.put_nowait(event)
            finally:
                pending.put_nowait(None)

        reader = asyncio.create_task(collect())
        try:
            while (await pending.get()) is not None:
                if reader.done():
                    reader.result()
                if self.early_stop:
                    continue
                review = asyncio.create_task(self._review("arrange_verify"))
                try:
                    await asyncio.wait((reader, review), return_when=asyncio.FIRST_COMPLETED)
                    if reader.done():
                        reader.result()
                    online, _ = await review
                finally:
                    if not review.done():
                        review.cancel()
                        with suppress(asyncio.CancelledError):
                            await review
                if online.verdict is Verdict.SUCCESS:
                    self.arrange.request_stop()
                    self.early_stop = True
            await reader
        finally:
            if not reader.done():
                reader.cancel()
            with suppress(asyncio.CancelledError):
                await reader

    async def _attempt(self, mode: Mode):
        if mode == "dry":
            await self._run_arrange(mode)
            return self._result(Status.DRY, "no_actuation")
        pre = await self._stable("PRE_CHECK")
        if pre.verdict is Verdict.IN_PROGRESS:
            await self._run_arrange(mode)
            final = await self._stable("evaluate_run")
            if final.verdict is not Verdict.SUCCESS:
                return self._result(Status.REVIEW, final.reason)
            if mode == "shadow":
                return self._result(Status.SHADOW, "no_commit")
            if not self.contract.allow_auto_commit:
                return self._result(Status.REVIEW, "manual_commit_required")
            self.scene.apply_confirmed_execution(ARRANGE, final)
        elif pre.verdict is not Verdict.SUCCESS:
            return self._result(Status.REVIEW, pre.reason)
        if mode == "shadow":
            return self._result(Status.SHADOW, "already_arranged")
        if not self.handoff.confirm(await self.observe()):
            return self._result(Status.REVIEW, "manual_handoff_required")
        if mode == "prepare":
            self.calls.append(POUR)
            async for event in self.pour.run(mode):
                if event.fault:
                    raise RuntimeFaultError(event.fault)
        return self._result(Status.BLOCKED, "PENDING pouring and handoff")

    async def run(self, mode: Mode) -> DecisionResult:
        self.cfg.require_mode(mode)
        self.calls = []
        self.early_stop = False
        with self.scene.exclusive():
            barrier = self.scene.read()["barrier"]
            if barrier is not None:
                fault = FaultKind(barrier["fault"]) if barrier["fault"] else None
                return DecisionResult(
                    Status.FAULT if fault else Status.REVIEW, barrier["reason"], fault
                )
            try:
                with self.scene.attempt():
                    return await self._attempt(mode)
            except RuntimeFaultError as exc:
                return self._result(Status.FAULT, exc.kind.value, exc.kind)
            except (KeyboardInterrupt, asyncio.CancelledError):
                return self._result(Status.FAULT, "operator_stop", FaultKind.OPERATOR_STOP)
            except SubtaskNotReadyError as exc:
                return self._result(Status.BLOCKED, str(exc))
            except Exception as exc:
                return self._result(Status.FAULT, type(exc).__name__, FaultKind.RUNTIME)
