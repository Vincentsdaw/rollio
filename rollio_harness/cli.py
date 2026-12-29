import argparse
import asyncio
import json
import tempfile
from contextlib import AsyncExitStack
from dataclasses import asdict
from pathlib import Path

import numpy as np

from .adapters.rollio_observer import RollioObserver
from .calibration.eval_metrics import metrics
from .calibration.fit_conformal import fit_conformal
from .core.config_validator import CONFIG, check_url, load_config
from .core.types import (
    EvaluatorVerdict,
    Observation,
    RTCEvent,
    Status,
    SubtaskNotReadyError,
    Verdict,
)
from .data.export_valen_jsonl import export
from .data.extract_keyframes import extract
from .evaluators.conformal_gate import scale
from .evaluators.mock_backend import MockBackend
from .evaluators.valen_backend import ValenBackend
from .factory import Orchestrator, make_backend
from .handoff.transition import ManualConfirmHandoff
from .state.scene_state import SceneStore
from .tools.arrange_book_and_cup import DEFAULT_ROLLIO_URL, ArrangeTool


async def rehearse(cfg, skip):
    # Transient simulation only. Never share a mock scene or approvals with other modes.
    data = cfg.model_dump()
    data["task_contracts"]["arrange_book_and_cup"]["allow_auto_commit"] = True
    simulated = type(cfg).model_validate(data)
    ts = 0.0
    frame = np.zeros((480, 640, 3), dtype=np.uint8)

    async def read():
        return Observation(ts, ((0.0,) * 6 + (0.1,)) * 2, (frame,) * 3)

    async def advance(seconds):
        nonlocal ts
        ts += seconds

    ok = EvaluatorVerdict(Verdict.SUCCESS, "mock_success")
    progress = EvaluatorVerdict(Verdict.IN_PROGRESS, "mock_progress")
    with tempfile.TemporaryDirectory() as folder:
        directory = Path(folder)
        runner = Orchestrator(
            simulated,
            SceneStore(directory / "mock.json"),
            MockBackend(ok if skip else progress, ok, ok, ok),
            read,
            ArrangeTool(simulated, directory, (RTCEvent("release_detected", source="mock"),)),
            ManualConfirmHandoff(True),
            sleep=advance,
        )
        return await runner.run("prepare")


async def monitor(cfg, args):
    check_url(args.rollio_url, ("ws", "wss"))
    cfg.policies.book_cup_h50_pending.selected_branch()
    directory = args.run_dir / args.command
    backend = make_backend(cfg, directory)
    scene = SceneStore((directory if args.command == "dry" else args.run_dir) / "scene.json")
    tool = ArrangeTool(cfg, directory, rollio_url=args.rollio_url)
    async with AsyncExitStack() as stack:
        observer = None

        async def read():
            nonlocal observer
            if observer is None:
                observer = await stack.enter_async_context(RollioObserver(args.rollio_url))
            return await observer.read()

        return await Orchestrator(cfg, scene, backend, read, tool).run(args.command)


def main(argv=None):
    parser = argparse.ArgumentParser(description="PiPER harness")
    parser.add_argument("--config", type=Path, default=CONFIG)
    sub = parser.add_subparsers(dest="command", required=True)
    sub.add_parser("check-config").add_argument(
        "--mode", choices=("prepare", "dry", "shadow", "live"), default="prepare"
    )
    sub.add_parser("prepare").add_argument("--already-arranged", action="store_true")
    ui = sub.add_parser("dashboard", help="Local read-only 3D console")
    ui.add_argument("--port", type=int, default=8765)
    ui.add_argument("--dataset", type=Path)
    ui.add_argument("--run-dir", type=Path, default=CONFIG.parent / "runs")
    ui.add_argument("--episode", type=int, default=0)
    ui.add_argument("--observe", action="store_true", help="Subscribe to Rollio snapshots only")
    ui.add_argument("--rollio-url", default=DEFAULT_ROLLIO_URL)
    ui.add_argument("--voice-dir", type=Path, default=CONFIG.parent / "runs/voice")
    for mode in ("dry", "shadow", "live"):
        command = sub.add_parser(mode)
        command.add_argument("--run-dir", type=Path, default=CONFIG.parent / "runs")
        command.add_argument("--rollio-url", default=DEFAULT_ROLLIO_URL)
    data = sub.add_parser("export-data")
    src = data.add_mutually_exclusive_group(required=True)
    src.add_argument("--dataset", type=Path)
    src.add_argument("--index", type=Path)
    data.add_argument("--out", type=Path)
    data.add_argument("--labels", type=Path)
    for side in ("left", "right"):
        data.add_argument(f"--{side}-mm", type=float, default=85.0)
    offline = sub.add_parser("eval-offline")
    offline.add_argument("predictions", type=Path)
    offline.add_argument("--fit", action="store_true")
    offline.add_argument("--temperature", type=float, default=1.0)
    offline.add_argument("--threshold", type=float, default=0.5)
    args = parser.parse_args(argv)
    cmd = args.command
    try:
        mode = cmd if cmd in ("dry", "shadow", "live") else getattr(args, "mode", "prepare")
        cfg = load_config(args.config, mode)
        if cmd == "dashboard":
            from .dashboard.server import serve

            serve(cfg, args)
            return 0
        if cmd == "check-config":
            result = {
                "mode": mode,
                "valid": True,
                "live_ready": False,
                "selection": cfg.policies.book_cup_h50_pending.selected,
            }
        elif cmd == "export-data":
            index = args.index
            if args.dataset:
                if not args.out:
                    parser.error("--dataset requires --out")
                index = extract(args.dataset, args.out, args.left_mm, args.right_mm)
            if args.labels:
                result = export(index, args.labels, cfg.task_contracts.arrange_book_and_cup)
            elif args.dataset:
                result = {"candidates": str(index), "labels": "PENDING"}
            else:
                parser.error("--index requires --labels")
        elif cmd == "eval-offline":
            rows = [json.loads(line) for line in args.predictions.read_text().splitlines()]
            backend = ValenBackend(cfg, args.predictions.parent)
            for row in rows:
                if "answers" in row:
                    if "score" in row or type(row["open_grippers"]) is not bool:
                        raise ValueError(
                            "answers require boolean open_grippers and no precomputed score"
                        )
                    row["score"] = backend.assess(
                        row["answers"], row.get("phase", "evaluate_run"), row["open_grippers"]
                    ).score
            if args.fit:
                result = fit_conformal(
                    rows, cfg.evaluator_valen.calibration.alpha_max_false_success_rate
                )
            else:
                result = metrics(
                    [r["label"] for r in rows],
                    [scale(r["score"], args.temperature) for r in rows],
                    args.threshold,
                )
        elif cmd == "prepare":
            result = dict(mock=True, **asdict(asyncio.run(rehearse(cfg, args.already_arranged))))
        else:
            decision = asyncio.run(monitor(cfg, args))
            print(json.dumps(asdict(decision)))
            return 0 if decision.status in (Status.DRY, Status.SHADOW) else 2
        print(json.dumps(result, ensure_ascii=False, allow_nan=False))
        return 0
    except (ValueError, KeyError, TypeError, OSError, SubtaskNotReadyError, ImportError) as exc:
        parser.error(str(exc))


if __name__ == "__main__":
    raise SystemExit(main())
