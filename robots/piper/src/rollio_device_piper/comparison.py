"""Build an offline J/JS comparison checklist; never open CAN or run commands."""

import json
import shlex
import sys

from .motion import JointLimits, JointTrajectory, MotionError


def comparison_plan(reference_path, report_path):
    """Reuse absolute endpoints from a completed ordinary-J trace.

    Endpoints are historical references, not current feedback. Every generated
    motion command previews/rechecks live state through the existing CLI.
    """
    reference = json.loads(reference_path.read_text(encoding="utf-8"))
    report = json.loads(report_path.read_text(encoding="utf-8"))
    if not isinstance(reference, dict) or not isinstance(report, dict):
        raise MotionError("comparison requires JSON objects")
    interface = reference.get("interface")
    if not isinstance(interface, str) or not interface:
        raise MotionError("reference requires an interface name")
    limits = JointLimits.from_report(report, interface)
    if reference.get("firmware") != limits.firmware:
        raise MotionError("comparison firmware differs from the limits report")
    if reference.get("outcome") != "completed":
        raise MotionError("comparison requires a completed reference trace")
    if reference.get("controller", "move_j") != "move_j":
        raise MotionError("comparison reference must use ordinary move_j")
    if reference.get("target_host_hz") != 200:
        raise MotionError("this comparison requires a 200 Hz reference")
    try:
        saved = reference["trajectory"]
        trajectory = JointTrajectory.plan(
            limits, saved["start_rad"], saved["target_rad"], saved["duration_s"]
        )
    except (KeyError, TypeError) as exc:
        raise MotionError("reference lacks a valid joint trajectory") from exc
    if (
        tuple(saved["start_rad"]) != trajectory.start
        or tuple(saved["target_rad"]) != trajectory.target
    ):
        raise MotionError("reference endpoints must already be wire-quantized")

    def command(target, controller, *, execute=False, trace=None):
        args = [
            sys.executable,
            "-m",
            "rollio_device_piper",
            "move-joints",
            interface,
            "--limits-report",
            str(report_path.resolve()),
            "--target-rad",
            *map(str, target),
            "--duration",
            str(trajectory.duration_s),
            "--frequency-hz",
            "200",
            "--controller",
            controller,
        ]
        if execute:
            args += ["--execute", "--trace", trace]
        return shlex.join(args)

    steps = []
    for name in ("move_j", "js"):
        steps += [
            {
                "step": f"{name}: preview restore start using ordinary J",
                "command": command(trajectory.start, "move_j"),
            },
            {
                "step": f"{name}: restore only after reviewing live preview",
                "command": command(
                    trajectory.start,
                    "move_j",
                    execute=True,
                    trace=f"comparison-{name}-restore-01.json",
                ),
            },
            {
                "step": f"{name}: preview identical absolute destination",
                "command": command(trajectory.target, name),
            },
            {
                "step": f"{name}: execute once after reviewing live preview",
                "command": command(
                    trajectory.target, name, execute=True, trace=f"comparison-{name}-200-01.json"
                ),
            },
        ]
    return {
        "offline": True,
        "commands_executed": False,
        "reference": str(reference_path),
        "reference_controller_recorded": "controller" in reference,
        "historical_start_rad": trajectory.start,
        "absolute_target_rad": trajectory.target,
        "duration_s": trajectory.duration_s,
        "frequency_hz": 200,
        "steps": steps,
        "notes": [
            "Prints commands only; never enables, opens CAN or executes them.",
            "Each command reads current feedback; historical start is not a live state.",
            "Review live previews and clearance before executing each stage.",
            "Restoring is an ordinary J movement, not a zero/reset operation.",
            "Actual measured start positions may differ; compare traces before ranking performance.",
            "Missing legacy controller metadata is assumed ordinary J and flagged for review.",
            "Choose new log filenames when any generated filename already exists.",
        ],
    }
