from __future__ import annotations

import argparse
from collections.abc import Sequence
from pathlib import Path
from typing import Any


def add_task_config_arguments(parser: argparse.ArgumentParser) -> None:
    parser.add_argument(
        "--task-config",
        type=Path,
        default=None,
        help="YAML task config to load trajectory/frame defaults from",
    )
    parser.add_argument(
        "--task-handler",
        default=None,
        help="HandlerTypes key to use; defaults to Task.default_hid, then handle",
    )
    parser.add_argument(
        "--task-pipeline",
        default="door_open",
        help="Pipelines key used to infer open/return trajectory actions",
    )
    parser.add_argument(
        "--task-open-action",
        default=None,
        help="AtomicActions key mapped to --open-trajectory; defaults to first traj in pipeline",
    )
    parser.add_argument(
        "--task-return-action",
        default=None,
        help="AtomicActions key mapped to --return-trajectory; defaults to second traj in pipeline",
    )
    parser.add_argument(
        "--task-data-root",
        type=Path,
        default=None,
        help="optional root for relative playback files from HandlerTypes",
    )


def apply_task_config_defaults(
    parser: argparse.ArgumentParser,
    argv: Sequence[str] | None,
    *,
    script_path: Path,
) -> None:
    config_args = parse_task_config_args(argv)
    if config_args.task_config is None:
        return
    defaults = task_config_defaults(
        config_args.task_config,
        script_path=script_path,
        task_handler=config_args.task_handler,
        pipeline=config_args.task_pipeline,
        open_action=config_args.task_open_action,
        return_action=config_args.task_return_action,
        data_root=config_args.task_data_root,
    )
    parser.set_defaults(**defaults)


def parse_task_config_args(argv: Sequence[str] | None) -> argparse.Namespace:
    parser = argparse.ArgumentParser(add_help=False)
    add_task_config_arguments(parser)
    args, _ = parser.parse_known_args(argv)
    return args


def task_config_defaults(
    config_path: Path,
    *,
    script_path: Path,
    task_handler: str | None,
    pipeline: str | None,
    open_action: str | None,
    return_action: str | None,
    data_root: Path | None,
) -> dict[str, Any]:
    config_path = config_path.expanduser().resolve()
    config = load_yaml_mapping(config_path)
    atomic_actions = mapping(config.get("AtomicActions"), "AtomicActions")
    handler_types = mapping(config.get("HandlerTypes"), "HandlerTypes")
    task = as_mapping(config.get("Task"))
    pipeline_actions = infer_pipeline_actions(config, pipeline)
    if open_action is None:
        open_action = pipeline_actions[0] if pipeline_actions else "traj_push"
    if return_action is None and len(pipeline_actions) > 1:
        return_action = pipeline_actions[1]
    handler_name = select_handler_name(task_handler, task, handler_types)
    handler = mapping(handler_types.get(handler_name), f"HandlerTypes.{handler_name}")

    defaults: dict[str, Any] = {
        "task_config": config_path,
        "task_handler": handler_name,
        "task_pipeline": pipeline,
        "task_open_action": open_action,
        "task_return_action": return_action,
    }

    rotate = as_mapping(atomic_actions.get("rotate"))
    if rotate:
        set_if_present(defaults, "handle_rotate_deg", rotate, "angle_deg", float)

    if is_enabled_action(open_action):
        apply_action_defaults(
            defaults,
            prefix="open",
            action_name=str(open_action),
            atomic_actions=atomic_actions,
            handler=handler,
            config_path=config_path,
            script_path=script_path,
            data_root=data_root,
        )
    if is_enabled_action(return_action):
        apply_action_defaults(
            defaults,
            prefix="return",
            action_name=str(return_action),
            atomic_actions=atomic_actions,
            handler=handler,
            config_path=config_path,
            script_path=script_path,
            data_root=data_root,
        )

    return defaults


def load_yaml_mapping(path: Path) -> dict[str, Any]:
    try:
        import yaml
    except ImportError as exc:
        raise RuntimeError("PyYAML is required for --task-config") from exc

    with path.open(encoding="utf-8") as f:
        data = yaml.safe_load(f) or {}
    return mapping(data, str(path))


def apply_action_defaults(
    defaults: dict[str, Any],
    *,
    prefix: str,
    action_name: str,
    atomic_actions: dict[str, Any],
    handler: dict[str, Any],
    config_path: Path,
    script_path: Path,
    data_root: Path | None,
) -> None:
    action = mapping(atomic_actions.get(action_name), f"AtomicActions.{action_name}")
    source = action.get("source")
    if source:
        playback_key = source_to_handler_key(str(source))
        playback_path = handler.get(playback_key)
        if playback_path:
            defaults[f"{prefix}_trajectory"] = str(
                resolve_playback_path(
                    str(playback_path),
                    config_path=config_path,
                    script_path=script_path,
                    data_root=data_root,
                )
            )
    set_if_present(defaults, f"{prefix}_start_frame", action, "start_frame", int)
    set_if_present(defaults, f"{prefix}_end_frame", action, "end_frame", int_or_none)
    if prefix == "open":
        apply_pushpull_defaults(defaults, action)
    set_if_present(defaults, "gripper_closed", action, "gripper_pos", float)


def apply_pushpull_defaults(defaults: dict[str, Any], action: dict[str, Any]) -> None:
    axis = action.get("axis")
    if axis in {"x", "y", "z"} and "distance_m" in action:
        direction = float(action.get("direction", 1.0))
        distance = float(action["distance_m"]) * direction
        delta = [0.0, 0.0, 0.0]
        delta[{"x": 0, "y": 1, "z": 2}[str(axis)]] = distance
        defaults["open_delta"] = delta
    if "steps" in action and "step_interval_s" in action:
        defaults["open_duration"] = max(
            1e-3, float(action["steps"]) * float(action["step_interval_s"])
        )


def resolve_playback_path(
    value: str,
    *,
    config_path: Path,
    script_path: Path,
    data_root: Path | None,
) -> Path:
    path = Path(value).expanduser()
    if path.is_absolute():
        return path

    script_dir = script_path.resolve().parent
    basename = path.name
    candidates: list[Path] = []
    if data_root is not None:
        root = data_root.expanduser()
        candidates.extend([root / path, root / basename])
    candidates.extend(
        [
            config_path.parent / path,
            script_dir / path,
            script_dir.parent / path,
            Path.cwd() / path,
            script_dir / basename,
            script_dir.parent / "configs" / basename,
            Path.cwd() / basename,
        ]
    )
    for candidate in candidates:
        if candidate.exists():
            return candidate.resolve()
    return (config_path.parent / path).resolve()


def source_to_handler_key(source: str) -> str:
    if source.startswith("handler_"):
        return source[len("handler_") :]
    return source


def infer_pipeline_actions(config: dict[str, Any], pipeline: str | None) -> list[str]:
    if not pipeline:
        return []
    pipelines = as_mapping(config.get("Pipelines"))
    pipeline_cfg = as_mapping(pipelines.get(pipeline))
    steps = pipeline_cfg.get("steps")
    if not isinstance(steps, list):
        return []
    return [str(step) for step in steps if is_playback_step(str(step))]


def is_playback_step(step: str) -> bool:
    return step.startswith("traj_") or step.startswith("pushpull_")


def select_handler_name(
    requested: str | None,
    task: dict[str, Any],
    handler_types: dict[str, Any],
) -> str:
    candidates = [requested, task.get("default_hid"), "handle"]
    for candidate in candidates:
        if candidate is not None and str(candidate) in handler_types:
            return str(candidate)
    available = ", ".join(str(name) for name in handler_types)
    raise ValueError(f"no usable HandlerTypes entry found; available: {available}")


def set_if_present(
    defaults: dict[str, Any],
    dest: str,
    source: dict[str, Any],
    key: str,
    cast: Any,
) -> None:
    if key in source and source[key] is not None:
        defaults[dest] = cast(source[key])


def is_enabled_action(value: str | None) -> bool:
    return value is not None and value.strip().lower() not in {"", "none", "null", "false"}


def int_or_none(value: Any) -> int | None:
    if value is None:
        return None
    return int(value)


def mapping(value: Any, name: str) -> dict[str, Any]:
    if not isinstance(value, dict):
        raise ValueError(f"{name} must be a mapping")
    return value


def as_mapping(value: Any) -> dict[str, Any]:
    return value if isinstance(value, dict) else {}
