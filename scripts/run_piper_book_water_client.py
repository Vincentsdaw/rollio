#!/usr/bin/env python3
"""Request action chunks from the dual-PiPER book-water LeRobot deployment."""

from __future__ import annotations

import argparse
import asyncio
from collections.abc import Callable, Iterator, Mapping
from contextlib import closing, contextmanager
from dataclasses import dataclass
import json
import logging
import math
from pathlib import Path
import sys
import time
from typing import TYPE_CHECKING
from uuid import uuid4

import numpy as np

if TYPE_CHECKING:
    from lerobot.inference import FeatureSpec
    from lerobot.remote_inference import RemoteClient


DEPLOYMENT = "book-water-015000"
SEMANTICS = "book-water-aligned-v3"
ENDPOINT = "tcp/127.0.0.1:7448"
ROLLIO_URL = "ws://127.0.0.1:9100"
TASK = (
    "Place the book on the bookshelf, then pour water from the water bottle into the cup, "
    "and finally place the cup on the coaster"
)
FPS = 30
STEPS = 50
STATE_KEY = "observation.state"
IMAGE_SHAPE = (480, 640, 3)
CAMERAS = {
    f"{camera}/color": f"observation.images.{camera}__color"
    for camera in ("third_person", "wrist_left", "wrist_right")
}
STATE_SOURCES = {
    (f"piper_{side}/{part}", kind): tuple(
        f"piper_{side}__{part}.{kind}.{component}" for component in components
    )
    for side in ("left", "right")
    for part, kind, components in (
        ("arm", "joint_position", tuple(f"joint_{i}" for i in range(6))),
        ("arm", "end_effector_pose", ("x", "y", "z", "qx", "qy", "qz", "qw")),
        ("gripper", "parallel_position", ("parallel_0",)),
    )
}
STATE_NAMES = {name for names in STATE_SOURCES.values() for name in names}
ACTION_NAMES = {
    f"piper_{side}__{part}.{field}.{i}"
    for side in ("left", "right")
    for part, field, count in (
        ("arm", "joint_position_target", 6),
        ("gripper", "parallel_width_and_enable", 2),
    )
    for i in range(count)
}


@dataclass(frozen=True)
class DeploymentSchema:
    features: tuple[FeatureSpec, ...]
    action: FeatureSpec
    state_names: tuple[str, ...]
    action_names: tuple[str, ...]

    @classmethod
    def from_yaml(cls, path: Path) -> DeploymentSchema:
        import yaml
        from lerobot.inference import FeatureSpec

        with path.open(encoding="utf-8") as file:
            config = yaml.safe_load(file)
        if not isinstance(config, dict) or (config.get("deployment"), config.get("semantics")) != (
            DEPLOYMENT, SEMANTICS
        ):
            raise ValueError(f"{path} must describe {DEPLOYMENT!r} with semantics {SEMANTICS!r}")
        features = tuple(FeatureSpec(**feature) for feature in config["features"])
        action = FeatureSpec(**config["action_feature"])
        by_name = {feature.name: feature for feature in features}
        if len(features) != 4 or set(by_name) != {STATE_KEY, *CAMERAS.values()}:
            raise ValueError("server.yaml must declare observation.state and the three book-water cameras")
        for key in CAMERAS.values():
            feature = by_name[key]
            if (feature.shape, feature.dtype, feature.kind) != (IMAGE_SHAPE, "uint8", "rgb"):
                raise ValueError(f"Invalid camera schema in server.yaml for {key}")
        for feature, names in ((by_name[STATE_KEY], STATE_NAMES), (action, ACTION_NAMES)):
            if (feature.shape, feature.dtype, feature.kind, set(feature.names)) != (
                (len(names),), "float32", "tensor", names
            ):
                raise ValueError(f"Invalid book-water vector schema in server.yaml for {feature.name}")
        if action.name != "action":
            raise ValueError("server.yaml must declare the action feature as 'action'")
        return cls(features, action, by_name[STATE_KEY].names, action.names)

    def observation(self, state: Mapping[str, float], images: Mapping[str, np.ndarray]) -> dict[str, np.ndarray]:
        if set(state) != STATE_NAMES:
            missing = sorted(STATE_NAMES - state.keys())
            unexpected = sorted(state.keys() - STATE_NAMES)
            raise ValueError(f"State components differ from server.yaml (missing={missing}, unexpected={unexpected})")
        if set(images) != set(CAMERAS.values()):
            raise ValueError(f"Expected exactly these RGB keys: {', '.join(CAMERAS.values())}")
        vector = np.asarray([state[name] for name in self.state_names], dtype=np.float32)
        if vector.shape != (len(self.state_names),) or not np.isfinite(vector).all():
            raise ValueError("State must contain 28 finite scalars")
        for name, image in images.items():
            if not isinstance(image, np.ndarray) or image.shape != IMAGE_SHAPE or image.dtype != np.uint8:
                raise ValueError(f"{name} must be an RGB uint8 array of shape {IMAGE_SHAPE}")
        return {STATE_KEY: vector, **images}


class BookWaterClient:
    """One exclusive Zenoh session for sequential, independent chunk requests."""

    def __init__(self, remote: RemoteClient, schema: DeploymentSchema):
        self.remote = remote
        self.schema = schema
        self._task = None
        self._task_version = 0

    @classmethod
    @contextmanager
    def connect(
        cls, server_yaml: Path, endpoint: str = ENDPOINT, *, expected_artifact: str | None = None
    ) -> Iterator[BookWaterClient]:
        from lerobot.inference import RemoteInferenceConfig
        from lerobot.remote_inference import RemoteClient

        schema = DeploymentSchema.from_yaml(server_yaml)
        config = RemoteInferenceConfig(
            endpoint=endpoint, deployment=DEPLOYMENT, semantics=SEMANTICS, mode="chunk",
            expected_artifact=expected_artifact,
        )
        with closing(RemoteClient.connect(config)) as remote:
            caps = remote.capabilities
            if (caps.prediction_steps, caps.execution_steps) != (STEPS, STEPS):
                raise ValueError(
                    f"Expected {STEPS} prediction and execution steps, got "
                    f"{caps.prediction_steps} and {caps.execution_steps}"
                )
            remote.admit(
                features=schema.features, action_feature=schema.action,
                semantics=SEMANTICS, action_interval=1 / FPS, mode=config.mode,
            )
            yield cls(remote, schema)

    def infer(
        self,
        state: Mapping[str, float],
        images: Mapping[str, np.ndarray],
        task: str = TASK,
        *,
        capture_time: float | None = None,
        cancelled: Callable[[], bool] | None = None,
    ) -> np.ndarray:
        from lerobot.inference import ChunkRequest, ExecutionMode, ObservationSnapshot
        from lerobot.policies import QueueSnapshot

        if not task.strip():
            raise ValueError("The task text must not be empty")
        captured = time.monotonic() if capture_time is None else capture_time
        if self._task is not None and task != self._task:
            self._task_version += 1
        self._task = task
        generation = self.remote.generation
        observation = ObservationSnapshot(
            self.schema.observation(state, images), captured, task, self._task_version,
            observation_id=uuid4().hex, action_cursor=0, execution_generation=generation,
        )
        request = ChunkRequest(
            observation=observation,
            continuation=QueueSnapshot(
                generation=generation, cursor=0, index=0, model_actions=None,
                canonical_actions=None, provenance=(),
            ),
            request_id=uuid4().hex,
            generation=generation,
            mode=ExecutionMode.CHUNK,
            delay=0,
            submitted_at=time.monotonic(),
        )
        options = {} if cancelled is None else {"cancelled": cancelled}
        actions = self.remote.infer(request, **options).canonical_actions.cpu().numpy()
        if actions.shape != (STEPS, len(ACTION_NAMES)) or not np.isfinite(actions).all():
            raise ValueError("Expected a finite 50×16 canonical action chunk")
        return actions


async def capture_rollio(
    url: str, timeout: float
) -> tuple[dict[str, float], dict[str, np.ndarray], float]:
    from rollio_policy_client import Client, ImageInput, RobotInput

    remaining_state = set(STATE_SOURCES)
    remaining_cameras = set(CAMERAS)
    state, images = {}, {}
    async def read() -> tuple[dict[str, float], dict[str, np.ndarray], float]:
        robot = await Client.connect("websocket", url=url)
        try:
            async for item in robot.obs(decode_images=True):
                if isinstance(item, RobotInput):
                    source = (item.name, item.state_kind)
                    if source in STATE_SOURCES:
                        names = STATE_SOURCES[source]
                        if len(item.values) != len(names):
                            raise ValueError(f"Rollio source {source} must provide {len(names)} values")
                        state.update(zip(names, item.values, strict=True))
                        remaining_state.discard(source)
                elif isinstance(item, ImageInput) and item.name in CAMERAS:
                    if item.decode_error:
                        raise RuntimeError(f"Rollio camera {item.name} failed to decode: {item.decode_error}")
                    if item.rgb_frame is not None:
                        images[CAMERAS[item.name]] = item.rgb_frame
                        remaining_cameras.discard(item.name)
                if not remaining_state and not remaining_cameras:
                    return state, images, time.monotonic()
        finally:
            await robot.close()
        raise ConnectionError(f"Rollio closed {url} before a complete observation arrived")

    try:
        return await asyncio.wait_for(read(), timeout)
    except TimeoutError as exc:
        raise TimeoutError(
            f"Incomplete Rollio observation from {url} "
            f"(missing states={sorted(remaining_state)}, cameras={sorted(remaining_cameras)})"
        ) from exc


def load_observation(path: Path) -> tuple[dict[str, float], dict[str, np.ndarray], float]:
    with np.load(path, allow_pickle=False) as sample:
        names = sample["state_names"]
        values = sample[STATE_KEY]
        if names.shape != (len(STATE_NAMES),) or names.dtype.kind != "U" or values.shape != names.shape:
            raise ValueError("NPZ needs 28 state_names strings and a matching observation.state vector")
        state = dict(zip(names.tolist(), values, strict=True))
        images = {name: sample[name] for name in CAMERAS.values()}
    return state, images, time.monotonic()


def main(argv: list[str] | None = None) -> int:
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--server-yaml", type=Path, required=True)
    parser.add_argument("--endpoint", default=ENDPOINT)
    parser.add_argument("--expected-artifact", help="Optional exact artifact identity reported by LeRobot")
    parser.add_argument("--task", default=TASK)
    parser.add_argument("--capture-timeout", type=float, default=5.0)
    parser.add_argument("--output", type=Path, help="Write the action chunk as JSON instead of printing it")
    source = parser.add_mutually_exclusive_group()
    source.add_argument("--rollio-url", default=ROLLIO_URL, help="Rollio observation WebSocket")
    source.add_argument("--observation-npz", type=Path, help="Submit a saved observation")
    source.add_argument("--check", action="store_true", help="Discover and verify session admission only")
    args = parser.parse_args(argv)
    if not math.isfinite(args.capture_timeout) or args.capture_timeout <= 0:
        parser.error("--capture-timeout must be finite and positive")

    logging.basicConfig(level=logging.INFO, format="%(levelname)s %(message)s")
    try:
        with BookWaterClient.connect(
            args.server_yaml, args.endpoint, expected_artifact=args.expected_artifact
        ) as client:
            result = {
                "deployment": DEPLOYMENT, "semantics": SEMANTICS, "action_fps": FPS,
                "artifact_identity": client.remote.artifact_identity,
                "state_names": client.schema.state_names, "action_names": client.schema.action_names,
            }
            if not args.check:
                if args.observation_npz is not None:
                    state, images, captured = load_observation(args.observation_npz)
                else:
                    state, images, captured = asyncio.run(capture_rollio(args.rollio_url, args.capture_timeout))
                started = time.monotonic()
                actions = client.infer(state, images, args.task, capture_time=captured)
                result.update(
                    task=args.task, actions=actions.tolist(),
                    inference_ms=round((time.monotonic() - started) * 1000, 1),
                )
        payload = json.dumps(result, ensure_ascii=False, allow_nan=False) + "\n"
        if args.output is None:
            sys.stdout.write(payload)
        else:
            args.output.write_text(payload, encoding="utf-8")
    except ImportError as exc:
        parser.exit(1, f"Missing dependency ({exc}). See docs/piper-book-water-remote-client.md.\n")
    except Exception as exc:
        parser.exit(1, f"{DEPLOYMENT}: {exc}\n")
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
