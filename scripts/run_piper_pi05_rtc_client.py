#!/usr/bin/env python3
"""Online inference client and LAN probe for the Rollio dual-PiPER Pi0.5 policy server."""

from __future__ import annotations

import argparse
import asyncio
from collections import deque
from contextlib import ExitStack
from dataclasses import dataclass
from datetime import datetime
from functools import lru_cache
import io
import json
import math
import os
from pathlib import Path
import sys
import time
from typing import Any, Callable, TextIO
from urllib.parse import urlsplit

import numpy as np

SCRIPTS_DIR = Path(__file__).resolve().parent
REPO_ROOT = SCRIPTS_DIR.parent
if str(SCRIPTS_DIR) not in sys.path:
    sys.path.insert(0, str(SCRIPTS_DIR))

from piper_rtc_core import (  # noqa: E402
    CommittedContinuation,
    Continuation,
    LatencyBudget,
    check_compatibility,
    clip_policy_actions,
    consumed_actions,
    default_min_execution_steps,
    default_piper_bounds,
    initial_delay_from_warmup,
    reference_derivatives,
    remaining_intervals,
)
from piper_rtc_prefix import ArmCommandHistory, ExecutionPrefix, SentArmTargets  # noqa: E402
from piper_water_cycle import WaterCycle, WaterStart  # noqa: E402
from piper_water_place import WaterPlacement  # noqa: E402


DEFAULT_POLICY_URL = os.environ.get("ROLLIO_POLICY_URL", "ws://127.0.0.1:18012")
DEFAULT_ROLLIO_URL = "ws://127.0.0.1:9100"
DEFAULT_PROMPT = "Put the book on the bookshelf and the cup on the coaster."
DEFAULT_DATASET_ROOT = REPO_ROOT / "output/书本杯子归位"
DEFAULT_LOG_DIR = REPO_ROOT / "output/infer_logs"

HORIZON = 30
TRAINED_MAX_DELAY = 20
ACTION_DIM = 14
ARM_INDICES = (0, 1, 2, 3, 4, 5, 7, 8, 9, 10, 11, 12)
ARM_JOINT_NAMES = tuple(f"{side}_J{joint}" for side in ("L", "R") for joint in range(1, 7))
GRIPPER_INDICES = (6, 13)
GRIPPER_MIN_M = 0.0
GRIPPER_MAX_M = 0.10
# Feedback allowance for the observed 102.5 mm reading on a
# 100 mm gripper. Never added to command limits or to the trajectory bounds.
GRIPPER_STARTUP_TOLERANCE_M = 0.003
DEFAULT_INFER_TIMEOUT = 8.0
DEFAULT_TRACKING_LAG_RAD = 0.20
SYNC_SETTLE_TOLERANCE_RAD = 0.10
SYNC_RETRY_DRIFT_RAD = 0.03

CAMERA_ORDER = ("third_person", "wrist_left", "wrist_right")
CAMERA_OBS_KEYS = {
    "third_person": "observation.images.third_person__color",
    "wrist_left": "observation.images.wrist_left__color",
    "wrist_right": "observation.images.wrist_right__color",
}


def _pack_array(obj: Any) -> Any:
    """Serialize numpy arrays/scalars in OpenPI msgpack_numpy wire format."""
    if isinstance(obj, np.ndarray):
        return {
            b"__ndarray__": True,
            b"data": np.ascontiguousarray(obj).tobytes(),
            b"dtype": obj.dtype.str,
            b"shape": obj.shape,
        }
    if isinstance(obj, np.generic):
        return {
            b"__npgeneric__": True,
            b"data": obj.item(),
            b"dtype": obj.dtype.str,
        }
    raise TypeError(f"Object of type {type(obj).__name__} is not msgpack serializable")


def _unpack_array(obj: Any) -> Any:
    """Deserialize OpenPI msgpack_numpy arrays/scalars from dict payloads."""
    if isinstance(obj, dict):
        if b"__ndarray__" in obj or "__ndarray__" in obj:
            data = obj[b"data"] if b"data" in obj else obj["data"]
            dtype = obj[b"dtype"] if b"dtype" in obj else obj["dtype"]
            shape = obj[b"shape"] if b"shape" in obj else obj["shape"]
            return np.ndarray(buffer=data, dtype=np.dtype(dtype), shape=shape).copy()
        if b"__npgeneric__" in obj or "__npgeneric__" in obj:
            data = obj[b"data"] if b"data" in obj else obj["data"]
            dtype = obj[b"dtype"] if b"dtype" in obj else obj["dtype"]
            return np.dtype(dtype).type(data)
    return obj


def _require_msgpack():
    try:
        import msgpack
        return msgpack
    except ModuleNotFoundError:
        try:
            from pip._vendor import msgpack
            return msgpack
        except ModuleNotFoundError as exc:
            raise RuntimeError(
                "Missing `msgpack` package (and `pip._vendor.msgpack` fallback). "
                "Install `msgpack` or run via `uv run --project robots/policy-client --with msgpack ...`"
            ) from exc


def packb(payload: dict[str, Any]) -> bytes:
    msgpack = _require_msgpack()
    return msgpack.packb(payload, default=_pack_array, use_bin_type=True)


def unpackb(raw: bytes) -> Any:
    msgpack = _require_msgpack()
    return msgpack.unpackb(raw, object_hook=_unpack_array, raw=False, strict_map_key=False)


def _ensure_rollio_client_on_path() -> None:
    repo_client_src = Path(__file__).resolve().parents[1] / "robots" / "policy-client" / "src"
    if repo_client_src.is_dir() and str(repo_client_src) not in sys.path:
        sys.path.insert(0, str(repo_client_src))


def _load_video_frame_rgb(video_path: Path, frame_idx: int) -> np.ndarray | None:
    if not video_path.is_file():
        return None
    try:
        import cv2
    except ImportError:
        return None

    cap = cv2.VideoCapture(str(video_path))
    try:
        if not cap.isOpened():
            return None
        if frame_idx > 0:
            cap.set(cv2.CAP_PROP_POS_FRAMES, float(frame_idx))
        ok, bgr = cap.read()
        if not ok or bgr is None:
            cap.set(cv2.CAP_PROP_POS_FRAMES, 0.0)
            ok, bgr = cap.read()
        if not ok or bgr is None:
            return None
        return np.ascontiguousarray(cv2.cvtColor(bgr, cv2.COLOR_BGR2RGB), dtype=np.uint8)
    finally:
        cap.release()


@lru_cache(maxsize=1)
def _load_image_backend() -> tuple[str, Any]:
    """Choose the shared scaling and JPEG implementation in preference order."""
    try:
        from PIL import Image

        return "pillow", Image
    except ImportError:
        pass
    try:
        import cv2

        return "cv2", cv2
    except ImportError:
        import av

        return "pyav", av


def _resize_with_pad_rgb(arr: np.ndarray, target_h: int = 224, target_w: int = 224) -> np.ndarray:
    """Aspect-preserving resize + zero-pad to (target_h, target_w, 3), matching OpenPI."""
    arr = np.ascontiguousarray(arr, dtype=np.uint8)
    h, w = arr.shape[:2]
    if h == target_h and w == target_w:
        return arr
    ratio = max(w / float(target_w), h / float(target_h))
    new_w = max(1, int(round(w / ratio)))
    new_h = max(1, int(round(h / ratio)))

    backend, image_lib = _load_image_backend()
    if backend == "pillow":
        scaled = np.asarray(image_lib.fromarray(arr).resize((new_w, new_h), image_lib.BILINEAR), dtype=np.uint8)
    elif backend == "cv2":
        scaled = image_lib.resize(arr, (new_w, new_h), interpolation=image_lib.INTER_LINEAR)
    else:
        frame = image_lib.VideoFrame.from_ndarray(arr, format="rgb24")
        scaled = frame.reformat(
            width=new_w,
            height=new_h,
            format="rgb24",
            interpolation="BILINEAR",
        ).to_ndarray()

    out = np.zeros((target_h, target_w, 3), dtype=np.uint8)
    pad_h0 = (target_h - new_h) // 2
    pad_w0 = (target_w - new_w) // 2
    out[pad_h0 : pad_h0 + new_h, pad_w0 : pad_w0 + new_w] = scaled
    return out


def _encode_jpeg_rgb(arr: np.ndarray, quality: int = 92) -> bytes:
    """Encode an HWC uint8 RGB image to JPEG bytes using PIL, OpenCV, or PyAV."""
    arr = np.ascontiguousarray(arr, dtype=np.uint8)
    q = max(1, min(100, int(quality)))
    backend, image_lib = _load_image_backend()
    if backend == "pillow":
        buf = io.BytesIO()
        image_lib.fromarray(arr).save(buf, format="JPEG", quality=q, subsampling=0)
        return buf.getvalue()

    if backend == "cv2":
        bgr = image_lib.cvtColor(arr, image_lib.COLOR_RGB2BGR)
        ok, enc = image_lib.imencode(".jpg", bgr, [image_lib.IMWRITE_JPEG_QUALITY, q])
        if not ok:
            raise RuntimeError("cv2.imencode failed for JPEG")
        return enc.tobytes()

    h, w = arr.shape[:2]
    qscale = max(2, min(31, int(round(2 + (100 - q) * 29 / 99))))
    codec = image_lib.CodecContext.create("mjpeg", "w")
    codec.width = w
    codec.height = h
    codec.pix_fmt = "yuvj420p"
    codec.qmin = qscale
    codec.qmax = qscale
    codec.options = {"qscale": str(qscale)}
    codec.open()
    frame = image_lib.VideoFrame.from_ndarray(arr, format="rgb24").reformat(format="yuvj420p")
    packets = codec.encode(frame) + codec.encode(None)
    return b"".join(bytes(p) for p in packets)


def _resolve_wire_image_encoding(
    requested: str, rtc_meta: dict[str, Any], print_line: Callable[[str], None] = print
) -> str:
    if requested != "raw" and not rtc_meta.get("supports_jpeg_images", False):
        print_line(
            f"Warning: policy server does not advertise supports_jpeg_images; falling back from {requested!r} to 'raw'."
        )
        return "raw"
    return requested


def _get_rtc_metadata(
    meta: dict[str, Any], no_rtc: bool, *, require_hard_lock: bool = False
) -> dict[str, Any]:
    rtc_meta = meta.get("piper_rtc")
    if not isinstance(rtc_meta, dict):
        rtc_meta = {}
    if not no_rtc:
        if rtc_meta.get("protocol_version") != 3:
            raise RuntimeError(f"Policy server metadata missing Guided RTC v3 capability: {meta!r}")
        if require_hard_lock and (
            rtc_meta.get("prefix_conditioning") != "flow-bridge-v1" or not _uses_hard_prefix_lock(rtc_meta)
        ):
            raise RuntimeError(
                "Policy server is running without flow-bridge-v1 hard prefix lock, "
                "but --require-hard-lock was requested."
            )
    return rtc_meta


def _check_task_profile(args: argparse.Namespace, meta: dict[str, Any], rtc: dict[str, Any]) -> None:
    """Check the launcher's model and motion contract before warmup or Rollio connection."""
    trained = getattr(args, "training_rtc", False)
    if trained != (rtc.get("prefix_conditioning") == "training-rtc-v1"):
        raise RuntimeError("RTC profile mismatch: training-rtc-v1 requires an explicit matching client profile")
    if args.expected_exp_name is not None and args.expected_exp_name != meta.get("exp_name"):
        raise RuntimeError(f"RTC profile mismatch: expected exp_name={args.expected_exp_name!r}, got {meta.get('exp_name')!r}")
    if args.expected_checkpoint_step is None:
        return
    expected = {
        "checkpoint_step": args.expected_checkpoint_step, "prompt": args.prompt,
        "action_horizon": args.action_horizon or HORIZON, "policy_hz": args.action_hz, "action_dim": ACTION_DIM,
        "camera_keys": list(CAMERA_OBS_KEYS.values()), "action_space": "delta",
    }
    guided = {
        "prefix_conditioning": "soft-vjp-v1", "hard_prefix_lock": False,
        "attention_schedule": "exp", "guidance_extent": "all_remaining",
        "num_steps": 5, "supports_jpeg_images": True,
    }
    if trained:
        guided.update(mode="trained", prefix_conditioning="training-rtc-v1", hard_prefix_lock=True,
                      attention_schedule="none", guidance_extent="none", max_delay=TRAINED_MAX_DELAY,
                      locked_action_dims=ACTION_DIM, horizon=50)
    for data, fields in ((meta, expected), (rtc, guided)):
        for key, value in fields.items():
            if data.get(key) != value:
                raise RuntimeError(f"RTC profile mismatch: expected {key}={value!r}, got {data.get(key)!r}")


def _uses_hard_prefix_lock(rtc_info: dict[str, Any], *, fallback: bool = False) -> bool:
    hard_lock = rtc_info.get("hard_prefix_lock")
    if isinstance(hard_lock, bool):
        return hard_lock
    conditioning = rtc_info.get("prefix_conditioning")
    return fallback if conditioning is None else conditioning == "flow-bridge-v1"


def _verify_rtc_reply(
    response: dict[str, Any],
    *,
    expected_delay: int,
    expected_s: int,
    previous_suffix: np.ndarray,
    actions: np.ndarray,
    hard_required: bool,
    fallback_hard_lock: bool = True,
) -> tuple[bool, float]:
    """Validate the RTC reply and measure drift over the requested prefix."""
    rtc_status = response.get("rtc_status", {})
    if not isinstance(rtc_status, dict) or rtc_status.get("roundtrip_passed") is not True:
        raise RuntimeError(f"Server RTC roundtrip check failed: {rtc_status!r}")
    for field, expected in (
        ("inference_delay", expected_delay),
        ("execution_horizon", expected_s),
        ("prefix_length", len(previous_suffix)),
    ):
        actual = rtc_status.get(field)
        if actual != expected:
            raise RuntimeError(f"Server RTC {field}={actual} differs from requested {expected}")
    hard_lock = _uses_hard_prefix_lock(rtc_status, fallback=fallback_hard_lock)
    if hard_required and not hard_lock:
        raise RuntimeError(f"Server reply dropped hard prefix lock: {rtc_status!r}")
    locked_steps = rtc_status.get("locked_steps")
    if hard_lock and locked_steps != expected_delay:
        raise RuntimeError(f"Server RTC locked_steps={locked_steps} differs from expected {expected_delay}")
    prefix_err = (
        float(np.max(np.abs(actions[:expected_delay] - previous_suffix[:expected_delay])))
        if expected_delay > 0
        else 0.0
    )
    if hard_lock and prefix_err > 1e-4:
        raise RuntimeError(f"RTC committed prefix drifted by {prefix_err:.6g} (> 1e-4)")
    return hard_lock, prefix_err


def _log_wire_image_encoding(
    wire_encoding: str, jpeg_quality: int, print_line: Callable[[str], None] = print
) -> str:
    backend = "raw" if wire_encoding == "raw" else _load_image_backend()[0]
    print_line(f"Wire image encoding: {wire_encoding} (backend={backend}, jpeg_quality={jpeg_quality})")
    if backend == "pyav":
        print_line(
            "WARNING: PyAV JPEG fallback takes about 25–35 ms for synchronous encoding and uses different "
            "chroma subsampling from the offline Pillow evaluation. Run uv with --with pillow."
        )
    return backend


def _prepare_wire_obs(obs: dict[str, Any], image_encoding: str, jpeg_quality: int) -> dict[str, Any]:
    """Optionally pad-resize and JPEG-compress camera arrays before WebSocket transmission."""
    if image_encoding == "raw":
        return obs
    out = dict(obs)
    for key in CAMERA_OBS_KEYS.values():
        value = out.get(key)
        if isinstance(value, np.ndarray):
            img = _resize_with_pad_rgb(value, 224, 224) if image_encoding == "jpeg224" else value
            out[key] = _encode_jpeg_rgb(img, quality=jpeg_quality)
    return out


def _build_probe_observation(dataset_root: Path, episode_index: int, frame_idx: int, state: np.ndarray, prompt: str) -> tuple[dict[str, Any], str]:
    images: dict[str, np.ndarray] = {}
    used_real_video = True
    for cam_idx, cam_name in enumerate(CAMERA_ORDER):
        obs_key = CAMERA_OBS_KEYS[cam_name]
        video_path = dataset_root / "videos" / "chunk-000" / obs_key / f"episode_{episode_index:06d}.mp4"
        frame = _load_video_frame_rgb(video_path, frame_idx)
        if frame is None:
            used_real_video = False
            # Deterministic synthetic RGB test card fallback if dataset videos are absent.
            frame = np.full((480, 640, 3), fill_value=40 + 50 * cam_idx, dtype=np.uint8)
            frame[120:360, 160:480, cam_idx % 3] = 200
        images[obs_key] = frame

    obs = {
        "state": np.asarray(state, dtype=np.float32).reshape(ACTION_DIM),
        **images,
        "prompt": prompt,
    }
    return obs, ("dataset_video" if used_real_video else "synthetic_rgb")


def _resolve_server_horizon(
    meta: dict[str, Any], requested_horizon: int | None = None, *, no_rtc: bool = False
) -> int:
    """Resolve the active chunk horizon from server metadata and validate any CLI expectation."""
    min_horizon = 1 if no_rtc else 2
    raw = meta.get("action_horizon")
    if raw is None and isinstance(meta.get("piper_rtc"), dict):
        raw = meta["piper_rtc"].get("horizon")
    if raw is not None:
        if type(raw) is not int or raw < min_horizon:
            raise RuntimeError(f"Policy server reported invalid action_horizon={raw!r} (expected >= {min_horizon})")
        if requested_horizon is not None and requested_horizon != raw:
            raise RuntimeError(
                f"Requested --action-horizon {requested_horizon}, but policy server reports action_horizon={raw}"
            )
        return raw
    return HORIZON if requested_horizon is None else requested_horizon


def _validate_execute_steps_for_horizon(execute_steps: int, horizon: int, *, no_rtc: bool) -> int:
    max_execute_steps = horizon if no_rtc else horizon - 1
    if not 1 <= execute_steps <= max_execute_steps:
        raise ValueError(f"--execute-steps must be in [1, {max_execute_steps}] for horizon={horizon}, got {execute_steps}")
    return max_execute_steps


class OpenPIRTCWebSocketClient:
    """Persistent WebSocket client for OpenPI PiperRTCPolicy server."""

    def __init__(self, url: str) -> None:
        self.url = url
        self._ws = None
        self.metadata: dict[str, Any] = {}
        self.action_horizon: int = HORIZON
        self._lock = asyncio.Lock()

    async def __aenter__(self) -> OpenPIRTCWebSocketClient:
        await self.connect()
        return self

    async def __aexit__(self, exc_type, exc, tb) -> None:
        await self.close()

    async def connect(self) -> dict[str, Any]:
        import websockets

        self._ws = await websockets.connect(self.url, max_size=None, compression=None)
        hello = await self._ws.recv()
        if not isinstance(hello, (bytes, bytearray)):
            raise RuntimeError(f"Expected binary msgpack metadata frame, got {type(hello).__name__}")
        meta = unpackb(bytes(hello))
        if not isinstance(meta, dict):
            raise RuntimeError(f"Expected metadata dict, got {type(meta).__name__}")
        self.metadata = meta
        self.action_horizon = _resolve_server_horizon(meta, no_rtc=True)
        return meta

    async def close(self) -> None:
        if self._ws is not None:
            await self._ws.close()
            self._ws = None

    async def infer(self, obs: dict[str, Any], *, timeout_s: float = DEFAULT_INFER_TIMEOUT) -> tuple[dict[str, Any], float]:
        if self._ws is None:
            raise RuntimeError("Policy client is not connected")
        payload = packb(obs)

        async def exchange() -> bytes | str:
            await self._ws.send(payload)
            return await self._ws.recv()

        async with self._lock:
            t0 = time.monotonic()
            try:
                raw_reply = await asyncio.wait_for(exchange(), timeout=timeout_s)
            except asyncio.TimeoutError as exc:
                raise TimeoutError(f"Policy inference timed out after {timeout_s:g}s ({self.url})") from exc
            rtt_ms = (time.monotonic() - t0) * 1000.0
        if not isinstance(raw_reply, (bytes, bytearray)):
            raise RuntimeError(f"Expected binary msgpack reply, got {type(raw_reply).__name__}")
        result = unpackb(bytes(raw_reply))
        if not isinstance(result, dict) or "actions" not in result:
            raise RuntimeError(f"Unexpected policy server response: {result!r}")
        actions = np.asarray(result["actions"], dtype=np.float32)
        if actions.shape != (self.action_horizon, ACTION_DIM) or not np.isfinite(actions).all():
            raise RuntimeError(
                f"Invalid actions shape/values: shape={actions.shape}, expected=({self.action_horizon}, {ACTION_DIM})"
            )
        result["actions"] = actions
        if "rtc" in obs and self.metadata.get("piper_rtc", {}).get("prefix_conditioning") == "training-rtc-v1":
            status = result.get("rtc_status")
            if (not isinstance(status, dict) or status.get("prefix_conditioning") != "training-rtc-v1"
                    or status.get("hard_prefix_lock") is not True):
                raise RuntimeError("Trained RTC reply lost prefix conditioning")
        result["_payload_bytes"] = len(payload)
        return result, rtt_ms


def _snapshot_wire_input(obs: dict[str, Any]) -> dict[str, Any]:
    wire_input = obs.copy()
    # Own the arrays before scheduling the worker so later snapshots cannot overwrite them.
    for key, value in obs.items():
        if isinstance(value, np.ndarray):
            wire_input[key] = value.copy()
    return wire_input


async def _infer_wire_observation(
    client: OpenPIRTCWebSocketClient,
    obs: dict[str, Any],
    wire_encoding: str,
    jpeg_quality: int,
    timeout_s: float,
) -> tuple[dict[str, Any], float, float]:
    started = time.perf_counter()
    if wire_encoding == "raw":
        wire_obs = obs
    else:
        wire_obs = await asyncio.to_thread(_prepare_wire_obs, obs, wire_encoding, jpeg_quality)
    encode_ms = (time.perf_counter() - started) * 1000.0
    result, rtt_ms = await client.infer(wire_obs, timeout_s=timeout_s)
    return result, encode_ms, rtt_ms


def _resolve_execute_steps(args: argparse.Namespace, horizon: int) -> int:
    if args.execute_steps is not None:
        s = int(args.execute_steps)
    elif args.no_rtc:
        s = min(10, horizon)
    elif args.async_blend:
        s = min(10, horizon - 1)
    else:
        s = default_min_execution_steps(horizon)
    _validate_execute_steps_for_horizon(s, horizon, no_rtc=args.no_rtc)
    return s


async def _calibrate_rtc_delay(
    args: argparse.Namespace,
    infer_chunk: Callable[[dict[str, Any]], Any],
    horizon: int,
    s_min: int,
    hard_prefix_lock: bool,
    print_line: Callable[[str], None],
) -> tuple[int, int | None]:
    """Run synthetic warmup + 2 timed RTC requests before moving the robot."""
    max_legal_d = horizon - s_min
    if getattr(args, "training_rtc", False):
        max_legal_d = min(max_legal_d, TRAINED_MAX_DELAY)
    if args.initial_delay is not None:
        d_init = int(args.initial_delay)
        if not 0 <= d_init <= max_legal_d:
            raise ValueError(
                f"Invalid --initial-delay={d_init} for s_min={s_min}, horizon={horizon}: "
                f"require 0 <= d <= horizon - s_min ({max_legal_d})"
            )
        return d_init, None

    if args.skip_rtc_warmup:
        fallback = max(1, math.ceil(0.35 * args.action_hz))
        return max(0, min(fallback, max_legal_d)), None

    probe = {
        "state": np.zeros((ACTION_DIM,), dtype=np.float32),
        "prompt": args.prompt,
        **{key: np.zeros((480, 640, 3), dtype=np.uint8) for key in CAMERA_OBS_KEYS.values()},
    }
    first_res, _, _ = await infer_chunk(probe)
    first_actions = np.asarray(first_res["actions"], dtype=np.float32)
    warm_s = max(s_min, min(horizon // 2, max(1, horizon // 3)))
    warm_d = min(10, warm_s, horizon - warm_s)
    warm_suffix = np.ascontiguousarray(first_actions[warm_s:], dtype=np.float32)
    warm_payload = {
        **probe,
        "rtc": {
            "protocol_version": 3,
            "previous_actions": warm_suffix,
            "inference_delay": warm_d,
            "execution_horizon": warm_s,
            "max_guidance_weight": float(args.max_guidance_weight),
        },
    }
    warm_res, _, _ = await infer_chunk(warm_payload)
    _verify_rtc_reply(
        warm_res,
        expected_delay=warm_d,
        expected_s=warm_s,
        previous_suffix=warm_suffix,
        actions=warm_res["actions"],
        hard_required=bool(args.require_hard_lock),
        fallback_hard_lock=hard_prefix_lock,
    )

    rtts_s: list[float] = []
    for _ in range(2):
        measured, enc_ms, rtt_ms = await infer_chunk(warm_payload)
        _verify_rtc_reply(
            measured,
            expected_delay=warm_d,
            expected_s=warm_s,
            previous_suffix=warm_suffix,
            actions=measured["actions"],
            hard_required=bool(args.require_hard_lock),
            fallback_hard_lock=hard_prefix_lock,
        )
        rtts_s.append((enc_ms + rtt_ms) / 1000.0)

    nominal = initial_delay_from_warmup(rtts_s, args.action_hz)
    d_init = max(0, min(nominal, max_legal_d))
    if nominal > d_init:
        print_line(
            f"[RTC warmup over-window -> clamped] nominal_delay={nominal} steps "
            f"(max_rtt={max(rtts_s) * 1000:.1f}ms), clamped d_init={d_init} (H={horizon}, s_min={s_min})"
        )
    else:
        print_line(
            f"[RTC calibration] max_rtt={max(rtts_s) * 1000:.1f}ms -> nominal={nominal}, d_init={d_init}, s_min={s_min}"
        )
    return d_init, nominal


async def run_probe_server(args: argparse.Namespace) -> int:
    """Validate three LAN inference round trips in the selected mode."""
    inference_mode = _inference_mode(args)
    guided_mode = inference_mode == "rtc_v3"
    async with OpenPIRTCWebSocketClient(args.policy_url) as client:
        meta = client.metadata
        rtc_meta = _get_rtc_metadata(meta, not guided_mode, require_hard_lock=args.require_hard_lock)
        _check_task_profile(args, meta, rtc_meta)
        hard_prefix_lock = _uses_hard_prefix_lock(rtc_meta, fallback=False)
        horizon = _resolve_server_horizon(meta, args.action_horizon, no_rtc=args.no_rtc)
        client.action_horizon = horizon
        execute_steps = _resolve_execute_steps(args, horizon)
        max_delay = horizon - execute_steps
        requested_delay = min(8, max_delay) if args.initial_delay is None else int(args.initial_delay)
        delay = max(0, min(requested_delay, max_delay))
        wire_encoding = _resolve_wire_image_encoding(args.image_encoding, rtc_meta)
        _log_wire_image_encoding(wire_encoding, args.jpeg_quality)

        state = np.zeros((ACTION_DIM,), dtype=np.float32)
        calls = []
        actions = None
        for chunk_idx in range(3):
            frame_idx = chunk_idx * execute_steps
            if actions is not None:
                state_idx = execute_steps if guided_mode else execute_steps - 1
                state = actions[state_idx]
            guided = chunk_idx > 0 and guided_mode

            obs, frame_source = _build_probe_observation(args.dataset_root, episode_index=0, frame_idx=frame_idx, state=state, prompt=args.prompt)
            if guided:
                previous_suffix = np.ascontiguousarray(actions[execute_steps:], dtype=np.float32)
                obs["rtc"] = {
                    "protocol_version": 3,
                    "previous_actions": previous_suffix,
                    "inference_delay": delay,
                    "execution_horizon": execute_steps,
                    "max_guidance_weight": args.max_guidance_weight,
                }
            res, _, rtt_ms = await _infer_wire_observation(
                client, obs, wire_encoding, args.jpeg_quality, args.infer_timeout
            )
            actions = res["actions"]
            call = {
                "step": chunk_idx,
                "mode": "cold_start" if guided_mode and not guided else inference_mode,
                "image_encoding": wire_encoding,
                "payload_kb": round(res.pop("_payload_bytes", 0) / 1024.0, 2),
                "rtt_ms": round(rtt_ms, 2),
                "server_infer_ms": round(float(res.get("server_timing", {}).get("infer_ms", 0.0)), 2),
                "frame_source": frame_source,
            }
            calls.append(call)
            if not guided:
                call["action_shape"] = list(actions.shape)
                continue
            hard_lock, prefix_lock_err = _verify_rtc_reply(
                res,
                expected_delay=delay,
                expected_s=execute_steps,
                previous_suffix=previous_suffix,
                actions=actions,
                hard_required=bool(args.require_hard_lock),
                fallback_hard_lock=hard_prefix_lock,
            )
            boundary_step_deg = (
                float(np.rad2deg(np.max(np.abs(actions[delay, ARM_INDICES] - previous_suffix[delay - 1, ARM_INDICES]))))
                if 0 < delay < horizon
                else 0.0
            )
            call.update(
                {
                    "execution_horizon": execute_steps,
                    "inference_delay": delay,
                    "prefix_lock_err": prefix_lock_err,
                    "boundary_step_deg": round(boundary_step_deg, 3),
                    "roundtrip_passed": True,
                    "hard_prefix_lock": hard_lock,
                    "weight_end": res.get("rtc_status", {}).get("weight_end"),
                }
            )

        summary = {
            "policy_url": args.policy_url,
            "checkpoint_step": meta.get("checkpoint_step"),
            "exp_name": meta.get("exp_name"),
            "action_horizon": meta.get("action_horizon"),
            "action_dim": meta.get("action_dim"),
            "piper_rtc": rtc_meta,
            "calls": calls,
        }
        print("PROBE_SUMMARY", json.dumps(summary, ensure_ascii=False))
    return 0


def _match_robot_values(robots: dict[str, Any], side: str, kind_substr: str, expected_len: int) -> np.ndarray:
    """Find a robot observation vector by side ('left'/'right') and state_kind substring."""
    exact_matches = []
    for key, obs in robots.items():
        key_l = key.lower()
        state_kind_l = str(getattr(obs, "state_kind", "")).lower()
        name_l = str(getattr(obs, "name", "")).lower()
        if side in (key_l if side in key_l else name_l) and (kind_substr in state_kind_l or kind_substr in key_l):
            exact_matches.append((key, obs))
    if len(exact_matches) != 1:
        raise KeyError(
            f"Expected unique match for side={side!r}, kind={kind_substr!r}; got {[k for k, _ in exact_matches]} "
            f"from keys={sorted(robots)}"
        )
    arr = np.asarray(exact_matches[0][1].values, dtype=np.float32)
    if arr.shape != (expected_len,):
        raise ValueError(f"Expected shape ({expected_len},) for {exact_matches[0][0]}, got {arr.shape}")
    return arr


def _match_camera_rgb(
    images: dict[str, Any],
    cam_name: str,
    fallback_rgb: dict[str, np.ndarray] | None = None,
    camera_ts_us: dict[str, int | None] | None = None,
) -> np.ndarray:
    """Find an RGB uint8 frame in snapshot.images by camera bus prefix or substring."""
    if cam_name in images:
        img = images[cam_name]
    else:
        candidates = [obs for key, obs in images.items() if key == f"{cam_name}/color" or key.startswith(f"{cam_name}/") or cam_name in key]
        if len(candidates) != 1:
            raise KeyError(f"Expected unique camera match for {cam_name!r}, available={sorted(images)}")
        img = candidates[0]
    decode_error = getattr(img, "decode_error", None)
    if decode_error:
        raise RuntimeError(f"H.264 decode error for camera {cam_name!r}: {decode_error}")
    frame = getattr(img, "rgb_frame", None)
    if frame is None:
        if fallback_rgb is not None and cam_name in fallback_rgb:
            return fallback_rgb[cam_name]
        raise LookupError(f"Camera {cam_name!r} has no decoded RGB frame yet")
    arr = np.asarray(frame, dtype=np.uint8)
    if arr.ndim != 3 or arr.shape[-1] != 3:
        raise ValueError(f"Expected HWC RGB image for {cam_name!r}, got {arr.shape}")
    if fallback_rgb is not None:
        fallback_rgb[cam_name] = arr
    if camera_ts_us is not None:
        camera_ts_us[cam_name] = _read_obs_timestamp_us(img)
    return arr


def _extract_rollio_observation(
    snapshot: Any,
    prompt: str,
    fallback_rgb: dict[str, np.ndarray] | None = None,
    camera_ts_us: dict[str, int | None] | None = None,
) -> tuple[np.ndarray, dict[str, Any]]:
    left_arm = _match_robot_values(snapshot.robots, "left", "joint_position", 6)
    left_grip = _match_robot_values(snapshot.robots, "left", "parallel_position", 1)
    right_arm = _match_robot_values(snapshot.robots, "right", "joint_position", 6)
    right_grip = _match_robot_values(snapshot.robots, "right", "parallel_position", 1)
    state = np.concatenate([left_arm, left_grip, right_arm, right_grip], axis=0).astype(np.float32)

    obs = {
        "state": state,
        "prompt": prompt,
    }
    for cam_name in CAMERA_ORDER:
        obs[CAMERA_OBS_KEYS[cam_name]] = _match_camera_rgb(snapshot.images, cam_name, fallback_rgb, camera_ts_us)
    return state, obs


def _read_obs_timestamp_us(obs: Any) -> int | None:
    value = getattr(obs, "obs_ts_us", None)
    if isinstance(value, (int, np.integer)) and not isinstance(value, bool) and 0 < value < 10**16:
        return int(value)
    return None


def _observation_timing(
    camera_ts_us: dict[str, int | None], robots: dict[str, Any], now_us: float
) -> tuple[float | None, float | None]:
    camera_times = [ts for name in CAMERA_ORDER if (ts := camera_ts_us.get(name)) is not None]
    if len(camera_times) != len(CAMERA_ORDER):
        return None, None
    oldest_cam = min(camera_times)
    newest_cam = max(camera_times)
    unix_us_min = 10**15  # A 13-digit Unix millisecond timestamp expressed in microseconds.
    cam_age_ms = None
    if oldest_cam >= unix_us_min and newest_cam <= now_us:
        cam_age_ms = (now_us - oldest_cam) / 1000.0

    robot_times = [ts for obs in robots.values() if (ts := _read_obs_timestamp_us(obs)) is not None]
    if not robot_times or len(robot_times) != len(robots):
        return cam_age_ms, None
    oldest_robot = min(robot_times)
    newest_robot = max(robot_times)
    if min(oldest_cam, oldest_robot) < unix_us_min <= max(newest_cam, newest_robot):
        return cam_age_ms, None  # The streams appear to use different clock domains.
    skew_ms = max(newest_cam - oldest_robot, newest_robot - oldest_cam) / 1000.0
    return cam_age_ms, skew_ms


def _max_arm_delta(cmd: np.ndarray, state: np.ndarray) -> tuple[float, str]:
    arm_delta = np.abs((cmd - state)[list(ARM_INDICES)])
    worst = int(np.argmax(arm_delta))
    return float(np.rad2deg(arm_delta[worst])), ARM_JOINT_NAMES[worst]


def _blend_chunk_arm_transition(
    new_actions: np.ndarray, old_suffix: np.ndarray, blend_start_idx: int, blend_steps: int
) -> np.ndarray:
    """Blend aligned arm targets and keep the new chunk's gripper timing."""
    blended = new_actions.copy()
    if blend_steps <= 0 or len(old_suffix) == 0 or blend_start_idx >= len(new_actions):
        return blended
    k_eff = min(blend_steps, len(new_actions) - blend_start_idx)
    for k in range(k_eff):
        idx = blend_start_idx + k
        alpha = 0.5 * (1.0 - math.cos(math.pi * (k + 1) / (k_eff + 1)))
        old_row = old_suffix[min(idx, len(old_suffix) - 1)]
        blended[idx, ARM_INDICES] = (1.0 - alpha) * old_row[list(ARM_INDICES)] + alpha * new_actions[idx, ARM_INDICES]
    return blended


def _resolve_action_targets(action_targets: tuple[Any, ...]) -> dict[str, Any]:
    """Map Rollio manifest action_targets to left/right arm & gripper channels."""
    by_channel = {str(getattr(t, "channel", "")): t for t in action_targets}
    required = ("left_arm", "left_gripper", "right_arm", "right_gripper")
    if all(name in by_channel for name in required):
        return {name: by_channel[name] for name in required}

    resolved: dict[str, Any] = {}
    for target in action_targets:
        label = f"{target.name}/{target.channel}/{target.topic}/{target.state_kind}".lower()
        side = "left" if "left" in label else ("right" if "right" in label else "")
        if not side:
            continue
        if target.value_len == 6 or "joint_position" in target.state_kind:
            resolved[f"{side}_arm"] = target
        elif target.value_len == 1 or "parallel_position" in target.state_kind:
            resolved[f"{side}_gripper"] = target
    missing = [name for name in required if name not in resolved]
    if missing:
        raise RuntimeError(f"Could not map Rollio action targets {missing} from {action_targets!r}")
    return resolved


async def _publish_action_row(client: Any, targets: dict[str, Any], snapshot: Any, cmd: np.ndarray) -> None:
    for channel, values in (
        ("left_arm", cmd[0:6]),
        ("left_gripper", cmd[6:7]),
        ("right_arm", cmd[7:13]),
        ("right_gripper", cmd[13:14]),
    ):
        await client.publish_action(
            targets[channel], values=values.tolist(), source=snapshot, observation_recv_ts_us=snapshot.recv_ts_us
        )


def _apply_safety_filter(
    raw_target: np.ndarray,
    prev_cmd: np.ndarray,
    tick_idx: int,
    ramp_steps: int,
    max_joint_step_rad: float,
    gripper_max_m: float = GRIPPER_MAX_M,
) -> np.ndarray:
    """Blend smoothly at startup and clamp per-tick arm joint steps and gripper widths."""
    target = np.asarray(raw_target, dtype=np.float32).copy()
    if ramp_steps > 0 and tick_idx < ramp_steps:
        alpha = float(tick_idx + 1) / float(ramp_steps)
        target = (1.0 - alpha) * prev_cmd + alpha * target

    if max_joint_step_rad > 0.0:
        for idx in ARM_INDICES:
            delta = float(target[idx] - prev_cmd[idx])
            if abs(delta) > max_joint_step_rad:
                target[idx] = prev_cmd[idx] + math.copysign(max_joint_step_rad, delta)

    for idx in GRIPPER_INDICES:
        target[idx] = float(np.clip(target[idx], GRIPPER_MIN_M, gripper_max_m))
    return target


@dataclass
class ChunkBuffer:
    actions: np.ndarray
    chunk_id: int
    start_tick: int
    dispatched: bool = False


@dataclass
class PendingChunk:
    task: asyncio.Task
    mode: str
    dispatch_tick: int
    dispatch_s: int
    delay: int
    old_suffix: np.ndarray
    sent_at: float = 0.0
    execution_prefix: ExecutionPrefix | None = None


def _oldest_input_us(camera_ts_us: dict[str, int | None], robots: dict[str, Any]) -> int:
    # Decoded RGB can be reused. Its timestamp must remain that of the cached frame.
    stamps = [camera_ts_us.get(name) for name in CAMERA_ORDER]
    stamps.extend(_read_obs_timestamp_us(robot) for robot in robots.values())
    now = time.time_ns() // 1000
    if not robots or any(t is None or not 0 <= now - t <= 250_000 for t in stamps):
        raise RuntimeError("All camera and robot timestamps must be within the last 250 ms")
    return min(stamps)


def _inference_mode(args: argparse.Namespace) -> str:
    if args.no_rtc:
        return "sync_chunk"
    return "async_blend" if args.async_blend else "rtc_v3"


def _replace_nonfinite(value: Any) -> Any:
    """Keep non-finite measurements representable as null in JSON diagnostics."""
    if isinstance(value, float) and not math.isfinite(value):
        return None
    if isinstance(value, dict):
        return {key: _replace_nonfinite(item) for key, item in value.items()}
    if isinstance(value, (list, tuple)):
        return [_replace_nonfinite(item) for item in value]
    return value


@dataclass
class LiveRunLog:
    text_file: TextIO | None = None
    events_file: TextIO | None = None
    ticks: int = 0
    policy_meta: dict[str, Any] | None = None
    wire_encoding: str | None = None
    image_backend: str | None = None
    started: bool = False
    stop_reason: str | None = None

    def print(self, message: str) -> None:
        print(message)
        if self.text_file is not None:
            print(message, file=self.text_file, flush=True)

    def event(self, name: str, *, flush: bool = False, ts: float | None = None, **fields: Any) -> None:
        if self.events_file is None:
            return
        entry = {"event": name, "ts": time.time() if ts is None else ts, **fields}
        try:
            line = json.dumps(entry, ensure_ascii=False, default=str, allow_nan=False)
        except ValueError:
            line = json.dumps(_replace_nonfinite(entry), ensure_ascii=False, default=str, allow_nan=False)
        self.events_file.write(line + "\n")
        if flush:
            self.events_file.flush()

    def start(self, args: argparse.Namespace, ts: float) -> None:
        self.started = True
        self.event(
            "start", ts=ts, flush=True, args=vars(args), policy_meta=self.policy_meta,
            wire_encoding=self.wire_encoding, image_backend=self.image_backend,
        )


def _open_run_logs(args: argparse.Namespace, stack: ExitStack, run_log: LiveRunLog) -> None:
    log_dir = args.log_dir.absolute()
    log_dir.mkdir(parents=True, exist_ok=True)
    actuation = "execute" if args.execute else "dryrun"
    inference = {"sync_chunk": "sync", "rtc_v3": "rtc", "async_blend": "async_blend"}[_inference_mode(args)]
    stem = f"run_{datetime.now():%Y%m%d_%H%M%S}_{actuation}_{inference}"
    attempt = 1
    while True:
        prefix = stem if attempt == 1 else f"{stem}_{attempt}"
        text_path = log_dir / f"{prefix}.log"
        events_path = log_dir / f"{prefix}.jsonl"
        if not events_path.exists():
            try:
                run_log.text_file = stack.enter_context(text_path.open("x", encoding="utf-8"))
            except FileExistsError:
                pass
            else:
                break
        attempt += 1
    run_log.events_file = stack.enter_context(events_path.open("x", encoding="utf-8"))
    run_log.print(f"Run logs: {text_path}")
    run_log.print(f"Run events: {events_path}")


async def run_live_client(args: argparse.Namespace) -> int:
    """Run the Rollio control loop in the selected inference mode."""
    started_at = time.time()
    run_log = LiveRunLog()
    with ExitStack() as stack:
        if not args.no_log_file:
            _open_run_logs(args, stack, run_log)
        error = None
        try:
            return await _run_live_client(args, run_log, started_at)
        except BaseException as exc:
            error = type(exc).__name__
            if str(exc):
                error += f": {exc}"
            run_log.print(f"Run stopped after {run_log.ticks} ticks: {error}")
            raise
        finally:
            if not run_log.started:
                run_log.start(args, started_at)
            reason = {"reason": run_log.stop_reason} if run_log.stop_reason else {}
            run_log.event("stop", flush=True, ticks=run_log.ticks, error=error, **reason)


def _effective_continuation_bounds(
    low: np.ndarray, high: np.ndarray, anchor: np.ndarray, *other_anchors: np.ndarray
) -> tuple[np.ndarray, np.ndarray]:
    """Allow tiny real-encoder arm zero-offsets while keeping grippers strict."""
    eff_low = low.copy()
    eff_high = high.copy()
    arm_idx = list(ARM_INDICES)
    for boundary in (anchor, *other_anchors):
        arr = np.asarray(boundary, dtype=np.float64)
        eff_low[arm_idx] = np.minimum(eff_low[arm_idx], arr[arm_idx] - 1e-4)
        eff_high[arm_idx] = np.maximum(eff_high[arm_idx], arr[arm_idx] + 1e-4)
    return eff_low, eff_high


class _RtcV3Runner:
    """Official Physical Intelligence RTC Algorithm 1 scheduler adapted for dual-arm PiPER."""

    def __init__(
        self,
        args: argparse.Namespace,
        *,
        horizon: int,
        s_min: int,
        d_init: int,
        nominal_delay_steps: int | None,
        hard_prefix_lock: bool,
        infer_chunk: Callable[[dict[str, Any]], Any],
        run_log: LiveRunLog,
        print_line: Callable[[str], None],
    ) -> None:
        self.args = args
        self.horizon = int(horizon)
        self.s_min = int(s_min)
        self.d_init = int(d_init)
        self.nominal_delay_steps = nominal_delay_steps
        self.policy_hz = float(args.action_hz)
        self.execute = bool(args.execute)
        self.require_hard_lock = bool(args.require_hard_lock)
        self.hard_prefix_lock = bool(hard_prefix_lock)
        self.gripper_max_m = float(args.gripper_max_m)
        self.low, self.high = default_piper_bounds(
            ACTION_DIM, ARM_INDICES, GRIPPER_INDICES, gripper_max_m=self.gripper_max_m
        )
        self.budget = LatencyBudget(self.d_init, size=int(args.delay_window))
        self.infer_chunk = infer_chunk
        self.run_log = run_log
        self.print_line = print_line

        self.active_actions: np.ndarray | None = None
        self.cursor = 0
        self.chunk_id = -1
        self.chunk_dispatched = False
        self.pending: PendingChunk | None = None
        self.prev_cmd: np.ndarray | None = None
        self.prev_raw_target: np.ndarray | None = None
        self.hold_started_tick: int | None = None
        self.recovery_attempts = 0
        self.lag_holding = False
        self.trajectory: Continuation | CommittedContinuation | None = None
        self.plan_ms: float | None = None
        self.trajectory_offset = 0
        self.trajectory_elapsed = 0.0
        self.use_c2 = args.rtc_trajectory == "c2"
        self.adaptive = args.rtc_adaptive
        self.history = ArmCommandHistory(c2=self.use_c2) if args.rtc_align_prefix else None
        # The ordinary C2 scheduler counts retimed knots. Sampled prefixes and
        # direct/trained RTC have separate handoff clocks and recovery rules.
        self.check_c2_handoff = (self.adaptive and self.use_c2 and self.history is None
                                 and not args.training_rtc)
        self.retry_after_us: int | None = None
        self.overlap_retries = 0
        self.direct_first_free = 0
        self.wall_delays: deque[float] = deque(maxlen=args.delay_window)
        self.last_request = 0.0
        # The observation barrier is temporary. The left opening is retained
        # until this single water cycle exits, including across RTC recovery.
        self.release_width_m: float | None = None
        self.water_replan: str | None = None
        self.replan_after_us: int | None = None
        self.replan_deadline = 0.0
        self.place = WaterPlacement(self._placement_event) if args.water_place_xy else None
        self.opening_idx: int | None = None
        self.start_watch = WaterStart() if args.water_start_retry else None
        self.start_dispatch_at = 0

    def _placement_event(self, name, **fields):
        self.run_log.event(name, **fields)
        if name == "water_grasp_memory":
            x, y, z = fields["pose"][:3]
            detail = f"left TCP (mm) x={1000*x:.1f} y={1000*y:.1f} z={1000*z:.1f}"
        elif name == "water_xy_plan":
            detail = f"returning above grasp, XY correction={fields['distance_mm']:.1f} mm"
        elif name == "water_lift_stop":
            detail = (f"{fields['reason']} ({fields['source']}), "
                      f"Z={fields['dz_mm']:.1f} mm XY={fields['xy_mm']:.1f} mm")
        else:
            detail = f"measured TCP XY error={fields['error_mm']:.1f} mm"
        self.print_line(f"[water tick={fields['tick']}] {name} {detail}")

    def _clip_chunk(self, raw_actions: np.ndarray) -> np.ndarray:
        actions = clip_policy_actions(raw_actions, self.low, self.high).astype(np.float32)
        if self.place is not None:
            self.place.constrain(actions)
        if self.release_width_m is not None:
            # Apply before C2 planning and before constructing any future RTC
            # prefix. Keep the server response intact for validation and logs.
            actions[:, 6] = self.release_width_m
        return actions

    def observe_water(self, tick, water, phase, state, robot_us, camera_us):
        after_us = max(max(robot_us), max(camera_us))
        if self.place is not None:
            last = self.place.stage
            ready = self.place.ready
            self.place.observe(tick, water.phase, state, self.prev_cmd, robot_us)
            if last == "align" and self.place.stage == "descend":
                self._begin_water_replan("water_xy", after_us)
            elif self.place.ready and not ready:
                self._begin_water_replan("water_place", after_us)
            elif (self.water_replan is None and self.pending is None and not self.lag_holding
                  and self.opening_idx is None and self.place.retry_release()):
                self._begin_water_replan("water_place_retry", after_us)
                self.run_log.event("water_place_retry", tick=tick, attempt=self.place.release_retries,
                                   after_us=after_us, left_m=float(state[6]), flush=True)
                self.print_line(f"[water tick={tick}] Still holding cup at rest. Fresh prediction "
                                f"without RTC prefix ({self.place.release_retries}/2).")
        if phase == "both_released":
            self.confirm_cup_release(tick, state, after_us)
        if (self.start_watch is not None and self.water_replan is None and not self.lag_holding
                and self.start_watch.retry(tick, water.phase, state, self.prev_cmd, robot_us)):
            self._begin_water_replan("water_start", after_us)
            self.run_log.event("water_start_retry", tick=tick, attempt=self.start_watch.retries,
                               state=state.tolist(), after_us=after_us, flush=True)
            self.print_line(f"[water tick={tick}] Near Home with no reach. Fresh prediction "
                            f"without RTC prefix ({self.start_watch.retries}/2).")

    def _begin_water_replan(self, reason, after_us):
        self.retry_after_us = None
        self.water_replan = reason
        self.replan_after_us = after_us
        # Allow for an in-flight exchange and one fresh prediction, plus the
        # normal observation freshness window. Never resume the old plan.
        self.replan_deadline = time.monotonic() + 2 * self.args.infer_timeout + 0.25

    def confirm_cup_release(self, tick: int, state: np.ndarray, after_us: int) -> None:
        """Interrupt the pre-release plan once, on WaterCycle's both_released edge."""
        if self.release_width_m is not None:
            return
        assert self.prev_cmd is not None and self.active_actions is not None
        self.release_width_m = min(self.gripper_max_m, float(max(state[6], self.prev_cmd[6])))
        self._begin_water_replan("water_release", after_us)
        self.run_log.event(
            "water_release_latched", flush=True, tick=tick, chunk_id=self.chunk_id, after_us=after_us,
            left_m=float(state[6]), held_left_m=self.release_width_m, read_idx=self.cursor,
            old_left_m=self.active_actions[self.cursor:, 6].tolist(),
            discarded_request_tick=self.pending.dispatch_tick if self.pending else None,
        )
        self.print_line(f"[water tick={tick}] Holding left gripper at {self.release_width_m * 1000:.1f} mm "
                        "for the rest of this cycle. Waiting for post-release images and feedback.")
        self.prev_cmd = self.prev_cmd.copy()
        self.prev_cmd[6] = self.release_width_m

    def _dispatch_unguided(
        self, tick: int, obs: dict[str, Any], now: float, *, mode: str, dispatch_s: int,
    ) -> None:
        self.last_request = now
        self.pending = PendingChunk(
            task=asyncio.create_task(self.infer_chunk(_snapshot_wire_input(obs))),
            mode=mode, sent_at=now, dispatch_tick=tick, dispatch_s=dispatch_s, delay=0,
            old_suffix=np.empty((0, ACTION_DIM), dtype=np.float32),
        )

    def _discard_old_reply(self) -> bool:
        # The WebSocket has no request IDs. Consume the old reply without
        # installing it, and propagate transport errors before reusing it.
        if self.pending:
            if not self.pending.task.done():
                return False
            self.pending.task.result()
            self.pending = None
        return True

    def _wait_for_water_replan(
        self, tick: int, state: np.ndarray, obs: dict[str, Any], oldest_us: int | None,
    ) -> bool:
        """Hold at the last command until a fresh prefix-free reply can replace the old trajectory."""
        assert self.replan_after_us is not None
        now = time.monotonic()
        if now >= self.replan_deadline:
            raise TimeoutError(f"Timed out waiting for {self.water_replan} replan, stopping new targets")
        mode = f"{self.water_replan}_replan"
        if self.pending and self.pending.mode != mode and not self._discard_old_reply():
            return True
        if (oldest_us is None or oldest_us <= self.replan_after_us or self.lag_holding
                or state[13] < WaterCycle.RELEASE_OPEN_M
                or (self.water_replan in ("water_start", "water_release") and state[6] < WaterCycle.RELEASE_OPEN_M)):
            return True
        if self.pending is None:
            self.run_log.event(
                "rtc_dispatch", tick=tick, chunk_id=self.chunk_id, reason=self.water_replan, s=0, d=0,
                after_us=self.replan_after_us, oldest_us=oldest_us, left_m=float(state[6]),
            )
            self._dispatch_unguided(tick, obs, now, mode=mode, dispatch_s=0)
            return True
        return not self.pending.task.done()

    def _startup_widths(self, state: np.ndarray) -> np.ndarray:
        measured = state[list(GRIPPER_INDICES)]
        bounded = np.clip(measured, GRIPPER_MIN_M, self.gripper_max_m)
        if not np.isfinite(measured).all() or np.any(
            np.abs(measured - bounded) > GRIPPER_STARTUP_TOLERANCE_M + 1e-7
        ):
            raise ValueError(f"Invalid startup gripper feedback (left/right m): {measured.tolist()}")
        return bounded

    @staticmethod
    def _preserve_opening(actions: np.ndarray, first_free: int) -> int | None:
        """Retain only an opening proposed by the policy in the usable suffix."""
        left = actions[first_free:, 6]
        opened = left >= WaterCycle.RELEASE_OPEN_M
        n = WaterCycle.PHASE_SAMPLES
        if len(left) < n:
            return None
        sustained = np.flatnonzero(np.lib.stride_tricks.sliding_window_view(opened, n).all(axis=1))
        if not len(sustained):
            return None
        start = int(sustained[0])
        # Hold the peak of this opening through feedback confirmation. Never
        # reach past a predicted re-grasp to borrow a later, wider opening.
        closed = np.flatnonzero(~opened[start:])
        end = start + int(closed[0]) if len(closed) else len(left)
        peak = start + int(np.argmax(left[start:end]))
        left[peak:] = left[peak]
        return first_free + start

    def _install_trajectory(
        self, actions: np.ndarray, start: int, *, locked_steps: int = 0,
        old_request_index: int | None = None, sampled_prefix: bool = False,
    ) -> None:
        plan_start = time.monotonic_ns()
        old = self.trajectory
        elapsed = self.trajectory_elapsed
        if old is None or elapsed >= old.duration:
            anchor = self.prev_cmd if old is None else old.sample(old.duration)
            velocity = acceleration = np.zeros(ACTION_DIM)
            intervals = None
        else:
            anchor = old.sample(elapsed)
            velocity, acceleration = reference_derivatives(old, elapsed)
            if sampled_prefix:
                # The request was already resampled on the policy clock. Reusing
                # the old knot intervals here would apply its retiming twice.
                intervals = np.full(len(actions) - start, 1.0 / self.policy_hz)
            else:
                assert old_request_index is not None
                intervals = remaining_intervals(old, elapsed, old_request_index, self.horizon, self.policy_hz)
            if self.args.rtc_faster_overlap and not sampled_prefix:
                overlap_end = len(old.actions) - consumed_actions(old, elapsed)
                free_overlap = intervals[locked_steps:overlap_end]
                # Preserve short residual intervals and the committed old reference.
                free_overlap[:] = np.maximum(free_overlap * 0.90, np.minimum(free_overlap, 1 / self.policy_hz))
        opening_idx = None
        if self.place is not None and self.place.waiting_release:
            opening_idx = self._preserve_opening(actions, start + locked_steps)
        suffix = actions[start:].copy() if self.adaptive else actions[start:]
        if self.args.rtc_smooth_waypoints:
            free = suffix[locked_steps:]
            if len(free) >= 3:
                arms = free[:, ARM_INDICES]
                if self.adaptive:
                    # A symmetric five-point filter avoids phase delay. Never alter grippers or endpoints.
                    smooth_cap = float(self.args.rtc_c2_smooth_max_rad)
                    if smooth_cap > 0.0:
                        p = np.pad(arms, ((1, 1), (0, 0)), mode="edge")
                        smooth = (p[:-4] + 4*p[1:-3] + 6*p[2:-2] + 4*p[3:-1] + p[4:]) / 16
                        change = np.clip(smooth - arms[1:-1], -smooth_cap, smooth_cap)
                    else:
                        change = np.zeros_like(arms[1:-1])
                else:
                    incoming = arms[1:-1] - arms[:-2]
                    outgoing = arms[2:] - arms[1:-1]
                    small_turn = (incoming * outgoing < 0) & (
                        np.maximum(np.abs(incoming), np.abs(outgoing)) <= math.radians(0.5)
                    )
                    change = np.where(small_turn, (outgoing - incoming) * 0.25, 0.0)
                # Float32 smoothing can move a constant waypoint one ULP past a joint limit.
                free[1:-1, ARM_INDICES] = np.clip(
                    arms[1:-1] + change, self.low[list(ARM_INDICES)], self.high[list(ARM_INDICES)]
                )
        limits = {
            "policy_hz": self.policy_hz,
            "velocity": min(1.35, self.args.max_joint_step_rad * self.policy_hz),
            "acceleration": float(self.args.rtc_c2_acceleration),
            "gripper_speed": float(self.args.rtc_c2_gripper_speed),
            "gripper_acceleration": self.args.rtc_c2_gripper_acceleration,
            "retime_relaxation": self.args.rtc_retime_relaxation,
            "bounds": _effective_continuation_bounds(self.low, self.high, anchor),
        }
        if self.place is not None and self.place.stage == "descend":
            limits["acceleration"] = min(limits["acceleration"], min(self.place.limits.acceleration))
            limits["velocity"] = min(limits["velocity"], .45)
            limits["retime_relaxation"] = 1.0
        if old is not None and intervals is not None and locked_steps:
            trajectory = CommittedContinuation(old, elapsed, suffix, locked_steps, intervals, **limits)
        else:
            trajectory = Continuation(
                anchor, velocity, suffix, initial_acceleration=acceleration, intervals=intervals, **limits,
            )
        self.trajectory = trajectory
        self.opening_idx = opening_idx
        self.plan_ms = (time.monotonic_ns() - plan_start) / 1e6
        self.trajectory_offset = start
        self.trajectory_elapsed = 0.0

    def _execution_prefix(self, tick: int, room: int) -> ExecutionPrefix:
        """Preview exactly the commands this runner would issue without a new reply or hold."""
        assert self.history is not None and self.active_actions is not None and self.prev_cmd is not None
        if self.trajectory is None:
            source = self.active_actions[self.cursor:]
            commands = np.empty_like(source)
            prev = self.prev_cmd
            for index, target in enumerate(source):
                prev = _apply_safety_filter(
                    target, prev, tick + index, self.args.ramp_steps, self.args.max_joint_step_rad, self.gripper_max_m,
                )
                commands[index] = prev
        else:
            plan = self.trajectory
            elapsed = self.trajectory_elapsed
            # Dispatch is gated on having passed the committed part. Sample
            # the same polynomial as step(), including the current tick.
            if isinstance(plan, CommittedContinuation):
                elapsed -= plan.locked_duration
                plan = plan.tail
            if elapsed < -1e-9:
                raise RuntimeError("Cannot forecast while still executing a committed prefix")
            times = elapsed + np.arange(self.horizon - self.cursor) / self.policy_hz
            source = plan.reference_spline(np.clip(times, 0.0, plan.duration)).astype(np.float32)
            # The bounded C2 velocity already implies the per-tick step limit.
            commands = source
        commands = np.clip(commands, self.low, self.high).astype(np.float32)
        return self.history.forecast(source, commands, room, self.low, self.high)

    def _record_chunk(
        self,
        *,
        tick: int,
        res: dict[str, Any],
        mode: str,
        chunk_s: int,
        chunk_delay: int,
        encode_ms: float,
        rtt_ms: float,
        raw_target: np.ndarray,
        prev_raw_target: np.ndarray | None,
        prefix_lock_err: float | None = None,
        roundtrip_passed: bool | None = None,
        chunk_hard_lock: bool | None = None,
        actual_r: int | None = None,
        overlap_err_deg: float | None = None,
        resumed_from_hold: bool = False,
        weight_end: int | None = None,
        alignment: dict[str, Any] | None = None,
    ) -> None:
        boundary_step_deg = None if prev_raw_target is None else _max_arm_delta(raw_target, prev_raw_target)[0]
        infer_ms = float(res.get("server_timing", {}).get("infer_ms", 0.0))
        d_hat = chunk_delay if self.adaptive else int(self.budget.estimate)
        buffer_steps = max(0, (self.horizon - chunk_s) - chunk_delay) if mode == "rtc_v3" else None
        release_info = {}
        if self.place is not None:
            # Keep both sides of the client constraints and prefix splice.
            # The per-tick raw_target is already a sampled C2 reference.
            release_info.update(policy_actions=res["actions"].tolist(),
                                controller_actions=self.active_actions.tolist(),
                                waiting_release=self.place.waiting_release,
                                protected_open_idx=self.opening_idx)
            if self.opening_idx is not None:
                self.print_line(f"[water tick={tick}] Preserving predicted cup opening "
                                f"at node {self.opening_idx} until release feedback.")
        if self.start_watch is not None and self.start_watch.active:
            release_info["startup_actions"] = res["actions"].tolist()
            release_info["startup_dispatch_min"] = max(self.s_min, self.start_dispatch_at)
        if self.release_width_m is not None:
            # cmd and raw_target are both downstream of the trajectory planner.
            # Preserve the original left-gripper proposal for conflict analysis.
            release_info["predicted_left_m"] = res["actions"][:, 6].tolist()
        self.run_log.event(
            "chunk",
            flush=True,
            tick=tick,
            chunk_id=self.chunk_id,
            mode=mode,
            s=chunk_s,
            d=chunk_delay,
            d_hat=d_hat,
            buffer_steps=buffer_steps,
            enc_ms=encode_ms,
            rtt_ms=rtt_ms,
            infer_ms=infer_ms,
            prefix_lock_err=prefix_lock_err,
            roundtrip_passed=roundtrip_passed,
            hard_prefix_lock=chunk_hard_lock,
            actual_r=actual_r,
            overlap_err_deg=overlap_err_deg,
            resumed_from_hold=resumed_from_hold,
            weight_end=weight_end,
            trajectory_scale=None if self.trajectory is None else self.trajectory.scale,
            plan_ms=self.plan_ms if self.trajectory is not None else None,
            boundary_step_deg=boundary_step_deg,
            **release_info,
            **(alignment or {}),
        )
        mode_label = {"cold_start": "cold-start ready", "recovery_cold_start": "recovery cold-start"}.get(mode, mode)
        timing = (
            f"s={chunk_s} d={chunk_delay} d_hat={d_hat} "
            f"enc={encode_ms:.1f}ms rtt={rtt_ms:.1f}ms infer={infer_ms:.1f}ms"
        )
        buf_str = "" if buffer_steps is None else f" buf={buffer_steps}"
        boundary = "n/a" if boundary_step_deg is None else f"{boundary_step_deg:.2f}deg"
        overlap_str = "" if overlap_err_deg is None else f" overlap_err={overlap_err_deg:.2f}deg"
        alignment_label = "" if actual_r is None else f" actual_r={actual_r}"
        if alignment and "arm_lead_ticks" in alignment:
            alignment_label += f" arm_lead={alignment['arm_lead_ticks']} first_free={alignment['first_free_idx']}"
        elif alignment:
            alignment_label += (f" first_free={alignment['first_free_idx']}"
                                f" handoff={alignment['first_free_overlap_deg']:.2f}deg")
        trajectory_status = "" if self.trajectory is None else f" scale={self.trajectory.scale:.3f}"
        if resumed_from_hold:
            trajectory_status += " resumed_from_hold=True"
        rtc_checks = "" if prefix_lock_err is None else f" prefix_err={prefix_lock_err:.2e} roundtrip={roundtrip_passed}"
        self.print_line(
            f"[chunk {self.chunk_id}] {mode_label} {timing}{buf_str}"
            f"{rtc_checks}{alignment_label}{overlap_str} boundary_step={boundary}{trajectory_status}"
        )

    def _reject_rtc_reply(
        self, tick: int, reason: str, pending_chunk: PendingChunk, *, used: int | None = None,
        handoff: dict[str, Any] | None = None, policy_actions: np.ndarray | None = None,
    ) -> None:
        if (self.check_c2_handoff and self.cursor < self.horizon
                and self.overlap_retries < min(2, self.args.max_recovery_attempts)):
            # A cached image acquired before the rejection cannot trigger a retry.
            self.retry_after_us = time.time_ns() // 1000
        self.run_log.event(
            "rtc_rejected",
            flush=True,
            tick=tick,
            chunk_id=self.chunk_id,
            s=pending_chunk.dispatch_s,
            d=pending_chunk.delay,
            d_hat=pending_chunk.delay if self.adaptive else int(self.budget.estimate),
            used=used,
            reason=reason,
            retry_after_us=self.retry_after_us,
            policy_actions=policy_actions.tolist() if self.place is not None and policy_actions is not None else None,
            **(handoff or {}),
        )
        self.print_line(f"[chunk {self.chunk_id}] RTC reply rejected ({reason}); keeping old trajectory")
        if pending_chunk.execution_prefix and pending_chunk.execution_prefix.interrupted:
            # Even a stale reply may have crossed a tracking hold. Reacquire
            # an observation once tracking resumes, without waiting for H.
            self.chunk_dispatched = False
        self.pending = None

    def _c2_handoff(self, pending: PendingChunk, actions: np.ndarray, used: int) -> dict[str, Any]:
        """Compare the unmodified proposal with the old reference at the actual seam."""
        first = max(pending.delay, used)
        old = pending.old_suffix
        if first >= len(old) or first >= len(actions):
            raise ValueError(f"first_free_outside_overlap (first={first}, overlap={len(old)})")
        plan = self.trajectory
        locked = first - used
        # With no locked nodes the old reference can be partway through a
        # knot. Otherwise sample the exact boundary used by CommittedContinuation.
        boundary = (plan.times[self.cursor - self.trajectory_offset + locked]
                    if locked else self.trajectory_elapsed)
        anchor = plan.sample(boundary)
        diff, joint = _max_arm_delta(actions[first], old[first])
        step, step_joint = _max_arm_delta(actions[first], anchor)
        outgoing = (actions[first] - anchor)[list(ARM_INDICES)]
        expected = (old[first] - anchor)[list(ARM_INDICES)]
        reverse = np.where(outgoing * expected < 0, np.abs(outgoing), 0.)
        return dict(first_free_idx=first, first_free_overlap_deg=diff, first_free_joint=joint,
                    handoff_step_deg=step, handoff_joint=step_joint,
                    handoff_reverse_deg=float(np.rad2deg(reverse.max())))

    def _poll_pending(self, tick: int) -> tuple[dict[str, Any] | None, dict[str, Any]]:
        if self.pending is None or not self.pending.task.done():
            return None, {}
        pending_chunk = self.pending
        res, encode_ms, rtt_ms = pending_chunk.task.result()
        if self.adaptive:
            elapsed = time.monotonic() - pending_chunk.sent_at
            if elapsed > 0.85:
                if pending_chunk.mode == "rtc_v3":
                    self._reject_rtc_reply(tick, f"stale_reply ({elapsed:.3f}s)", pending_chunk)
                    return None, {}
                raise RuntimeError(f"Adaptive RTC reply too old ({elapsed:.3f}s)")
            if pending_chunk.mode == "rtc_v3":
                self.wall_delays.append(elapsed)

        if pending_chunk.mode in ("recovery_cold_start", "water_release_replan", "water_start_replan",
                                  "water_xy_replan", "water_place_replan", "water_place_retry_replan"):
            actions = self._clip_chunk(res["actions"])
            if self.water_replan is not None:
                # No committed pre-intervention motion may cross this barrier.
                self.trajectory = None
                self.water_replan = None
                self.replan_after_us = None
            if self.use_c2:
                self._install_trajectory(actions, 0)
            self.direct_first_free = 0
            self.active_actions = actions
            max_legal_d = self.horizon - self.s_min
            old_estimate = self.budget.estimate
            # The cursor stops at H, so an exhausted request can saturate Q at H - s_min.
            if old_estimate >= max_legal_d:
                recovered_nominal = initial_delay_from_warmup([(encode_ms + rtt_ms) / 1000.0], self.policy_hz)
                new_seed = min(recovered_nominal, max_legal_d)
                self.budget = LatencyBudget(new_seed, size=int(self.args.delay_window))
                self.print_line(
                    f"Reset over-window LatencyBudget ({old_estimate} -> {new_seed}) after cold-start recovery"
                )
            self.cursor = 0
            self.chunk_id += 1
            self.chunk_dispatched = False
            self.retry_after_us = None
            self.overlap_retries = 0
            self.hold_started_tick = None
            self.pending = None
            return res, {
                "mode": pending_chunk.mode,
                "chunk_s": 0,
                "chunk_delay": 0,
                "encode_ms": encode_ms,
                "rtt_ms": rtt_ms,
            }

        prefix = pending_chunk.execution_prefix
        hard_lock, prefix_lock_err = _verify_rtc_reply(
            res,
            expected_delay=pending_chunk.delay,
            expected_s=pending_chunk.dispatch_s,
            previous_suffix=pending_chunk.old_suffix,
            actions=res["actions"],
            hard_required=self.require_hard_lock or (prefix is not None and self.args.training_rtc),
            fallback_hard_lock=self.hard_prefix_lock,
        )
        new_actions = self._clip_chunk(res["actions"])
        # Aligned requests are indexed in real control periods, not in the
        # nonuniform knot count of the old C2 spline.
        used = tick - pending_chunk.dispatch_tick if prefix else self.cursor - pending_chunk.dispatch_s
        if prefix and prefix.interrupted:
            self._reject_rtc_reply(tick, "prefix_interrupted_by_hold", pending_chunk, used=used)
            return None, {}
        self.budget.observe(used)
        lead = prefix.lead if prefix else 0
        if getattr(self.args, "training_rtc", False) and used + lead > pending_chunk.delay:
            self._reject_rtc_reply(tick, "trained_prefix_expired", pending_chunk, used=used)
            return None, {}

        exhausted = used >= len(pending_chunk.old_suffix)
        if (exhausted and (self.check_c2_handoff or not self.use_c2 or used >= len(new_actions))) or (
            prefix and used + lead + int(self.use_c2) >= len(pending_chunk.old_suffix)
        ):
            self._reject_rtc_reply(
                tick,
                f"overlap_exhausted (used={used}, overlap={len(pending_chunk.old_suffix)})",
                pending_chunk,
                used=used,
            )
            return None, {}

        alignment = None
        control_delay = pending_chunk.delay - lead
        try:
            overlap_err_rad = check_compatibility(
                new_actions,
                pending_chunk.old_suffix,
                used,
                float(self.args.max_overlap_error_rad),
                ARM_INDICES,
            )
            if prefix:
                # Check the actual handoff, too. A perfect hard-prefix check
                # says nothing about the first *unlocked* prediction.
                start = used + int(self.use_c2)  # current C2 sample is the old anchor
                first = max(start, control_delay)
                free_error = check_compatibility(
                    new_actions, prefix.wire, first + lead, self.args.max_overlap_error_rad, ARM_INDICES,
                )
                alignment = {
                    "arm_lead_ticks": lead, "control_delay": control_delay, "first_free_idx": first,
                    "first_free_overlap_deg": None if free_error is None else float(np.rad2deg(free_error)),
                    "old_knots_used": self.cursor - pending_chunk.dispatch_s,
                }
                if self.history.sent is not None:
                    for name, ref in (("prefix", prefix.wire[used]),
                                      ("unadjusted", self.active_actions[pending_chunk.dispatch_s + used])):
                        diff = ref[list(ARM_INDICES)] - self.history.sent
                        alignment[f"{name}_sent_err_deg"] = float(np.rad2deg(np.max(np.abs(diff))))
                new_actions = prefix.to_controller(new_actions, pending_chunk.delay)
                if self.use_c2:
                    self._install_trajectory(
                        new_actions, start, locked_steps=first - start, sampled_prefix=True,
                    )
            elif self.use_c2:
                locked_steps = max(0, pending_chunk.delay - used)
                if self.check_c2_handoff:
                    alignment = self._c2_handoff(pending_chunk, new_actions, used)
                    alignment["reply_overlap_deg"] = math.degrees(overlap_err_rad)
                    limit = math.degrees(self.args.max_overlap_error_rad)
                    if alignment["first_free_overlap_deg"] > limit:
                        raise ValueError(
                            f"first_free_overlap {alignment['first_free_joint']} "
                            f"{alignment['first_free_overlap_deg']:.2f}deg exceeds {limit:.2f}deg"
                        )
                    if alignment["handoff_step_deg"] > limit:
                        raise ValueError(
                            f"handoff_step {alignment['handoff_joint']} "
                            f"{alignment['handoff_step_deg']:.2f}deg exceeds {limit:.2f}deg"
                        )
                if locked_steps:
                    new_actions[used : used + locked_steps] = pending_chunk.old_suffix[used : used + locked_steps]
                self._install_trajectory(
                    new_actions, used,
                    locked_steps=locked_steps,
                    old_request_index=pending_chunk.dispatch_s - self.trajectory_offset,
                )
        except ValueError as exc:
            self._reject_rtc_reply(tick, str(exc), pending_chunk, used=used, handoff=alignment,
                                   policy_actions=res["actions"])
            return None, {}

        self.active_actions = new_actions
        self.cursor = self.trajectory_offset if self.use_c2 and prefix else used
        if not self.use_c2:
            # A trained reply can arrive before the end of its committed prefix.
            # Always index from the actual progress, even for an early reply.
            self.direct_first_free = max(used, control_delay) if hard_lock or prefix else used
        self.chunk_id += 1
        self.chunk_dispatched = False
        self.retry_after_us = None
        self.overlap_retries = 0
        self.recovery_attempts = 0
        self.hold_started_tick = None
        self.pending = None
        rtc_status = res.get("rtc_status", {})
        return res, {
            "mode": "rtc_v3",
            "chunk_s": pending_chunk.dispatch_s,
            "chunk_delay": pending_chunk.delay,
            "encode_ms": encode_ms,
            "rtt_ms": rtt_ms,
            "prefix_lock_err": prefix_lock_err,
            "roundtrip_passed": rtc_status.get("roundtrip_passed"),
            "chunk_hard_lock": hard_lock,
            "actual_r": used,
            "overlap_err_deg": None if overlap_err_rad is None else float(np.rad2deg(overlap_err_rad)),
            "resumed_from_hold": exhausted,
            "weight_end": rtc_status.get("weight_end"),
            "alignment": alignment,
        }

    def _maybe_dispatch_next(
        self, tick: int, obs: dict[str, Any], endpoint_hold: bool, *, oldest_us: int | None = None,
    ) -> None:
        if self.pending is not None:
            return
        if self.opening_idx is not None:
            # Both arms and the bottle side are stationary. Let the predicted
            # opening reach the gripper, even if it is late in the 50 rows.
            # Feedback, pose checks and the original deadline still run.
            return
        now = time.monotonic()
        if self.adaptive and self.lag_holding:
            return
        if endpoint_hold:
            self.retry_after_us = None
            if self.hold_started_tick is None:
                self.hold_started_tick = tick
                return
            if self.recovery_attempts >= int(self.args.max_recovery_attempts):
                raise RuntimeError(
                    f"Reached endpoint HOLD after {self.recovery_attempts} cold-start recoveries "
                    f"(limit={self.args.max_recovery_attempts}); aborting cleanly."
                )
            self.recovery_attempts += 1
            self.chunk_dispatched = True
            if self.adaptive:
                self.run_log.event("rtc_dispatch", tick=tick, chunk_id=self.chunk_id, reason="recovery", s=0, d=0)
            self._dispatch_unguided(tick, obs, now, mode="recovery_cold_start", dispatch_s=self.horizon)
            self.print_line(
                f"[chunk {self.chunk_id}] endpoint HOLD -> dispatching cold-start recovery "
                f"({self.recovery_attempts}/{self.args.max_recovery_attempts})"
            )
            return

        retrying = self.retry_after_us is not None
        if retrying:
            if oldest_us is None or oldest_us <= self.retry_after_us:
                return
        elif self.chunk_dispatched:
            return
        if self.adaptive:
            # Never drop below s_min (early elapsed dispatch collapsed s to 2..5 on
            # slow stretches, starving Soft RTC of free tail steps), and give the
            # free suffix at least one node past any locked prefix.
            first_free = (self.trajectory_offset + getattr(self.trajectory, "locked_steps", 0)
                          if self.use_c2 else self.direct_first_free)
            if self.cursor <= first_free or self.cursor < max(self.s_min, self.start_dispatch_at):
                return
        elif self.cursor < self.s_min:
            return
        overlap = self.horizon - self.cursor
        d_hat = int(self.budget.estimate)
        prefix = None
        if self.adaptive:
            # Combine rolling LatencyBudget with a ceiling (+1) wall-latency projection:
            # - Ceiling (+1) covers the in-progress interval at arrival so Soft RTC
            #   hands off via CommittedContinuation instead of snapping mid-interval.
            # - Retaining LatencyBudget (capped at max(s_min, d_proj + 3)) prevents d
            #   from collapsing to 1..2 on slow stretches (which postpones gripper
            #   release indefinitely), while bounding single-request RTT outliers.
            latency = (float(np.percentile(self.wall_delays, 90)) if self.wall_delays
                       else self.d_init / self.policy_hz)
            if self.use_c2 and self.history is None:
                future = self.trajectory_elapsed + latency + self.args.delay_margin_ticks / self.policy_hz
                projected = consumed_actions(self.trajectory, future) + self.trajectory_offset - self.cursor
            else:
                # Direct execution and sampled prefixes both use the 30 Hz clock.
                projected = math.floor(latency * self.policy_hz + 1e-9) + self.args.delay_margin_ticks
            d_proj = max(1, projected + 1)
            if retrying and d_proj >= overlap:
                # No shared free node at the estimated arrival time. Leave
                # the existing endpoint HOLD and bounded cold recovery intact.
                return
            d_budget = min(int(self.budget.estimate), max(self.s_min, d_proj + 3))
            max_d = max(0, overlap - 1) if overlap > 1 else overlap
            d_hat = min(max_d, max(d_proj, d_budget))
            if getattr(self.args, "training_rtc", False):
                d_hat = min(d_hat, TRAINED_MAX_DELAY)
                max_d = min(max_d, TRAINED_MAX_DELAY)
            extra = {}
            if retrying:
                self.overlap_retries += 1
                extra.update(retry=self.overlap_retries, after_us=self.retry_after_us, oldest_us=oldest_us)
                self.retry_after_us = None
            if self.place is not None or self.start_watch is not None:
                # The rolling maximum can refer to a much faster part of the
                # trajectory. Keep a one-knot margin above the projection and
                # avoid shortening a gripper transition already under way.
                cap = max(4, d_proj + 1)
                window = self.active_actions[self.cursor:self.cursor + d_hat + 1, GRIPPER_INDICES]
                grippers = np.vstack((self.prev_cmd[list(GRIPPER_INDICES)], window))
                moving = bool(np.ptp(grippers, axis=0).max() > .005)
                extra.update(d_uncapped=d_hat, d_cap=cap, gripper_transition=moving)
                if not moving:
                    d_hat = min(d_hat, cap)
            if self.history is not None:
                prefix = self._execution_prefix(tick, max_d - d_hat)
                extra = {
                    "arm_lead_ticks": prefix.lead, "control_delay": d_hat,
                    "device_prefix": prefix.wire[:d_hat + prefix.lead].tolist(),
                }
                d_hat += prefix.lead
            self.run_log.event(
                "rtc_dispatch", tick=tick, chunk_id=self.chunk_id,
                reason="overlap_retry" if retrying else "steps", s=self.cursor, d=d_hat,
                d_proj=d_proj, d_budget=d_budget, latency_ms=latency * 1000, **extra,
            )
        self.last_request = now
        d_req = max(0, min(d_hat, overlap))
        previous_suffix = prefix.wire if prefix else np.ascontiguousarray(self.active_actions[self.cursor :], dtype=np.float32)
        wire_input = _snapshot_wire_input(obs)
        wire_input["rtc"] = {
            "protocol_version": 3,
            "previous_actions": previous_suffix,
            "inference_delay": d_req,
            "execution_horizon": self.cursor,
            "max_guidance_weight": float(self.args.max_guidance_weight),
        }
        self.chunk_dispatched = True
        self.pending = PendingChunk(
            task=asyncio.create_task(self.infer_chunk(wire_input)),
            mode="rtc_v3",
            sent_at=now,
            dispatch_tick=tick,
            dispatch_s=self.cursor,
            delay=d_req,
            old_suffix=previous_suffix,
            execution_prefix=prefix,
        )

    async def step(
        self, tick: int, state: np.ndarray, obs: dict[str, Any], *, oldest_us: int | None = None,
        sent_arms: np.ndarray | None = None,
    ) -> tuple[np.ndarray, np.ndarray, int, int, str | None]:
        if self.history is not None:
            if self.execute and (sent_arms is None or sent_arms.shape != (12,) or not np.isfinite(sent_arms).all()):
                raise RuntimeError("Aligned live RTC requires fresh sent targets for both arms")
            self.history.observe(sent_arms)
        if self.prev_cmd is None:
            self.prev_cmd = state.copy()
        if (self.use_c2 or self.adaptive) and self.active_actions is None:
            # The first reference may come from the initial snapshot or from
            # startup opening. Keep the observation and raw log unmodified.
            widths = self._startup_widths(state)
            measured = state[list(GRIPPER_INDICES)]
            if not np.array_equal(measured, widths):
                self.print_line(
                    f"WARNING: {self.args.rtc_trajectory.upper()} startup grippers (left/right mm): measured={np.round(measured * 1000, 2)}, "
                    f"reference={np.round(widths * 1000, 2)}"
                )
                self.run_log.event("gripper_anchor_clipped", tick=tick, measured_m=measured.tolist(),
                                   reference_m=widths.tolist())
            self.prev_cmd[list(GRIPPER_INDICES)] = widths
        if self.adaptive and self.execute and (oldest_us is None or not np.isfinite(state).all()):
            raise RuntimeError("Adaptive RTC requires timestamped, finite feedback")
        check_lag = self.execute and self.args.tracking_lag_hold_rad > 0
        limit_deg = math.degrees(self.args.tracking_lag_hold_rad)
        lag_deg = _max_arm_delta(self.prev_cmd, state)[0] if check_lag else 0.0
        lagging = check_lag and lag_deg > limit_deg * (0.8 if self.lag_holding else 1.0)
        if self.place is not None and self.place.stage == "align":
            self._discard_old_reply()
            self.lag_holding = lagging
            cmd = self.place.advance(lagging)
            if np.max(np.abs((cmd - self.prev_cmd)[list(ARM_INDICES)])) > self.args.max_joint_step_rad + 1e-7:
                raise RuntimeError("Water placement: correction would exceed joint step limit")
            self.prev_cmd = cmd
            self.prev_raw_target = cmd.copy()
            return cmd.copy(), cmd, self.chunk_id, min(self.cursor, self.horizon - 1), "water_xy_move"
        if self.water_replan is not None:
            self.lag_holding = lagging
            if self._wait_for_water_replan(tick, state, obs, oldest_us):
                # Do not sample, advance, or dispatch from the old chunk, even
                # on the exact tick the opening is first confirmed.
                self.prev_raw_target = self.prev_cmd.copy()
                if self.history is not None:
                    self.history.record(self.prev_cmd)
                return (self.prev_raw_target, self.prev_cmd.copy(), self.chunk_id,
                        min(self.cursor, self.horizon - 1), f"{self.water_replan}_hold")
        prev_raw_target = self.prev_raw_target
        chunk_res: dict[str, Any] | None = None
        chunk_info: dict[str, Any] = {}

        if self.active_actions is None:
            self.last_request = time.monotonic()
            res, encode_ms, rtt_ms = await self.infer_chunk(_snapshot_wire_input(obs))
            if self.adaptive:
                if time.monotonic() - self.last_request > 1.2:
                    raise RuntimeError("Adaptive RTC initial reply too old")
                self.last_request = time.monotonic()
            actions = self._clip_chunk(res["actions"])
            if self.use_c2:
                self._install_trajectory(actions, 0)
            self.active_actions = actions
            self.cursor = 0
            self.chunk_id = 0
            chunk_res = res
            chunk_info = {
                "mode": "cold_start",
                "chunk_s": 0,
                "chunk_delay": 0,
                "encode_ms": encode_ms,
                "rtt_ms": rtt_ms,
            }
        else:
            # A hold can begin on the exact tick that the inference finishes.
            # Reject that forecast before replacing the still-valid old plan.
            if check_lag and lag_deg > limit_deg and self.pending and self.pending.execution_prefix:
                self.pending.execution_prefix.interrupted = True
            chunk_res, chunk_info = self._poll_pending(tick)

        endpoint_hold = self.cursor >= self.horizon
        self.lag_holding = lagging and not endpoint_hold

        if chunk_res is not None:
            self.start_dispatch_at = 0
            if (self.start_watch is not None and self.start_watch.active
                    and np.max(np.abs(state[list(ARM_INDICES)])) <= math.radians(15)
                    and chunk_info["mode"] in ("cold_start", "water_start_replan")):
                self.start_dispatch_at = self.start_watch.dispatch_min(self.active_actions, self.d_init)
        self._maybe_dispatch_next(tick, obs, endpoint_hold, oldest_us=oldest_us)

        read_idx = min(self.cursor, self.horizon - 1)
        raw_target = (
            self.active_actions[read_idx].copy()
            if self.trajectory is None
            else self.trajectory.sample(self.trajectory_elapsed).astype(np.float32)
        )
        if chunk_res is not None:
            self._record_chunk(
                tick=tick,
                res=chunk_res,
                raw_target=raw_target,
                prev_raw_target=prev_raw_target,
                **chunk_info,
            )

        if self.lag_holding:
            cmd = self.prev_cmd.copy()
            cmd[list(GRIPPER_INDICES)] = np.clip(cmd[list(GRIPPER_INDICES)], GRIPPER_MIN_M, self.gripper_max_m)
        else:
            filtered = _apply_safety_filter(
                raw_target=raw_target,
                prev_cmd=self.prev_cmd,
                tick_idx=tick,
                ramp_steps=0 if self.use_c2 else int(self.args.ramp_steps),
                max_joint_step_rad=float(self.args.max_joint_step_rad),
                gripper_max_m=self.gripper_max_m,
            )
            if tick < int(self.args.ramp_steps):
                bound_low, bound_high = _effective_continuation_bounds(self.low, self.high, state)
            else:
                bound_low, bound_high = self.low, self.high
            cmd = np.clip(filtered, bound_low, bound_high).astype(np.float32)

        if self.place is not None:
            self.place.check_command(cmd)

        if not endpoint_hold and not self.lag_holding:
            if self.trajectory is None:
                self.cursor += 1
            else:
                self.trajectory_elapsed = min(self.trajectory.duration, self.trajectory_elapsed + 1 / self.policy_hz)
                self.cursor = self.trajectory_offset + consumed_actions(self.trajectory, self.trajectory_elapsed)

        self.prev_cmd = cmd
        self.prev_raw_target = raw_target
        if self.history is not None:
            self.history.record(cmd)
        hold_reason = "endpoint_hold" if endpoint_hold else ("lag_hold" if self.lag_holding else None)
        return raw_target, cmd, self.chunk_id, read_idx, hold_reason

    async def close(self) -> None:
        if self.pending is not None:
            self.pending.task.cancel()
            await asyncio.gather(self.pending.task, return_exceptions=True)


class _SyncInferenceTimeout(TimeoutError):
    """Only inference is eligible for retry, never a motor-following timeout."""


async def _reconnect_sync_policy(client: OpenPIRTCWebSocketClient, args: argparse.Namespace, horizon: int) -> None:
    # Replies have no request ID. Never read a late reply on the retry connection.
    async def reconnect():
        await client.close()
        return await client.connect()

    try:
        meta = await asyncio.wait_for(reconnect(), timeout=args.infer_timeout)
    except asyncio.TimeoutError as exc:
        raise TimeoutError("Sync retry timed out reconnecting to the policy server") from exc
    _check_task_profile(args, meta, _get_rtc_metadata(meta, no_rtc=True))
    _resolve_server_horizon(meta, horizon, no_rtc=True)


class _SyncRunner:
    """Unguided inference at rest, with feedback-paced execution of each raw row."""

    def __init__(
        self, args: argparse.Namespace, *, horizon: int, execute_steps: int,
        infer_chunk: Callable[[dict[str, Any]], Any], run_log: LiveRunLog,
        print_line: Callable[[str], None],
    ) -> None:
        self.args = args
        self.horizon = horizon
        self.execute_steps = execute_steps
        self.infer_chunk = infer_chunk
        self.run_log = run_log
        self.print_line = print_line
        self.active_chunk: ChunkBuffer | None = None
        self.cursor = 0
        self.prev_cmd: np.ndarray | None = None
        self.prev_state: np.ndarray | None = None
        self.prev_time: float | None = None
        self.wait_started: float | None = None
        self.settled_ticks = 0
        # A network interruption requires a tighter drift check than a normal segment end.
        self.settle_tolerance_rad = min(args.sync_tracking_tolerance_rad, SYNC_SETTLE_TOLERANCE_RAD)
        self.retry_drift_rad = min(args.sync_tracking_tolerance_rad, SYNC_RETRY_DRIFT_RAD)

    @staticmethod
    def _arm_error(a: np.ndarray, b: np.ndarray) -> float:
        return float(np.max(np.abs(a[list(ARM_INDICES)] - b[list(ARM_INDICES)])))

    def _check_timeout(self, now: float, phase: str, *, position_error: float, speed: float) -> None:
        if self.wait_started is not None and now - self.wait_started >= self.args.sync_follow_timeout:
            tolerance = self.settle_tolerance_rad if phase == "settling" else self.args.sync_tracking_tolerance_rad
            raise TimeoutError(
                f"Synchronous {phase} did not converge within {self.args.sync_follow_timeout:g}s "
                f"(chunk={self.active_chunk.chunk_id}, row={self.cursor}); stopping new targets "
                f"[error={position_error:.4f}/{tolerance:g} rad, speed={speed:.4f} rad/s, "
                f"settled={self.settled_ticks}/{self.args.sync_settle_ticks}]"
            )

    async def step(
        self, tick: int, state: np.ndarray, obs: dict[str, Any], *, retry: bool = False
    ) -> tuple[np.ndarray, np.ndarray, int, int | None, str | None] | None:
        now = time.monotonic()
        speed = 0.0
        if self.prev_state is not None and self.prev_time is not None:
            speed = self._arm_error(state, self.prev_state) / max(now - self.prev_time, 1e-6)
        self.prev_state, self.prev_time = state.copy(), now
        if self.prev_cmd is None:
            self.prev_cmd = state.copy()
        tolerance = self.args.sync_tracking_tolerance_rad

        if self.active_chunk is not None and self.cursor >= self.execute_steps:
            # Keep the final command fixed, including a grasping gripper's commanded width.
            # Chasing measured poses here would discard unexecuted motion and hide tracking lag.
            position_error = self._arm_error(state, self.prev_cmd)
            settled = not self.args.execute or (
                position_error <= self.settle_tolerance_rad
                and speed <= self.args.sync_settle_velocity_rad_s
            )
            if not settled or self.settled_ticks < self.args.sync_settle_ticks:
                self.settled_ticks = self.settled_ticks + 1 if settled else 0
                self._check_timeout(now, "settling", position_error=position_error, speed=speed)
                return self.prev_cmd.copy(), self.prev_cmd.copy(), self.active_chunk.chunk_id, None, "sync_hold"

        if self.active_chunk is None or self.cursor >= self.execute_steps:
            try:
                res, encode_ms, rtt_ms = await self.infer_chunk(_snapshot_wire_input(obs))
            except TimeoutError as exc:
                if not self.args.sync_retry or retry:
                    raise
                raise _SyncInferenceTimeout(str(exc)) from exc
            chunk_id = 0 if self.active_chunk is None else self.active_chunk.chunk_id + 1
            low, high = default_piper_bounds(gripper_max_m=self.args.gripper_max_m)
            actions = clip_policy_actions(res["actions"], low, high).astype(np.float32)
            boundary = None if self.active_chunk is None else _max_arm_delta(actions[0], self.prev_cmd)[0]
            self.active_chunk = ChunkBuffer(actions=actions, chunk_id=chunk_id, start_tick=tick)
            self.cursor = self.settled_ticks = 0
            now = time.monotonic()  # Inference latency is not a motor-following timeout.
            self.wait_started = now
            infer_ms = float(res.get("server_timing", {}).get("infer_ms", 0.0))
            self.run_log.event(
                "chunk", flush=True, tick=tick, chunk_id=chunk_id, mode="sync_chunk",
                settle_tolerance_rad=self.settle_tolerance_rad, retry_drift_rad=self.retry_drift_rad,
                s=self.execute_steps, d=0, enc_ms=encode_ms, rtt_ms=rtt_ms,
                infer_ms=infer_ms, boundary_step_deg=boundary,
            )
            self.print_line(
                f"[chunk {chunk_id}] sync_chunk s={self.execute_steps} d=0 "
                f"enc={encode_ms:.1f}ms rtt={rtt_ms:.1f}ms infer={infer_ms:.1f}ms"
            )
            if retry:
                # Recheck observations after the blocking request before consuming row zero.
                return None

        read_idx = self.cursor
        raw_target = self.active_chunk.actions[read_idx]
        if self.args.execute and self._arm_error(self.prev_cmd, state) > tolerance:
            cmd = self.prev_cmd.copy()
        else:
            cmd = _apply_safety_filter(
                raw_target, self.prev_cmd, tick, self.args.ramp_steps,
                self.args.max_joint_step_rad, self.args.gripper_max_m,
            )
        # Repeat a clipped/ramping row until it has actually been sent and followed.
        # Gripper feedback is excluded because contact prevents reaching a closed width.
        position_error = self._arm_error(state, raw_target)
        followed = not self.args.execute or position_error <= tolerance
        sent = self._arm_error(cmd, raw_target) <= 1e-6
        if sent and followed:
            self.cursor += 1
            self.wait_started = now
        else:
            self._check_timeout(now, "following", position_error=position_error, speed=speed)
        self.prev_cmd = cmd.copy()
        return raw_target, cmd, self.active_chunk.chunk_id, read_idx, (None if sent and followed else "sync_follow")

    async def close(self) -> None:
        pass


class _FallbackRunner:
    """Unguided asynchronous execution with arm-only transition blending."""

    def __init__(
        self,
        args: argparse.Namespace,
        *,
        horizon: int,
        execute_steps: int,
        infer_chunk: Callable[[dict[str, Any]], Any],
        run_log: LiveRunLog,
        print_line: Callable[[str], None],
    ) -> None:
        self.args = args
        self.horizon = int(horizon)
        self.execute_steps = int(execute_steps)
        self.inference_mode = _inference_mode(args)
        self.gripper_max_m = float(args.gripper_max_m)
        self.infer_chunk = infer_chunk
        self.run_log = run_log
        self.print_line = print_line

        self.active_chunk: ChunkBuffer | None = None
        self.pending: PendingChunk | None = None
        self.prev_cmd: np.ndarray | None = None
        self.prev_raw_target: np.ndarray | None = None

    async def step(
        self, tick: int, state: np.ndarray, obs: dict[str, Any]
    ) -> tuple[np.ndarray, np.ndarray, int, int | None, str | None]:
        if self.prev_cmd is None:
            self.prev_cmd = state.copy()

        chunk_mode = None
        actual_r = None
        pre_blend_cliff_deg = None
        chunk_s = 0
        res: dict[str, Any] | None = None
        encode_ms = 0.0
        rtt_ms = 0.0
        if self.active_chunk is None:
            res, encode_ms, rtt_ms = await self.infer_chunk(_snapshot_wire_input(obs))
            self.active_chunk = ChunkBuffer(actions=res["actions"], chunk_id=0, start_tick=tick)
            chunk_mode = "cold_start"
        elif self.pending is not None and self.pending.task.done():
            res, encode_ms, rtt_ms = self.pending.task.result()
            new_actions = res["actions"]
            chunk_mode = self.pending.mode
            chunk_s = self.pending.dispatch_s
            actual_r = tick - self.pending.dispatch_tick
            blend_steps = int(self.args.chunk_blend_steps)
            old_suffix = self.pending.old_suffix
            if chunk_mode == "async_blend" and actual_r < self.horizon:
                next_start_tick = self.pending.dispatch_tick
                blend_start = actual_r
                blend_steps = max(1, blend_steps)
                pre_blend_cliff_deg = _max_arm_delta(new_actions[blend_start], self.prev_raw_target)[0]
            else:
                next_start_tick = tick
                blend_start = 0
                if self.prev_raw_target is not None:
                    old_suffix = self.prev_raw_target[None, :]
                    pre_blend_cliff_deg = _max_arm_delta(new_actions[0], self.prev_raw_target)[0]
            self.active_chunk = ChunkBuffer(
                actions=_blend_chunk_arm_transition(new_actions, old_suffix, blend_start, blend_steps),
                chunk_id=self.active_chunk.chunk_id + 1,
                start_tick=next_start_tick,
            )
            self.pending = None

        local_idx = tick - self.active_chunk.start_tick
        read_idx = min(local_idx, self.horizon - 1)
        raw_target = self.active_chunk.actions[read_idx]

        if chunk_mode is not None and res is not None:
            boundary_step_deg = None if self.prev_raw_target is None else _max_arm_delta(raw_target, self.prev_raw_target)[0]
            infer_ms = float(res.get("server_timing", {}).get("infer_ms", 0.0))
            self.run_log.event(
                "chunk",
                flush=True,
                tick=tick,
                chunk_id=self.active_chunk.chunk_id,
                mode=chunk_mode,
                s=chunk_s,
                d=0,
                enc_ms=encode_ms,
                rtt_ms=rtt_ms,
                infer_ms=infer_ms,
                actual_r=actual_r,
                pre_blend_cliff_deg=pre_blend_cliff_deg,
                boundary_step_deg=boundary_step_deg,
            )
            mode_label = "cold-start ready" if chunk_mode == "cold_start" else chunk_mode
            timing = f"s={chunk_s} d=0 enc={encode_ms:.1f}ms rtt={rtt_ms:.1f}ms infer={infer_ms:.1f}ms"
            boundary = "n/a" if boundary_step_deg is None else f"{boundary_step_deg:.2f}deg"
            cliff = "n/a" if pre_blend_cliff_deg is None else f"{pre_blend_cliff_deg:.2f}"
            alignment = "" if actual_r is None else f" actual_r={actual_r} pre_blend_cliff_deg={cliff}"
            self.print_line(f"[chunk {self.active_chunk.chunk_id}] {mode_label} {timing}{alignment} boundary_step={boundary}")
        self.prev_raw_target = raw_target

        if not self.active_chunk.dispatched and self.pending is None and local_idx >= self.execute_steps:
            self.active_chunk.dispatched = True
            previous_suffix = np.ascontiguousarray(self.active_chunk.actions[local_idx:], dtype=np.float32)
            self.pending = PendingChunk(
                task=asyncio.create_task(self.infer_chunk(_snapshot_wire_input(obs))),
                mode=self.inference_mode,
                dispatch_tick=tick,
                dispatch_s=local_idx,
                delay=0,
                old_suffix=previous_suffix,
            )

        cmd = _apply_safety_filter(
            raw_target=raw_target,
            prev_cmd=self.prev_cmd,
            tick_idx=tick,
            ramp_steps=int(self.args.ramp_steps),
            max_joint_step_rad=float(self.args.max_joint_step_rad),
            gripper_max_m=self.gripper_max_m,
        )
        self.prev_cmd = cmd
        return raw_target, cmd, self.active_chunk.chunk_id, read_idx, None

    async def close(self) -> None:
        if self.pending is not None:
            self.pending.task.cancel()
            await asyncio.gather(self.pending.task, return_exceptions=True)


async def _run_live_client(args: argparse.Namespace, run_log: LiveRunLog, started_at: float) -> int:
    execute = bool(args.execute)
    water = WaterCycle() if args.water_cycle else None
    inference_mode = _inference_mode(args)
    gripper_max_m = float(args.gripper_max_m)
    if not (0.0 < gripper_max_m <= GRIPPER_MAX_M):
        raise ValueError(f"--gripper-max-m must be in (0.0, {GRIPPER_MAX_M}], got {gripper_max_m}")

    print_line = run_log.print
    _ensure_rollio_client_on_path()
    from rollio_policy_client import Client

    async with OpenPIRTCWebSocketClient(args.policy_url) as policy_client:
        meta = policy_client.metadata
        run_log.policy_meta = meta
        rtc_meta = _get_rtc_metadata(meta, inference_mode != "rtc_v3", require_hard_lock=args.require_hard_lock)
        _check_task_profile(args, meta, rtc_meta)
        hard_prefix_lock = _uses_hard_prefix_lock(rtc_meta, fallback=False)
        horizon = _resolve_server_horizon(meta, args.action_horizon, no_rtc=args.no_rtc)
        policy_client.action_horizon = horizon
        s = _resolve_execute_steps(args, horizon)

        print_line(
            f"Policy connected: step={meta.get('checkpoint_step')} exp={meta.get('exp_name')} "
            f"horizon={horizon} dim={meta.get('action_dim')} "
            f"prefix_mode={rtc_meta.get('prefix_conditioning', 'n/a')}"
        )
        if inference_mode == "rtc_v3":
            retiming = args.rtc_retime_relaxation if args.rtc_trajectory == "c2" else "off"
            custom_c2 = (
                args.rtc_c2_acceleration != 3.0
                or args.rtc_c2_gripper_speed != 0.25
                or args.rtc_c2_gripper_acceleration is not None
                or args.rtc_c2_smooth_max_rad != 0.005
            )
            c2_info = (
                f", accel={args.rtc_c2_acceleration:g}, gripper_speed={args.rtc_c2_gripper_speed:g}, "
                f"gripper_accel={args.rtc_c2_gripper_acceleration}, smooth_max_rad={args.rtc_c2_smooth_max_rad:g}"
                if args.rtc_trajectory == "c2" and custom_c2
                else ""
            )
            print_line(
                f"RTC trajectory: {args.rtc_trajectory} "
                f"(faster_overlap={args.rtc_faster_overlap}, smooth_waypoints={args.rtc_smooth_waypoints}, "
                f"adaptive={args.rtc_adaptive}, retime_relaxation={retiming}{c2_info})"
            )
        wire_encoding = _resolve_wire_image_encoding(args.image_encoding, rtc_meta, print_line)
        run_log.wire_encoding = wire_encoding
        run_log.image_backend = _log_wire_image_encoding(wire_encoding, args.jpeg_quality, print_line)

        async def infer_chunk(wire_input: dict[str, Any]) -> tuple[dict[str, Any], float, float]:
            return await _infer_wire_observation(
                policy_client, wire_input, wire_encoding, args.jpeg_quality, args.infer_timeout
            )

        if inference_mode == "rtc_v3":
            d_init, nominal_delay = await _calibrate_rtc_delay(
                args, infer_chunk, horizon, s, hard_prefix_lock, print_line
            )
            runner: _RtcV3Runner | _SyncRunner | _FallbackRunner = _RtcV3Runner(
                args,
                horizon=horizon,
                s_min=s,
                d_init=d_init,
                nominal_delay_steps=nominal_delay,
                hard_prefix_lock=hard_prefix_lock,
                infer_chunk=infer_chunk,
                run_log=run_log,
                print_line=print_line,
            )
        else:
            d_init, nominal_delay = (0, None)
            runner = (_SyncRunner if args.no_rtc else _FallbackRunner)(
                args,
                horizon=horizon,
                execute_steps=s,
                infer_chunk=infer_chunk,
                run_log=run_log,
                print_line=print_line,
            )

        if isinstance(runner, _SyncRunner):
            print_line(f"Sync tolerances: tracking={args.sync_tracking_tolerance_rad:g} rad "
                       f"settle={runner.settle_tolerance_rad:g} rad retry={runner.retry_drift_rad:g} rad")
        print_line(
            f"Connecting Rollio={args.rollio_url} Policy={args.policy_url} "
            f"mode={'EXECUTE (LIVE ROBOT)' if execute else 'DRY-RUN (NO ACTUATION)'} "
            f"inference={inference_mode} hz={args.action_hz} s={s} d_init={d_init} "
            f"max_guidance_weight={args.max_guidance_weight} max_ticks={args.max_ticks}"
        )
        sent_reader = None
        if args.rtc_align_prefix:
            if execute:
                sent_reader = SentArmTargets()
            source = "PiPER joint_position_target" if execute else "simulated command history (dry run)"
            print_line(f"RTC prefix: 30 Hz execution preview, arm delay from {source}, independent gripper timing")
        run_log.start(args, started_at)

        rollio_client = await Client.connect(
            transport="websocket",
            url=args.rollio_url,
            report_latency=False,
        )
        try:
            targets = _resolve_action_targets(rollio_client.action_targets)
            print_line(f"Rollio connected. Action channels: { {k: v.topic for k, v in targets.items()} }")

            last_rgb: dict[str, np.ndarray] = {}
            camera_ts_us: dict[str, int | None] = {}
            obs_ready = False
            opening_cmd: np.ndarray | None = None
            opening_ticks = 0
            retry_after_us = None
            retry_deadline = 0.0
            retry_loaded = False
            wait_started = time.monotonic()
            last_wait_log = 0.0

            async for snapshot in rollio_client.snapshot(hz=args.action_hz, decode_images=True):
                tick = run_log.ticks
                if not obs_ready:
                    for img_key, img_obs in snapshot.images.items():
                        decode_error = getattr(img_obs, "decode_error", None)
                        if decode_error:
                            raise RuntimeError(f"H.264 decode error for camera {img_key!r}: {decode_error}")
                    try:
                        state, obs = _extract_rollio_observation(snapshot, args.prompt, last_rgb, camera_ts_us)
                    except (KeyError, LookupError):
                        now = time.monotonic()
                        decoded_images = sorted(
                            key for key, img_obs in snapshot.images.items() if getattr(img_obs, "rgb_frame", None) is not None
                        )
                        if now - wait_started >= float(args.obs_ready_timeout):
                            raise TimeoutError(
                                f"Timed out after {args.obs_ready_timeout:.1f}s waiting for Rollio streams "
                                f"(robots={sorted(snapshot.robots)}, decoded_images={decoded_images})"
                            )
                        if now - last_wait_log >= 1.0:
                            print_line(
                                f"Waiting for all Rollio streams "
                                f"(robots={sorted(snapshot.robots)}, decoded_images={decoded_images})..."
                            )
                            last_wait_log = now
                        continue
                    obs_ready = True
                    print_line(
                        f"All Rollio streams ready (cameras={sorted(last_rgb)}, state_dim={state.shape[0]}) "
                        f"after {time.monotonic() - wait_started:.2f}s"
                    )
                    startup_widths = state[list(GRIPPER_INDICES)]
                    print_line(f"Startup gripper feedback (left/right mm): {np.round(startup_widths * 1000, 2)}")
                    if args.require_open_grippers and not np.isfinite(startup_widths).all():
                        raise RuntimeError("Invalid startup gripper feedback")
                    open_threshold = 0.90 if args.require_open_grippers else 0.85
                    if water:
                        print_line("Water cycle: waiting for both grippers >= 99 mm, stable feedback and new camera frames.")
                    elif np.any(startup_widths < open_threshold * gripper_max_m):
                        if not execute:
                            print_line("WARNING: At least one gripper is below 85% of maximum width. Dry-run sends no commands.")
                        elif args.open_grippers_on_start:
                            opening_cmd = state.copy()
                            opening_cmd[list(GRIPPER_INDICES)] = gripper_max_m
                            print_line(f"Opening both grippers to {gripper_max_m:.4f} m while holding the measured arm poses.")
                else:
                    state, obs = _extract_rollio_observation(snapshot, args.prompt, last_rgb, camera_ts_us)

                step_kwargs = {}
                if args.rtc_adaptive or args.require_fresh_inputs or water:
                    oldest_us = _oldest_input_us(camera_ts_us, snapshot.robots)
                    if not np.isfinite(state).all():
                        raise RuntimeError("Expected finite robot feedback")
                    if args.rtc_adaptive or (water and isinstance(runner, _RtcV3Runner)):
                        step_kwargs["oldest_us"] = oldest_us
                    if retry_after_us is not None:
                        if time.monotonic() >= retry_deadline:
                            raise TimeoutError("Sync retry timed out waiting for fresh, settled observations")
                        if oldest_us <= retry_after_us:
                            continue
                        if execute and runner._arm_error(state, runner.prev_cmd) > runner.retry_drift_rad:
                            raise RuntimeError("Arm drifted from the last command during sync retry")
                        if retry_loaded:
                            retry_after_us = None
                            retry_loaded = False
                            run_log.event("sync_retry_ready", tick=tick, flush=True)
                        else:
                            step_kwargs["retry"] = True

                sent_info = {}
                if sent_reader is not None:
                    sent_arms, sent_stamps = sent_reader.read()
                    step_kwargs["sent_arms"] = sent_arms
                    sent_info = {"sent_arms": sent_arms.tolist(), "sent_arm_ts_us": sent_stamps}

                if water:
                    widths = state[list(GRIPPER_INDICES)]
                    checking_release = (isinstance(runner, _RtcV3Runner)
                                        and water.phase in ("bottle_released", "both_released"))
                    if (water.phase == "opening" or checking_release) and (
                        np.any(widths < -GRIPPER_STARTUP_TOLERANCE_M)
                        or np.any(widths > gripper_max_m + GRIPPER_STARTUP_TOLERANCE_M)
                    ):
                        stage = "startup" if water.phase == "opening" else "release"
                        raise ValueError(f"Invalid {stage} gripper feedback (left/right m): {widths.tolist()}")
                    # _oldest_input_us checked all timestamps, including cached RGB.
                    robot_us = [robot.obs_ts_us for robot in snapshot.robots.values()]
                    camera_us = [camera_ts_us[name] for name in CAMERA_ORDER]
                    phase = water.observe(state, robot_us, camera_us)
                    if water.phase == "opening":
                        if opening_ticks >= 30:
                            raise RuntimeError(
                                f"Water startup timed out: expected stable >= 99 mm and three new frames "
                                f"(left/right mm={np.round(widths * 1000, 2)}, stable_after_us={water.stable_after_us}, "
                                f"camera_ts_us={camera_ts_us}); stopping before policy execution"
                            )
                        if opening_cmd is None and np.any(widths < WaterCycle.START_OPEN_M):
                            opening_cmd = state.copy()
                            opening_cmd[list(GRIPPER_INDICES)] = gripper_max_m
                            print_line("Opening both grippers to 100 mm while holding the measured arm poses.")
                        if opening_cmd is not None:
                            await _publish_action_row(rollio_client, targets, snapshot, opening_cmd)
                        opening_ticks += 1
                        continue
                    if phase:
                        print_line(f"[water tick={tick}] {phase} grippers_mm={np.round(widths * 1000, 2)}")
                        run_log.event("water_phase", flush=True, tick=tick, phase=phase, state=state.tolist(),
                                      opening_ticks=opening_ticks, stable_after_us=water.stable_after_us,
                                      camera_ts_us=camera_ts_us)
                        if phase == "complete":
                            # Stop before the runner can replan or publish another row.
                            # Its finally block also cancels any pending RTC prediction.
                            run_log.stop_reason = "water_cycle_complete"
                            print_line("Water cycle complete. Stopping new targets after release and return.")
                            break
                    if isinstance(runner, _RtcV3Runner):
                        runner.observe_water(tick, water, phase, state, robot_us, camera_us)
                elif opening_cmd is not None:
                    if isinstance(runner, _RtcV3Runner) and (runner.use_c2 or runner.adaptive):
                        runner._startup_widths(state)  # validate before even the first opening command
                    grippers_open = np.all(state[list(GRIPPER_INDICES)] >= 0.90 * gripper_max_m)
                    if opening_ticks < 30 and (opening_ticks < 3 or not grippers_open):
                        await _publish_action_row(rollio_client, targets, snapshot, opening_cmd)
                        opening_ticks += 1
                        continue
                    print_line(
                        f"Startup gripper opening finished after {opening_ticks} ticks "
                        f"(both grippers reached 90%: {grippers_open})."
                    )
                    if args.require_open_grippers and not grippers_open:
                        raise RuntimeError("Grippers did not reach 90% at startup; stopping before policy execution")
                    if hasattr(runner, "prev_cmd"):
                        runner.prev_cmd = state.copy()
                        if isinstance(runner, (_SyncRunner, _FallbackRunner)):
                            runner.prev_cmd[list(GRIPPER_INDICES)] = gripper_max_m
                    opening_cmd = None

                diagnostic_tick = tick % 15 == 0
                cam_age_ms = skew_ms = None
                if diagnostic_tick or run_log.events_file is not None:
                    cam_age_ms, skew_ms = _observation_timing(camera_ts_us, snapshot.robots, time.time() * 1e6)

                try:
                    result = await runner.step(tick, state, obs, **step_kwargs)
                except _SyncInferenceTimeout as exc:
                    run_log.event("sync_retry", tick=tick, error=str(exc), flush=True)
                    print_line(f"[tick {tick}] {exc}; reconnecting for one fresh sync prediction")
                    await _reconnect_sync_policy(policy_client, args, horizon)
                    runner.settled_ticks = 0
                    retry_after_us = time.time_ns() // 1000
                    retry_deadline = time.monotonic() + args.sync_follow_timeout
                    continue
                if result is None:
                    retry_loaded = True
                    retry_after_us = time.time_ns() // 1000
                    retry_deadline = min(retry_deadline, time.monotonic() + 0.25)
                    continue
                raw_target, cmd, chunk_id, read_idx, hold_reason = result
                if retry_after_us is not None:
                    # Still settling after reconnect. Don't republish the previous target.
                    continue

                if execute:
                    await _publish_action_row(rollio_client, targets, snapshot, cmd)
                max_arm_delta_deg = 0.0
                joint_name = ARM_JOINT_NAMES[0]
                if diagnostic_tick or run_log.events_file is not None:
                    max_arm_delta_deg, joint_name = _max_arm_delta(cmd, state)
                if run_log.events_file is not None:
                    extra = {}
                    if isinstance(runner, (_RtcV3Runner, _SyncRunner)):
                        extra = {
                            "chunk_cursor": runner.cursor,
                            "hold_reason": hold_reason,
                        }
                    run_log.event(
                        hold_reason or "tick",
                        flush=diagnostic_tick,
                        tick=tick,
                        chunk_id=chunk_id,
                        read_idx=read_idx,
                        state=state.tolist(),
                        raw_target=raw_target.tolist(),
                        cmd=cmd.tolist(),
                        max_arm_delta_deg=max_arm_delta_deg,
                        worst_joint=joint_name,
                        cam_age_ms=cam_age_ms,
                        skew_ms=skew_ms,
                        **sent_info,
                        **extra,
                    )
                if diagnostic_tick:
                    cam_age = "n/a" if cam_age_ms is None else f"{cam_age_ms:.1f}ms"
                    skew = "n/a" if skew_ms is None else f"{skew_ms:.1f}ms"
                    mode_tag = "exec" if execute else "dry-run"
                    hold_tag = "" if hold_reason is None else f" [{hold_reason}]"
                    print_line(
                        f"[{mode_tag} tick={tick} chunk={chunk_id} idx={read_idx}]{hold_tag} "
                        f"max_arm_delta_vs_state={max_arm_delta_deg:.2f}deg({joint_name}) "
                        f"cam_age={cam_age} skew={skew} "
                        f"gL={state[6]:.4f}->{cmd[6]:.4f} gR={state[13]:.4f}->{cmd[13]:.4f}"
                    )

                run_log.ticks += 1
                if args.max_ticks is not None and run_log.ticks >= args.max_ticks:
                    break
            if water and water.phase == "opening":
                raise RuntimeError("Rollio stream ended before water startup completed")
        finally:
            await runner.close()
            await rollio_client.close()
    return 0


def parse_args(argv: list[str] | None = None) -> argparse.Namespace:
    parser = argparse.ArgumentParser(
        description="Online inference client and LAN probe for Rollio dual-PiPER Pi0.5."
    )
    parser.add_argument("--probe-server", action="store_true", help="Run LAN WebSocket inference probes without connecting to Rollio.")
    inference = parser.add_mutually_exclusive_group()
    inference.add_argument("--no-rtc", action="store_true", help="Hold position and replan synchronously every chunk.")
    parser.add_argument("--require-fresh-inputs", action="store_true",
                        help="Validate feedback and camera timestamps within 250 ms at observation time.")
    parser.add_argument("--sync-retry", action="store_true",
                        help="Retry one timed-out synchronous prediction on a new connection with fresh inputs.")
    inference.add_argument("--async-blend", action="store_true", help="Replan asynchronously with client-side arm blending and no RTC guidance.")
    parser.add_argument("--policy-url", default=DEFAULT_POLICY_URL)
    parser.add_argument("--rollio-url", default=DEFAULT_ROLLIO_URL)
    parser.add_argument("--prompt", default=DEFAULT_PROMPT)
    parser.add_argument("--expected-checkpoint-step", type=int,
                        help="Require the shared PiPER RTC profile and matching prompt and checkpoint step.")
    parser.add_argument("--expected-exp-name", help="Require this experiment name in server metadata.")
    parser.add_argument("--training-rtc", action="store_true", help="Use a trained H50 clean-prefix policy.")
    parser.add_argument("--dataset-root", type=Path, default=DEFAULT_DATASET_ROOT)
    parser.add_argument(
        "--action-horizon",
        type=int,
        default=None,
        help=f"Expected policy action horizon (defaults to server metadata; CLI bounds default to {HORIZON} when omitted).",
    )
    parser.add_argument(
        "--execute-steps",
        type=int,
        default=None,
        help="Minimum execution steps s_min before dispatching next chunk (defaults to 8 for H=30, H//2=25 for H>=50 in RTC; 10 in fallback modes).",
    )
    parser.add_argument(
        "--initial-delay",
        type=int,
        default=None,
        help="Initial inference delay d for Guided RTC (defaults to warmup calibration).",
    )
    parser.add_argument("--delay-margin-ticks", type=int, default=1, help="Extra ticks for adaptive RTC projection and fallback latency.")
    parser.add_argument("--delay-window", type=int, default=10, help="Number of actual RTC request delays tracked by LatencyBudget (max of window).")
    parser.add_argument("--chunk-blend-steps", type=int, default=4, help="Arm blend steps for --async-blend fallback transitions.")
    parser.add_argument("--rtc-trajectory", choices=("c2", "direct"), default="c2", help="Bounded ARX-style C2 handoff or direct RTC action rows.")
    parser.add_argument("--rtc-retime-relaxation", type=float, choices=(0.7, 1.0), default=1.0,
                        help="Fraction of each C2 interval extension to apply before checking peaks again.")
    parser.add_argument(
        "--rtc-c2-acceleration",
        type=float,
        default=3.0,
        help="Arm acceleration limit (rad/s^2) for C2 trajectory retiming (default: 3.0; requires --rtc-trajectory c2).",
    )
    parser.add_argument(
        "--rtc-c2-gripper-speed",
        type=float,
        default=0.25,
        help="Gripper speed limit (m/s) for C2 trajectory retiming (default: 0.25; requires --rtc-trajectory c2).",
    )
    parser.add_argument(
        "--rtc-c2-gripper-acceleration",
        type=float,
        default=None,
        help="Gripper acceleration limit (m/s^2) for C2 retiming (default: gripper_speed * action_hz / 10; requires --rtc-trajectory c2).",
    )
    parser.add_argument(
        "--rtc-c2-smooth-max-rad",
        type=float,
        default=0.005,
        help="Max per-waypoint arm adjustment (rad) for adaptive C2 five-point smoothing (default: 0.005; requires --rtc-trajectory c2).",
    )
    parser.add_argument("--rtc-adaptive", action="store_true",
                        help="Adaptive RTC delay projection with C2 or direct action rows.")
    parser.add_argument("--rtc-align-prefix", action="store_true",
                        help="Predict the 30 Hz device-target prefix. Live mode reads both local PiPER sent-action streams.")
    parser.add_argument(
        "--rtc-faster-overlap", action="store_true",
        help="Request up to 10%% shorter C2 intervals on the uncommitted overlap within the same kinematic limits.",
    )
    parser.add_argument(
        "--rtc-smooth-waypoints", action="store_true",
        help="Damp small arm-only reversals in the free C2 waypoints before retiming.",
    )
    parser.add_argument("--sync-settle-ticks", type=int, default=5, help="Position hold ticks before each --no-rtc replan.")
    parser.add_argument("--sync-tracking-tolerance-rad", type=float, default=DEFAULT_TRACKING_LAG_RAD,
                        help="Arm tracking tolerance for --no-rtc row advancement (settling capped at 0.10 rad, retry at 0.03 rad).")
    parser.add_argument("--sync-settle-velocity-rad-s", type=float, default=0.10, help="Maximum measured arm speed for a settled --no-rtc tick.")
    parser.add_argument("--sync-follow-timeout", type=float, default=5.0, help="Stop --no-rtc if following one row or settling takes this many seconds.")
    parser.add_argument("--infer-timeout", type=float, default=DEFAULT_INFER_TIMEOUT, help="Timeout in seconds for each inference WebSocket send and receive.")
    parser.add_argument("--max-guidance-weight", type=float, default=5.0)
    parser.add_argument("--max-overlap-error-rad", type=float, default=math.radians(10.0), help="Maximum allowed overlap deviation (rad) before rejecting an RTC reply (default: 10 deg).")
    parser.add_argument("--max-recovery-attempts", type=int, default=3, help="Maximum consecutive cold-start recoveries from endpoint HOLD before aborting.")
    parser.add_argument("--tracking-lag-hold-rad", type=float, default=DEFAULT_TRACKING_LAG_RAD, help="Pause action cursor during RTC execution if measured arm tracking lag exceeds this threshold (0 disables).")
    parser.add_argument("--skip-rtc-warmup", action="store_true", help="Skip synthetic RTC warmup delay calibration before starting live control.")
    parser.add_argument("--require-hard-lock", action="store_true", help="Require server flow-bridge-v1 hard prefix lock instead of native PI soft-vjp-v1.")
    parser.add_argument("--action-hz", type=float, default=30.0)
    parser.add_argument("--max-joint-step-rad", type=float, default=0.045, help="Per-tick arm joint clamp (0.045 rad/tick at 30 Hz = 1.35 rad/s < 1.5 rad/s Ruckig limit).")
    parser.add_argument("--log-dir", type=Path, default=DEFAULT_LOG_DIR, help="Directory for live client logs.")
    parser.add_argument("--no-log-file", action="store_true", help="Disable live client text and JSONL logs.")
    parser.add_argument(
        "--gripper-max-m",
        type=float,
        default=GRIPPER_MAX_M,
        help=f"Maximum gripper width clamp in metres (hardware stroke up to {GRIPPER_MAX_M:.2f} m).",
    )
    parser.add_argument("--ramp-steps", type=int, default=15, help="Startup ramp steps for the command filter.")
    parser.add_argument(
        "--open-grippers-on-start",
        action=argparse.BooleanOptionalAction,
        default=True,
        help="Open both grippers while holding the measured arm poses before the first --execute inference.",
    )
    parser.add_argument("--require-open-grippers", action="store_true",
                        help="Require both grippers to reach 90%% width before policy execution.")
    parser.add_argument("--water-cycle", action="store_true",
                        help="Require stable 99 mm opening and fresh images, then stop after one PiPER pour and return. "
                             "RTC holds the left gripper open and replans once after confirmed cup release.")
    parser.add_argument("--water-place-xy", action="store_true",
                        help="Use measured grasp XY for the approach and descent on a stationary coaster.")
    parser.add_argument("--water-start-retry", action="store_true",
                        help="Watch for a stalled near-Home start and retry twice with fresh prefix-free observations.")
    parser.add_argument("--max-ticks", type=int, default=None)
    parser.add_argument(
        "--obs-ready-timeout",
        type=float,
        default=15.0,
        help="Seconds to wait for all robot states and decoded camera keyframes before starting.",
    )
    parser.add_argument(
        "--image-encoding",
        choices=("jpeg224", "jpeg", "raw"),
        default="jpeg224",
        help="Wire image format sent to policy server (jpeg224 shrinks 2.76 MB/req to ~40 KB).",
    )
    parser.add_argument(
        "--jpeg-quality",
        type=int,
        default=85,
        help="JPEG quality [1-100] when --image-encoding is jpeg224 or jpeg.",
    )

    mode = parser.add_mutually_exclusive_group()
    mode.add_argument("--dry-run", dest="execute", action="store_false", help="Predict without publishing Rollio robot actions (default).")
    mode.add_argument("--execute", dest="execute", action="store_true", help="Publish actions to Rollio control targets.")
    parser.set_defaults(execute=False)
    args = parser.parse_args(argv)
    if args.sync_retry and (not args.no_rtc or not args.require_fresh_inputs or args.probe_server
                            or args.expected_checkpoint_step is None or not args.expected_exp_name):
        parser.error("--sync-retry requires --no-rtc, --require-fresh-inputs and a checked task profile outside probe mode")
    if args.require_open_grippers and (not args.execute or not args.open_grippers_on_start or args.probe_server):
        parser.error("--require-open-grippers requires --execute with startup opening enabled")
    if args.water_cycle and (not args.require_open_grippers or args.gripper_max_m != GRIPPER_MAX_M
                             or args.action_hz != 30):
        parser.error("--water-cycle requires --require-open-grippers, 100 mm grippers and 30 Hz")
    if (args.water_place_xy or args.water_start_retry) and (
        not args.water_cycle or not args.rtc_adaptive or args.rtc_trajectory != "c2"
        or args.rtc_align_prefix or args.training_rtc or args.action_horizon != 50 or args.execute_steps != 8
        or not (args.expected_exp_name or "").startswith("full_delta_h50_ww_water_")
        or not args.expected_checkpoint_step
        or args.tracking_lag_hold_rad <= 0 or args.max_joint_step_rad <= 0
    ):
        parser.error("Water XY and startup retry require checked live H50 water-cycle adaptive C2 s=8 with tracking")
    if args.rtc_adaptive and (args.no_rtc or args.async_blend):
        parser.error("--rtc-adaptive requires RTC")
    if args.rtc_align_prefix and (not args.rtc_adaptive or args.action_hz != 30 or args.probe_server):
        parser.error("--rtc-align-prefix requires adaptive RTC at 30 Hz outside probe mode")
    if (args.rtc_align_prefix and args.execute
            and urlsplit(args.rollio_url).hostname not in {"localhost", "127.0.0.1", "::1"}):
        parser.error("Aligned live RTC uses local PiPER IPC and requires the local Rollio endpoint")
    custom_c2 = (
        args.rtc_c2_acceleration != 3.0
        or args.rtc_c2_gripper_speed != 0.25
        or args.rtc_c2_gripper_acceleration is not None
        or args.rtc_c2_smooth_max_rad != 0.005
    )
    if (args.water_place_xy or args.water_start_retry) and custom_c2:
        parser.error("Water XY and startup retry require standard C2 limits")
    if (args.rtc_faster_overlap or args.rtc_smooth_waypoints or args.rtc_retime_relaxation != 1 or custom_c2) and (
        args.rtc_trajectory != "c2" or args.no_rtc or args.async_blend
    ):
        parser.error("C2 timing, smoothing and acceleration options require RTC with --rtc-trajectory c2")
    if args.action_horizon is not None:
        min_horizon = 1 if args.no_rtc else 2
        if args.action_horizon < min_horizon:
            parser.error(f"--action-horizon must be >= {min_horizon}, got {args.action_horizon}")
    cli_horizon = HORIZON if args.action_horizon is None else args.action_horizon
    if args.training_rtc and (
        cli_horizon != 50 or not args.rtc_adaptive or args.require_hard_lock
        or not args.expected_exp_name or (args.expected_checkpoint_step or 0) <= 20000
        or (args.initial_delay or 0) > TRAINED_MAX_DELAY
    ):
        parser.error("--training-rtc requires adaptive H50, post-fork experiment and step, delay <= 20 and no flow bridge")
    max_execute_steps = cli_horizon if args.no_rtc else cli_horizon - 1
    if args.execute_steps is not None and not 1 <= args.execute_steps <= max_execute_steps:
        parser.error(f"--execute-steps must be in [1, {max_execute_steps}], got {args.execute_steps}")
    if args.initial_delay is not None:
        if args.initial_delay < 0:
            parser.error(f"--initial-delay must be >= 0, got {args.initial_delay}")
        if not args.no_rtc and not args.async_blend and args.action_horizon is not None:
            s_min = default_min_execution_steps(cli_horizon) if args.execute_steps is None else args.execute_steps
            if args.initial_delay > cli_horizon - s_min:
                parser.error(
                    f"--initial-delay={args.initial_delay} violates d <= horizon - s_min ({cli_horizon - s_min})"
                )
    if not math.isfinite(args.infer_timeout) or args.infer_timeout <= 0:
        parser.error(f"--infer-timeout must be a finite number > 0, got {args.infer_timeout}")
    for name in (
        "max_overlap_error_rad", "action_hz", "sync_tracking_tolerance_rad", "sync_settle_velocity_rad_s",
        "sync_follow_timeout", "rtc_c2_acceleration", "rtc_c2_gripper_speed",
    ):
        val = getattr(args, name)
        if not math.isfinite(val) or val <= 0.0:
            parser.error(f"--{name.replace('_', '-')} must be finite > 0, got {val}")
    if args.rtc_c2_gripper_acceleration is not None and (
        not math.isfinite(args.rtc_c2_gripper_acceleration) or args.rtc_c2_gripper_acceleration <= 0.0
    ):
        parser.error(f"--rtc-c2-gripper-acceleration must be finite > 0, got {args.rtc_c2_gripper_acceleration}")
    for name in ("tracking_lag_hold_rad", "max_joint_step_rad", "rtc_c2_smooth_max_rad"):
        val = getattr(args, name)
        if not math.isfinite(val) or val < 0.0:
            parser.error(f"--{name.replace('_', '-')} must be finite >= 0, got {val}")
    for name, minimum in (
        ("delay_margin_ticks", 0),
        ("delay_window", 1),
        ("chunk_blend_steps", 0),
        ("sync_settle_ticks", 0),
        ("max_recovery_attempts", 0),
    ):
        if getattr(args, name) < minimum:
            parser.error(f"--{name.replace('_', '-')} must be >= {minimum}")
    return args


def main(argv: list[str] | None = None) -> int:
    args = parse_args(argv)
    if args.probe_server:
        return asyncio.run(run_probe_server(args))
    return asyncio.run(run_live_client(args))


if __name__ == "__main__":
    raise SystemExit(main())
