"""Serve or evaluate a trained PiPER Pi0.5 checkpoint with JAX Guided RTC v3."""

import argparse
from collections import Counter
from copy import deepcopy
from datetime import datetime, timezone
import io
import json
from pathlib import Path
import sys
import time
from types import MethodType

import numpy as np


SCRIPTS_DIR = Path(__file__).resolve().parent
if str(SCRIPTS_DIR) not in sys.path:
    sys.path.insert(0, str(SCRIPTS_DIR))

import train_piper_pi05_book_cup as train_mod


PROMPT = "Put the book on the bookshelf and the cup on the coaster."
RTC_PROTOCOL_VERSION = 3
DEFAULT_EXP_NAME = "full_delta_allfp32_1gpu_25k_seed42"
EXPERIMENT_PRESETS = getattr(train_mod, "EXPERIMENT_PRESETS", {})
JOINT_INDICES = (0, 1, 2, 3, 4, 5, 7, 8, 9, 10, 11, 12)
GRIPPER_INDICES = (6, 13)

RTC_CAPABILITY = {
    "mode": "guided",
    "protocol_version": RTC_PROTOCOL_VERSION,
    "attention_schedule": "exp",
    "guidance_extent": "all_remaining",
    "action_dim": train_mod.ACTION_DIM_MODEL,
    "horizon": train_mod.HORIZON,
    "guidance_residual": "full_overlap",
    "hard_prefix_lock": False,
    "prefix_conditioning": "soft-vjp-v1",
    "locked_action_dims": 0,
    "backend": "jax",
    "adapter_revision": "piper-jax-pi-rtc-v3-20261210",
    "supports_jpeg_images": True,
}


def prefix_weights(delay, length, horizon: int, schedule: str = "exp"):
    """Compute official PI RTC guidance weights over overlapping prefix steps."""
    import jax.numpy as jnp

    start = jnp.minimum(delay, length)
    index = jnp.arange(horizon)
    if schedule == "ones":
        weights = jnp.ones(horizon, dtype=jnp.float32)
    elif schedule == "zeros":
        weights = (index < start).astype(jnp.float32)
    elif schedule in ("linear", "exp"):
        linear = jnp.clip((length - index) / (length - start + 1), 0.0, 1.0)
        weights = linear * jnp.expm1(linear) / jnp.expm1(1.0) if schedule == "exp" else linear
    else:
        raise ValueError(f"Unsupported RTC attention schedule: {schedule!r}")
    return jnp.where(index < length, weights, 0.0)


def guided_step(velocity, actions, time_val, target, weights, locked, noise, dt, max_weight, *, hard_lock: bool = False):
    """Apply full-overlap VJP guidance, optionally with a committed prefix flow bridge."""
    import jax
    import jax.numpy as jnp

    if hard_lock:
        bridge = time_val * noise + (1 - time_val) * target
        actions = jnp.where(locked, bridge, actions)

    def denoise(candidate):
        flow = velocity(candidate, time_val)
        return candidate - time_val * flow, flow

    estimate, pullback, flow = jax.vjp(denoise, actions, has_aux=True)
    residual = (target - estimate) * weights
    correction = pullback(residual)[0]
    denominator = jnp.maximum(time_val * (1 - time_val), 1e-6)
    gain = jnp.minimum(max_weight, (time_val**2 + (1 - time_val) ** 2) / denominator)
    advanced = actions + dt * (flow - gain * correction)
    if hard_lock:
        next_time = jnp.maximum(time_val + dt, 0)
        return jnp.where(locked, next_time * noise + (1 - next_time) * target, advanced)
    return advanced


def sample_actions_rtc(
    model,
    rng,
    observation,
    target,
    delay,
    length,
    max_weight,
    *,
    num_steps: int = 10,
    hard_lock: bool = False,
    schedule: str = "exp",
    trained: bool = False,
):
    """Sample 14-dim actions over model.action_horizon using Pi0.5 prefix KV-cache + VJP RTC guidance."""
    import jax
    import jax.numpy as jnp
    from openpi.models import model as model_module
    from openpi.models.pi0 import make_attn_mask

    observation = model_module.preprocess_observation(None, observation, train=False)
    tokens, prefix_mask, autoregressive = model.embed_prefix(observation)
    mask = make_attn_mask(prefix_mask, autoregressive)
    positions = jnp.cumsum(prefix_mask, axis=1) - 1
    _, cache = model.PaliGemma.llm([tokens, None], mask=mask, positions=positions)
    batch = observation.state.shape[0]
    if trained:
        from piper_training_rtc import conditioned_llm, token_condition, trained_sample
        locked_tokens = jnp.broadcast_to(jnp.arange(model.action_horizon) < delay, target.shape[:2])

    def velocity(candidate, time_val):
        time = jnp.broadcast_to(time_val, batch)
        if trained:
            suffix, suffix_mask, suffix_ar, condition = token_condition(model, observation, candidate, time, locked_tokens)
        else:
            suffix, suffix_mask, suffix_ar, condition = model.embed_suffix(observation, candidate, time)
        suffix_attention = make_attn_mask(suffix_mask, suffix_ar)
        prefix_attention = jnp.broadcast_to(
            prefix_mask[:, None, :], (batch, suffix.shape[1], prefix_mask.shape[1])
        )
        full_attention = jnp.concatenate([prefix_attention, suffix_attention], axis=-1)
        suffix_positions = jnp.sum(prefix_mask, axis=-1)[:, None] + jnp.cumsum(suffix_mask, axis=-1) - 1
        llm = (lambda *a, **kw: conditioned_llm(model, *a, **kw)) if trained else model.PaliGemma.llm
        (_, output), _ = llm(
            [None, suffix],
            mask=full_attention,
            positions=suffix_positions,
            kv_cache=cache,
            adarms_cond=[None, condition],
        )
        return model.action_out_proj(output[:, -model.action_horizon :])

    noise = jax.random.normal(rng, target.shape)
    if trained:
        return trained_sample(velocity, noise, target, delay, num_steps)
    dimensions = jnp.arange(model.action_dim) < train_mod.ACTION_DIM_MODEL
    weights = prefix_weights(delay, length, model.action_horizon, schedule=schedule)[None, :, None] * dimensions
    locked = (jnp.arange(model.action_horizon)[None, :, None] < delay) & dimensions if hard_lock else None
    dt = -1.0 / num_steps

    def step(index, actions):
        time_val = jnp.maximum(1.0 + index * dt, 0)
        return guided_step(
            velocity, actions, time_val, target, weights, locked, noise, dt, max_weight, hard_lock=hard_lock
        )

    return jax.lax.fori_loop(0, num_steps, step, noise)


def rtc_weight_end(delay: int, prefix_length: int, decay_steps: int | None) -> int:
    """Return the exclusive end of the old-action guidance window."""
    return prefix_length if decay_steps is None else min(prefix_length, delay + decay_steps)


def make_rtc_policy_wrapper(
    policy, *, hard_prefix_lock: bool = False, attention_schedule: str = "exp",
    decay_steps: int | None = None, trained: bool = False,
):
    """Wrap an OpenPI JAX Policy with 14-dim Guided RTC v3 inference matching model.action_horizon."""
    import jax
    import jax.numpy as jnp
    from openpi.models.model import Observation
    from openpi.shared.nnx_utils import module_jit
    from openpi_client import base_policy as _base_policy

    action_dim = train_mod.ACTION_DIM_MODEL
    if trained:
        from piper_training_rtc import MAX_DELAY
        hard_prefix_lock = True

    class PiperRTCPolicy(_base_policy.BasePolicy):
        def __init__(self, inner):
            self.policy = inner
            model = inner._model
            horizon = int(model.action_horizon)
            if horizon < 2 or model.action_dim < action_dim or not model.pi05:
                raise ValueError(
                    f"RTC v3 requires Pi0.5 with horizon>=2 and dim>={action_dim}, "
                    f"got pi05={model.pi05}, horizon={model.action_horizon}, dim={model.action_dim}"
                )
            self._horizon = horizon
            self._schedule = attention_schedule
            self._capability = {
                **RTC_CAPABILITY,
                "horizon": horizon,
                "attention_schedule": attention_schedule,
                "hard_prefix_lock": hard_prefix_lock,
                "prefix_conditioning": "flow-bridge-v1" if hard_prefix_lock else "soft-vjp-v1",
                "locked_action_dims": action_dim if hard_prefix_lock else 0,
                "num_steps": inner._sample_kwargs.get("num_steps", 10),
            }
            if decay_steps is not None:
                self._capability.update(guidance_extent="bounded_decay", decay_steps=decay_steps)
            if trained:
                self._capability.update(
                    mode="trained", prefix_conditioning="training-rtc-v1", max_delay=MAX_DELAY,
                    guidance_extent="none", guidance_residual="none", attention_schedule="none",
                )
            self._sample = module_jit(
                MethodType(sample_actions_rtc, model), static_argnames=("hard_lock", "num_steps", "schedule", "trained")
            )
            self._metadata = {
                **inner.metadata,
                "piper_rtc": self._capability,
            }

        @property
        def metadata(self):
            return self._metadata

        @property
        def _rng(self):
            return self.policy._rng

        @_rng.setter
        def _rng(self, value):
            self.policy._rng = value

        def infer(self, obs: dict) -> dict:
            obs = _decode_obs_images(obs)
            if "rtc" not in obs:
                return self.policy.infer(obs)

            started = time.monotonic()
            horizon = self._horizon
            request = obs["rtc"]
            if not isinstance(request, dict) or request.get("protocol_version") != RTC_PROTOCOL_VERSION:
                raise ValueError(f"Expected RTC protocol_version={RTC_PROTOCOL_VERSION}")

            previous = np.asarray(request.get("previous_actions"), dtype=np.float32)
            delay = request.get("inference_delay")
            consumed = request.get("execution_horizon")
            if trained and (type(delay) is not int or delay > MAX_DELAY):
                raise ValueError(f"Trained RTC requires delay in [0, {MAX_DELAY}]")
            if (
                previous.ndim != 2
                or previous.shape[1] != action_dim
                or not np.isfinite(previous).all()
                or type(delay) is not int
                or type(consumed) is not int
                or not 1 <= consumed < horizon
                or previous.shape[0] != horizon - consumed
                or not 0 <= delay <= previous.shape[0]
            ):
                raise ValueError(
                    f"Expected finite previous_actions[{horizon}-s, {action_dim}], "
                    f"1 <= s < {horizon}, 0 <= delay <= {horizon}-s"
                )
            max_weight = request.get("max_guidance_weight", 5.0)
            if type(max_weight) not in (int, float) or not np.isfinite(max_weight) or not 0 < max_weight <= 100:
                raise ValueError("Invalid RTC max_guidance_weight; expected (0, 100]")

            raw = {key: value for key, value in obs.items() if key != "rtc"}
            inputs = self.policy._input_transform(deepcopy(raw))
            prefix_input = deepcopy(raw)
            padded = np.zeros((horizon, action_dim), dtype=np.float32)
            padded[: len(previous)] = previous
            prefix_input["actions"] = padded
            processed = self.policy._input_transform(prefix_input)
            target = np.asarray(processed["actions"], dtype=np.float32)
            if target.shape != (horizon, self.policy._model.action_dim) or not np.isfinite(target).all():
                raise ValueError("RTC prefix normalization produced an invalid model action tensor")

            roundtrip = self.policy._output_transform(
                {"state": inputs["state"], "actions": target.copy()}
            )["actions"]
            if not np.allclose(roundtrip[: len(previous)], previous, atol=2e-5, rtol=2e-5):
                raise ValueError("RTC absolute/delta/normalized prefix round-trip check failed")

            batched = jax.tree.map(lambda value: jnp.asarray(value)[None, ...], inputs)
            self.policy._rng, rng = jax.random.split(self.policy._rng)
            weight_end = delay if trained else rtc_weight_end(delay, len(previous), decay_steps)
            normalized = self._sample(
                rng,
                Observation.from_dict(batched),
                jnp.asarray(target[None]),
                jnp.asarray(delay, dtype=jnp.int32),
                jnp.asarray(weight_end, dtype=jnp.int32),
                jnp.asarray(max_weight, dtype=jnp.float32),
                hard_lock=hard_prefix_lock,
                schedule=self._schedule,
                trained=trained,
                **self.policy._sample_kwargs,
            )
            output = self.policy._output_transform(
                {"state": inputs["state"], "actions": np.asarray(normalized[0])}
            )
            actions = np.asarray(output["actions"])
            if actions.shape != (horizon, action_dim) or not np.isfinite(actions).all():
                raise ValueError(f"RTC sampler did not produce finite [{horizon}, {action_dim}] actions")
            if hard_prefix_lock and delay and not np.allclose(
                actions[:delay], previous[:delay], atol=2e-5, rtol=2e-5
            ):
                raise ValueError("RTC did not preserve the committed 14-dim prefix")

            output["rtc_status"] = {
                **self._capability,
                "roundtrip_passed": True,
                "locked_steps": delay if hard_prefix_lock else 0,
                "prefix_err": float(np.max(np.abs(actions[:delay] - previous[:delay]))) if delay else 0.0,
                "inference_delay": delay,
                "weight_end": weight_end,
                "execution_horizon": consumed,
                "prefix_length": len(previous),
            }
            output["policy_timing"] = {"infer_ms": (time.monotonic() - started) * 1000.0}
            return output

    return PiperRTCPolicy(policy)


def build_policy(args):
    """Restore trained checkpoint parameters and build an OpenPI (+ optional RTC) policy."""
    import jax
    from openpi import transforms
    from openpi.models import model as model_module
    from openpi.policies.policy import Policy
    from openpi.training import checkpoints

    action_horizon = int(getattr(args, "action_horizon", train_mod.HORIZON))
    config_argv = [
        "train",
        "--action-space",
        args.action_space,
        "--exp-name",
        args.exp_name,
        "--model-dtype",
        args.model_dtype,
        "--ema-decay",
        "0",
        "--fsdp-devices",
        "1",
    ]
    if EXPERIMENT_PRESETS:
        config_argv.extend(("--action-horizon", str(action_horizon)))
        if args.preset:
            config_argv.extend(("--preset", args.preset))
    if args.rtc_prefix_mode == "trained":
        from piper_training_rtc import install_training_rtc
        install_training_rtc()
        config_argv.append("--resume")
    cfg_args = train_mod.parse_args(config_argv)
    cfg = train_mod.build_config(cfg_args)
    ckpt_dir = cfg.checkpoint_dir / str(args.checkpoint_step)
    if not (ckpt_dir / "params").is_dir():
        raise FileNotFoundError(f"Missing checkpoint params directory: {ckpt_dir / 'params'}")

    print(f"Restoring checkpoint {ckpt_dir} ...", flush=True)
    params = model_module.restore_params(ckpt_dir / "params", dtype=None)
    leaf_counts = Counter()
    for path, array in jax.tree_util.tree_flatten_with_path(params)[0]:
        values = np.asarray(array)
        leaf_counts[str(values.dtype)] += 1
        if not np.isfinite(values).all():
            raise FloatingPointError(f"Non-finite parameter in checkpoint at {path}")

    model = cfg.model.load(params)
    del params

    assets_root = ckpt_dir / "assets"
    repo_id = train_mod.experiment_repo_id(cfg_args) if hasattr(train_mod, "experiment_repo_id") else train_mod.REPO_ID
    norm_stats = checkpoints.load_norm_stats(assets_root, repo_id)
    data = cfg.data.create(cfg.assets_dirs, cfg.model)

    metadata = {
        "checkpoint": str(ckpt_dir),
        "checkpoint_step": args.checkpoint_step,
        "exp_name": args.exp_name,
        "action_space": args.action_space,
        "model_dtype": args.model_dtype,
        "action_horizon": int(cfg.model.action_horizon),
        "action_dim": train_mod.ACTION_DIM_MODEL,
        "policy_hz": train_mod.FPS,
        "camera_keys": list(train_mod.CAMERA_KEYS.values()),
        "prompt": args.prompt,
        "parameter_leaf_dtypes": dict(leaf_counts),
        "denoising_steps": args.num_steps,
        "inference_seed": args.seed,
    }
    policy = Policy(
        model,
        transforms=[
            transforms.InjectDefaultPrompt(args.prompt),
            *data.data_transforms.inputs,
            transforms.Normalize(norm_stats, use_quantiles=data.use_quantile_norm),
            *data.model_transforms.inputs,
        ],
        output_transforms=[
            *data.model_transforms.outputs,
            transforms.Unnormalize(norm_stats, use_quantiles=data.use_quantile_norm),
            *data.data_transforms.outputs,
        ],
        sample_kwargs={"num_steps": args.num_steps},
        metadata=metadata,
    )
    policy._rng = jax.random.key(args.seed)
    if args.rtc:
        policy = make_rtc_policy_wrapper(
            policy,
            hard_prefix_lock=args.rtc_prefix_mode == "hard",
            attention_schedule=args.rtc_attention_schedule,
            decay_steps=args.rtc_decay_steps,
            trained=args.rtc_prefix_mode == "trained",
        )
    return cfg, policy


def make_synthetic_probe(prompt=PROMPT):
    """Create a synthetic observation in live Rollio format (without action keys)."""
    return {
        "state": np.zeros((train_mod.STATE_DIM,), dtype=np.float32),
        "prompt": prompt,
        **{
            key: np.zeros((480, 640, 3), dtype=np.uint8)
            for key in train_mod.CAMERA_KEYS.values()
        },
    }


def _decode_obs_images(obs: dict) -> dict:
    """Decode optional JPEG byte payloads in camera observation keys to HWC uint8 RGB arrays."""
    out = dict(obs)
    pil_image = None
    for key in train_mod.CAMERA_KEYS.values():
        value = out.get(key)
        if isinstance(value, (bytes, bytearray, memoryview)):
            if pil_image is None:
                from PIL import Image

                pil_image = Image
            with pil_image.open(io.BytesIO(bytes(value))) as img:
                out[key] = np.asarray(img.convert("RGB"), dtype=np.uint8)
    return out


def _roundtrip_jpeg224_obs(obs: dict, quality: int = 92) -> dict:
    """Simulate client resize_with_pad(224, 224) + JPEG encode/decode roundtrip for eval."""
    from PIL import Image

    out = dict(obs)
    for key in train_mod.CAMERA_KEYS.values():
        arr = np.asarray(out[key], dtype=np.uint8)
        h, w = arr.shape[:2]
        ratio = max(w / 224.0, h / 224.0)
        new_w = max(1, int(round(w / ratio)))
        new_h = max(1, int(round(h / ratio)))
        resized = Image.fromarray(arr).resize((new_w, new_h), Image.BILINEAR)
        canvas = np.zeros((224, 224, 3), dtype=np.uint8)
        pad_h0 = (224 - new_h) // 2
        pad_w0 = (224 - new_w) // 2
        canvas[pad_h0 : pad_h0 + new_h, pad_w0 : pad_w0 + new_w] = np.asarray(resized, dtype=np.uint8)
        buf = io.BytesIO()
        Image.fromarray(canvas).save(buf, format="JPEG", quality=quality, subsampling=0)
        out[key] = buf.getvalue()
    return _decode_obs_images(out)


def _sample_to_live_obs(sample, default_prompt=PROMPT):
    return {
        "state": train_mod.pack_state(sample),
        "prompt": str(sample.get("prompt", default_prompt)),
        **{key: train_mod.parse_image(sample[key]) for key in train_mod.CAMERA_KEYS.values()},
    }


def run_eval(args, policy):
    """Evaluate cold-start and chained Guided RTC v3 predictions on recorded dataset frames."""
    from openpi.training import data_loader

    horizon = int(policy.metadata["action_horizon"])
    root = args.dataset_root.resolve()
    info = train_mod.verify_metadata(root)
    dataset_kwargs = {"repo_id": train_mod.experiment_repo_id(args)} if hasattr(train_mod, "experiment_repo_id") else {}
    ds = train_mod.open_dataset(root, info, horizon, **dataset_kwargs)
    wrapped = data_loader.TransformedDataset(
        ds, [__import__("openpi.transforms", fromlist=["PromptFromLeRobotTask"]).PromptFromLeRobotTask(ds.meta.tasks)]
    )
    ep_starts = ds.episode_data_index["from"].tolist()
    ep_ends = ds.episode_data_index["to"].tolist()

    candidates = []
    step_ep = max(1, info["total_episodes"] // args.eval_samples)
    consumed = 12
    delay = 4
    for ep in range(0, info["total_episodes"], step_ep):
        s, e = int(ep_starts[ep]), int(ep_ends[ep])
        if e - s > horizon + consumed + 10:
            t = s + (e - s - horizon - consumed) // 3
            candidates.append((ep, t))
        if len(candidates) >= args.eval_samples:
            break

    if not candidates:
        raise RuntimeError("No valid evaluation windows found in dataset")

    cold_arm_deg, cold_grip_mm, cold_ms = [], [], []
    rtc_arm_deg, rtc_grip_mm, rtc_ms = [], [], []
    prefix_lock_errs, boundary_jumps_deg = [], []

    for ep, t in candidates:
        s0 = wrapped[t]
        obs0 = _sample_to_live_obs(s0, args.prompt)
        if args.eval_jpeg224:
            obs0 = _roundtrip_jpeg224_obs(obs0)
        gt0 = train_mod.slice_action(s0["action"])
        res0 = policy.infer(obs0)
        pred0 = np.asarray(res0["actions"], dtype=np.float32)
        err0 = np.abs(pred0 - gt0)
        cold_arm_deg.append(float(np.rad2deg(err0[:, JOINT_INDICES]).mean()))
        cold_grip_mm.append(float(err0[:, GRIPPER_INDICES].mean() * 1000.0))
        cold_ms.append(float(res0["policy_timing"]["infer_ms"]))

        s1 = wrapped[t + consumed]
        obs1 = _sample_to_live_obs(s1, args.prompt)
        if args.eval_jpeg224:
            obs1 = _roundtrip_jpeg224_obs(obs1)
        gt1 = train_mod.slice_action(s1["action"])
        previous = pred0[consumed:]
        obs1["rtc"] = {
            "protocol_version": RTC_PROTOCOL_VERSION,
            "previous_actions": previous,
            "inference_delay": delay,
            "execution_horizon": consumed,
            "max_guidance_weight": 5.0,
        }
        res1 = policy.infer(obs1)
        pred1 = np.asarray(res1["actions"], dtype=np.float32)
        err1 = np.abs(pred1 - gt1)
        rtc_arm_deg.append(float(np.rad2deg(err1[:, JOINT_INDICES]).mean()))
        rtc_grip_mm.append(float(err1[:, GRIPPER_INDICES].mean() * 1000.0))
        rtc_ms.append(float(res1["policy_timing"]["infer_ms"]))
        prefix_lock_errs.append(float(np.max(np.abs(pred1[:delay] - previous[:delay]))))
        boundary_jumps_deg.append(
            float(np.max(np.abs(np.rad2deg(pred1[delay, JOINT_INDICES] - pred1[delay - 1, JOINT_INDICES]))))
        )

    summary = {
        "evaluated_at": datetime.now(timezone.utc).isoformat(),
        "checkpoint_step": args.checkpoint_step,
        "exp_name": args.exp_name,
        "rtc_prefix_mode": args.rtc_prefix_mode,
        "num_steps": args.num_steps,
        "action_horizon": horizon,
        "samples": len(candidates),
        "cold_start": {
            "arm_mae_deg": round(float(np.mean(cold_arm_deg)), 3),
            "gripper_mae_mm": round(float(np.mean(cold_grip_mm)), 3),
            "infer_ms_steady": round(float(np.mean(cold_ms[1:] if len(cold_ms) > 1 else cold_ms)), 2),
        },
        "rtc_v3": {
            "execution_horizon": consumed,
            "inference_delay": delay,
            "arm_mae_deg": round(float(np.mean(rtc_arm_deg)), 3),
            "gripper_mae_mm": round(float(np.mean(rtc_grip_mm)), 3),
            "infer_ms_steady": round(float(np.mean(rtc_ms[1:] if len(rtc_ms) > 1 else rtc_ms)), 2),
            "max_prefix_lock_err": float(np.max(prefix_lock_errs)),
            "max_boundary_step_deg": round(float(np.max(boundary_jumps_deg)), 3),
        },
    }
    print("EVAL_SUMMARY " + json.dumps(summary, ensure_ascii=False, indent=2), flush=True)


def run_serve(args, policy):
    """Warm up cold-start + RTC v3 JIT graphs and serve over OpenPI WebsocketPolicyServer."""
    import jax
    from openpi.serving.websocket_policy_server import WebsocketPolicyServer

    horizon = int(policy.metadata["action_horizon"])
    probe = make_synthetic_probe(args.prompt)
    pred = np.asarray(policy.infer(probe)["actions"])
    if pred.shape != (horizon, train_mod.ACTION_DIM_MODEL) or not np.isfinite(pred).all():
        raise RuntimeError(f"Cold-start warmup returned unexpected shape/values: {pred.shape}")
    policy._rng = jax.random.key(args.seed)

    if args.rtc:
        rtc_probe = {
            **probe,
            "rtc": {
                "protocol_version": RTC_PROTOCOL_VERSION,
                "previous_actions": pred[12:],
                "inference_delay": 4,
                "execution_horizon": 12,
                "max_guidance_weight": 5.0,
            },
        }
        rtc_res = policy.infer(rtc_probe)
        policy._rng = jax.random.key(args.seed)
        print("RTC_WARMUP " + json.dumps(rtc_res["rtc_status"]), flush=True)

    print(
        f"PIPER_RTC_POLICY_READY {args.host}:{args.port} "
        f"(checkpoint={args.checkpoint_step}, horizon={horizon}, rtc={args.rtc}, "
        f"rtc_prefix_mode={args.rtc_prefix_mode}, num_steps={args.num_steps})",
        flush=True,
    )
    WebsocketPolicyServer(policy, host=args.host, port=args.port, metadata=policy.metadata).serve_forever()


def parse_args(argv=None):
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--mode", choices=("eval", "serve"), default="serve")
    if EXPERIMENT_PRESETS:
        parser.add_argument("--preset", choices=tuple(EXPERIMENT_PRESETS), default=None)
    parser.add_argument("--checkpoint-step", type=int)
    parser.add_argument("--prompt", help="Training task instruction for metadata and default observations")
    parser.add_argument("--exp-name", default=None)
    parser.add_argument("--action-space", choices=("delta", "absolute"), default=None)
    parser.add_argument("--action-horizon", type=int, default=None)
    parser.add_argument("--model-dtype", choices=("float32", "bfloat16"), default="float32")
    parser.add_argument("--dataset-root", type=Path)
    parser.add_argument("--openpi-root", type=Path, default=train_mod.DEFAULT_OPENPI_ROOT)
    parser.add_argument("--vendor-root", type=Path, default=train_mod.DEFAULT_VENDOR_ROOT)
    parser.add_argument("--host", default="0.0.0.0")
    parser.add_argument("--port", type=int, default=18012)
    parser.add_argument("--rtc", action=argparse.BooleanOptionalAction, default=True)
    parser.add_argument("--rtc-prefix-mode", choices=("soft", "hard", "trained"))
    parser.add_argument(
        "--rtc-attention-schedule",
        choices=("exp", "linear", "ones", "zeros"),
        default="exp",
        help="Official PI RTC soft-masking decay schedule across [d, H-s).",
    )
    parser.add_argument(
        "--rtc-decay-steps", type=int, default=None,
        help="Limit the EXP or linear decay after the first d guided rows (default: use all remaining rows).",
    )
    parser.add_argument("--num-steps", type=int, default=10)
    parser.add_argument("--seed", type=int, default=0)
    parser.add_argument("--eval-samples", type=int, default=8)
    parser.add_argument("--eval-jpeg224", action="store_true", help="Apply 224x224 pad-resize + JPEG(92) roundtrip to eval images.")
    args = parser.parse_args(argv)
    preset = EXPERIMENT_PRESETS.get(getattr(args, "preset", None))
    if args.checkpoint_step is None:
        args.checkpoint_step = (getattr(preset, "default_steps", None) or 25_000) - 1
    if args.prompt is None:
        args.prompt = getattr(preset, "default_prompt", None) or PROMPT
    if not args.prompt.strip():
        parser.error("--prompt must not be empty")
    if EXPERIMENT_PRESETS:
        train_mod.resolve_preset_args(parser, args, default_exp_name=DEFAULT_EXP_NAME)
    else:
        # The deployed training helper predates presets and uses a fixed horizon.
        if args.action_horizon not in (None, train_mod.HORIZON):
            parser.error(f"This training helper only supports --action-horizon {train_mod.HORIZON}")
        args.action_horizon = train_mod.HORIZON
        args.action_space = args.action_space or "delta"
        args.exp_name = args.exp_name or DEFAULT_EXP_NAME
    args.dataset_root = args.dataset_root or train_mod.DEFAULT_DATASET_ROOT
    trained = getattr(args, "preset", None) == "h50-trained-rtc"
    args.rtc_prefix_mode = args.rtc_prefix_mode or ("trained" if trained else "soft")
    if trained != (args.rtc_prefix_mode == "trained"):
        parser.error("Trained RTC requires the h50-trained-rtc preset and trained conditioning together")
    if trained and (args.checkpoint_step <= train_mod.FORK_STEP or args.rtc_decay_steps is not None
                    or args.rtc_attention_schedule != "exp" or not args.rtc):
        parser.error("Trained RTC requires a post-fork checkpoint and no guided RTC overrides")
    if args.num_steps < 1:
        parser.error("--num-steps must be positive")
    if args.rtc_decay_steps is not None:
        if args.rtc_decay_steps < 1:
            parser.error("--rtc-decay-steps must be positive")
        if not args.rtc or args.rtc_attention_schedule not in ("exp", "linear"):
            parser.error("--rtc-decay-steps requires RTC with the exp or linear attention schedule")
    min_horizon = 2 if args.rtc else 1
    if args.action_horizon < min_horizon:
        parser.error(f"--action-horizon must be >= {min_horizon}, got {args.action_horizon}")
    return args


def main():
    args = parse_args()
    train_mod.configure_python_paths(args.openpi_root, args.vendor_root)
    import jax

    if jax.default_backend() != "gpu":
        raise SystemExit("PiPER inference/eval requires a CUDA-enabled JAX GPU runtime")

    _, policy = build_policy(args)
    if args.mode == "eval":
        run_eval(args, policy)
    else:
        run_serve(args, policy)


if __name__ == "__main__":
    main()
