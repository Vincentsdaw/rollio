"""OpenPI JAX full fine-tuning and verification for Rollio dual-PiPER datasets."""

import argparse
from dataclasses import dataclass, replace
from itertools import islice
import json
import logging
import os
from pathlib import Path
import re
import sys

import numpy as np


REPO_ID = "rollio/piper_book_cup_v1"
STORAGE = Path(os.environ.get("ROLLIO_TRAINING_STORAGE", "/data/rollio"))
DEFAULT_DATASET_ROOT = STORAGE / "datasets/piper/书本杯子归位"
ALIGNED_ROOT = DEFAULT_DATASET_ROOT.with_name("书本杯子归位-aligned-v21")
WATER_ROOT = STORAGE / "datasets/piper/ww_water"
WATER_TRIMMED_ROOT = STORAGE / "datasets/piper/ww_water_trimmed"
WRIST_AUG_PRESET = "ww-water-h50-trimmed-wrist-aug"
WRIST_AUG_15K_PRESET = "ww-water-h50-trimmed-wrist-aug-15k"
WRIST_AUG_PRESETS = (WRIST_AUG_PRESET, WRIST_AUG_15K_PRESET)
ALIGNED_PRESETS = ("h50-aligned", "h50-trained-rtc")
FORK_STEP = 20_000  # OpenPI saves the zero-based index after the update.
DEFAULT_OPENPI_ROOT = Path(os.environ.get("OPENPI_ROOT", "/path/to/openpi"))
DEFAULT_VENDOR_ROOT = Path(os.environ.get("ROLLIO_VENDOR_ROOT", "/path/to/lerobot_vendor"))
FPS = 30
HORIZON = 30
ACTION_DIM_RAW = 16
STATE_DIM = 14
ACTION_DIM_MODEL = 14
# Drop binary gripper-enable channels (indices 7 and 15) so 14d actions align 1-to-1 with 14d state.
ACTION_INDICES = (0, 1, 2, 3, 4, 5, 6, 8, 9, 10, 11, 12, 13, 14)
DELTA_JOINT_MASK = (True,) * 6 + (False,) + (True,) * 6 + (False,)


@dataclass(frozen=True)
class ExperimentPreset:
    """Keep task-specific data, normalization assets and checkpoints isolated."""

    action_horizon: int
    exp_name: str
    action_space: str = "delta"
    save_interval: int = 2_000
    keep_period: int = 5_000
    repo_id: str = REPO_ID
    project_name: str = "rollio_piper_book_cup"
    config_name_override: str | None = None
    dataset_root: Path | None = None
    expected_size: tuple[int, int] | None = None
    default_steps: int | None = None
    default_prompt: str | None = None
    fix_exp_name: bool = False


EXPERIMENT_PRESETS: dict[str, ExperimentPreset] = {
    "h50-aligned": ExperimentPreset(50, "full_delta_h50_aligned_v21_fp32_25k_seed42", save_interval=5000),
    "h50-trained-rtc": ExperimentPreset(
        50, "full_delta_h50_aligned_v21_training_rtc_d20_fp32_25k_seed42", save_interval=5000
    ),
    "h30": ExperimentPreset(
        action_horizon=30,
        exp_name="full_delta_allfp32_1gpu_25k_seed42",
        action_space="delta",
        save_interval=2_000,
        keep_period=5_000,
    ),
    "h50": ExperimentPreset(
        action_horizon=50,
        exp_name="full_delta_h50_allfp32_1gpu_25k_seed42",
        action_space="delta",
        save_interval=5_000,
        keep_period=5_000,
    ),
    "ww-water-h50": ExperimentPreset(
        action_horizon=50,
        exp_name="full_delta_h50_ww_water_fp32_20k_seed42",
        save_interval=1_000,
        repo_id="rollio/piper_ww_water_v1",
        project_name="rollio_piper_ww_water",
        config_name_override="pi05_rollio_piper_ww_water_v1_full_delta_h50",
        dataset_root=WATER_ROOT,
        expected_size=(50, 74_209),
        default_steps=20_000,
        default_prompt="Pick up the mineral water bottle on the table and pour water into the cup",
        fix_exp_name=True,
    ),
    "ww-water-h50-trimmed": ExperimentPreset(
        action_horizon=50,
        exp_name="full_delta_h50_ww_water_trimmed_fp32_10k_seed42",
        save_interval=1_000,
        keep_period=2_000,
        repo_id="rollio/piper_ww_water_trimmed_v1",
        project_name="rollio_piper_ww_water",
        config_name_override="pi05_rollio_piper_ww_water_trimmed_v1_full_delta_h50",
        dataset_root=WATER_TRIMMED_ROOT,
        expected_size=(50, 70_776),
        default_steps=10_000,
        default_prompt="Pick up the mineral water bottle on the table and pour water into the cup",
        fix_exp_name=True,
    ),
}

# Match the trimmed run's data and schedule, but never share output directories.
EXPERIMENT_PRESETS[WRIST_AUG_PRESET] = replace(
    EXPERIMENT_PRESETS["ww-water-h50-trimmed"],
    exp_name="full_delta_h50_ww_water_trimmed_wrist_aug_fp32_10k_seed42",
    config_name_override="pi05_rollio_piper_ww_water_trimmed_v1_wrist_aug_full_delta_h50",
)
EXPERIMENT_PRESETS[WRIST_AUG_15K_PRESET] = replace(
    EXPERIMENT_PRESETS[WRIST_AUG_PRESET],
    exp_name="full_delta_h50_ww_water_trimmed_wrist_aug_fp32_15k_seed42",
    config_name_override="pi05_rollio_piper_ww_water_trimmed_v1_wrist_aug_15k_full_delta_h50",
    default_steps=15_000,
    save_interval=3_000,
    keep_period=3_000,
)

STATE_KEYS = (
    "observation.state.piper_left__arm.joint_position",
    "observation.state.piper_left__gripper.parallel_position",
    "observation.state.piper_right__arm.joint_position",
    "observation.state.piper_right__gripper.parallel_position",
)
CAMERA_KEYS = {
    "base_0_rgb": "observation.images.third_person__color",
    "left_wrist_0_rgb": "observation.images.wrist_left__color",
    "right_wrist_0_rgb": "observation.images.wrist_right__color",
}
ACTION_NAMES = [
    name
    for side in ("left", "right")
    for name in (
        *(f"piper_{side}__arm.joint_position_target.{i}" for i in range(6)),
        f"piper_{side}__gripper.parallel_width_and_enable.0",
        f"piper_{side}__gripper.parallel_width_and_enable.1",
    )
]
STATE_NAMES = [
    *(f"left_j{i}" for i in range(6)),
    "left_grip",
    *(f"right_j{i}" for i in range(6)),
    "right_grip",
]


def config_name(action_space: str, action_horizon: int = HORIZON) -> str:
    """Return an isolated OpenPI config name for the selected action space and horizon."""
    base = f"pi05_rollio_piper_book_cup_v2_full_{action_space}"
    return base if action_horizon == HORIZON else f"{base}_h{action_horizon}"


def experiment_config_name(args) -> str:
    preset = EXPERIMENT_PRESETS.get(getattr(args, "preset", None))
    if preset and preset.config_name_override:
        return preset.config_name_override
    suffix = "_aligned_v21" if getattr(args, "preset", None) in ALIGNED_PRESETS else ""
    return config_name(args.action_space, args.action_horizon) + suffix


def experiment_repo_id(args) -> str:
    preset = EXPERIMENT_PRESETS.get(getattr(args, "preset", None))
    return preset.repo_id if preset else REPO_ID


def parse_image(image) -> np.ndarray:
    """Convert CHW float32 [0, 1] (LeRobot) or HWC uint8 [0, 255] (live camera) to HWC uint8."""
    arr = np.asarray(image)
    if np.issubdtype(arr.dtype, np.floating):
        arr = np.rint(np.clip(arr, 0.0, 1.0) * 255.0).astype(np.uint8)
    else:
        arr = arr.astype(np.uint8, copy=False)
    if arr.ndim == 3 and arr.shape[0] == 3 and arr.shape[-1] != 3:
        arr = np.transpose(arr, (1, 2, 0))
    if arr.ndim != 3 or arr.shape[-1] != 3:
        raise ValueError(f"Expected 3-channel RGB image, got shape {arr.shape}")
    return arr


def pack_state(sample) -> np.ndarray:
    """Pack the 14-dim dual-arm joint + gripper state from LeRobot fields or a flat vector."""
    if "state" in sample and STATE_KEYS[0] not in sample:
        state = np.asarray(sample["state"], dtype=np.float32)
        if state.shape[-1] != STATE_DIM:
            raise ValueError(f"Expected {STATE_DIM}-dim state, got shape {state.shape}")
        return state
    state = np.concatenate(
        [np.asarray(sample[key], dtype=np.float32) for key in STATE_KEYS],
        axis=-1,
    )
    if state.shape[-1] != STATE_DIM:
        raise ValueError(f"Expected {STATE_DIM}-dim packed state, got shape {state.shape}")
    return state


def slice_action(raw_action) -> np.ndarray:
    """Slice 16-dim raw Rollio action to 14-dim [L6, Lg, R6, Rg], or pass through 14-dim."""
    arr = np.asarray(raw_action, dtype=np.float32)
    if arr.shape[-1] == ACTION_DIM_RAW:
        return arr[..., ACTION_INDICES]
    if arr.shape[-1] == ACTION_DIM_MODEL:
        return arr
    raise ValueError(f"Expected {ACTION_DIM_RAW} or {ACTION_DIM_MODEL} action dims, got {arr.shape}")


@dataclass(frozen=True)
class PiperInputs:
    """Map Rollio LeRobot or live-robot observations into OpenPI canonical inputs."""

    def __call__(self, sample):
        images = {view: parse_image(sample[key]) for view, key in CAMERA_KEYS.items()}
        result = {
            "state": pack_state(sample),
            "image": images,
            "image_mask": {view: np.True_ for view in CAMERA_KEYS},
        }
        if "action" in sample:
            result["actions"] = slice_action(sample["action"])
        elif "actions" in sample:
            result["actions"] = slice_action(sample["actions"])
        if "prompt" in sample:
            result["prompt"] = sample["prompt"]
        return result


@dataclass(frozen=True)
class PiperOutputs:
    """Slice padded 32-dim OpenPI model outputs back to 14-dim PiPER targets."""

    def __call__(self, data):
        return {"actions": np.asarray(data["actions"][..., :ACTION_DIM_MODEL])}


def verify_metadata(root: Path, *, expected_prompt: str | None = None):
    """Validate LeRobot v2.1 metadata schema and print dataset summary."""
    meta = root / "meta"
    info_path = meta / "info.json"
    if not info_path.is_file():
        raise FileNotFoundError(f"Missing dataset metadata: {info_path}")
    info = json.loads(info_path.read_text())
    if info["codebase_version"] != "v2.1" or info["fps"] != FPS:
        raise ValueError(f"Unexpected dataset version or FPS in {info_path}")
    if info["total_episodes"] < 1 or info["total_frames"] < 1:
        raise ValueError(f"Empty dataset in {info_path}")

    features = info["features"]
    if features["action"]["names"] != ACTION_NAMES:
        raise ValueError("PiPER action order differs from this configuration")
    for key, width in zip(STATE_KEYS, (6, 1, 6, 1), strict=True):
        if features[key]["shape"] != [width]:
            raise ValueError(f"Unexpected state dimension for {key}: {features[key]['shape']}")
    for key in CAMERA_KEYS.values():
        if features[key]["dtype"] != "video":
            raise ValueError(f"Expected a video feature for {key}")

    tasks_path = meta / "tasks.jsonl"
    tasks = [json.loads(line) for line in tasks_path.read_text().splitlines() if line.strip()]
    if not tasks or any(not isinstance(t.get("task"), str) or not t["task"].strip() for t in tasks):
        raise ValueError(f"Missing or invalid task descriptions in {tasks_path}")
    if expected_prompt is not None and [task["task"] for task in tasks] != [expected_prompt]:
        raise ValueError(f"Expected a single task matching the preset prompt in {tasks_path}")
    print(
        f"Dataset {root}: {info['total_episodes']} episodes, {info['total_frames']:,} frames @ {FPS} Hz, "
        f"{len(tasks)} task(s): {[t['task'] for t in tasks]}"
    )
    return info


def read_episode_rows(root: Path, info: dict):
    """Load 14-dim states and sliced 14-dim actions per episode from Parquet."""
    import pyarrow.parquet as pq

    episodes = []
    total_rows = 0
    for episode in range(info["total_episodes"]):
        path = root / info["data_path"].format(
            episode_chunk=episode // info["chunks_size"],
            episode_index=episode,
        )
        table = pq.read_table(path, columns=[*STATE_KEYS, "action"])
        arrays = {key: np.asarray(table[key].to_pylist(), dtype=np.float32) for key in table.column_names}
        ep_state = pack_state(arrays)
        ep_action = slice_action(arrays["action"])
        if ep_state.shape[0] != ep_action.shape[0] or ep_state.shape[0] == 0:
            raise ValueError(f"Invalid row count in episode {episode}: {ep_state.shape} vs {ep_action.shape}")
        if not np.isfinite(ep_state).all() or not np.isfinite(ep_action).all():
            raise ValueError(f"Non-finite state/action values in episode {episode}")
        episodes.append((ep_state, ep_action))
        total_rows += ep_state.shape[0]

    if total_rows != info["total_frames"]:
        raise ValueError(f"Expected {info['total_frames']} rows across episodes, found {total_rows}")
    return episodes


def compute_norm_arrays(episodes, action_space: str, action_horizon: int = HORIZON):
    """Compute exact state rows and horizon-chunked action rows matching OpenPI transforms."""
    state_list = []
    action_list = []
    delta_mask = np.asarray(DELTA_JOINT_MASK, dtype=bool)

    for ep_state, ep_action in episodes:
        n = ep_state.shape[0]
        state_list.append(ep_state)
        # Match LeRobot delta_timestamps clamping at episode end.
        idx = np.minimum(np.arange(n)[:, None] + np.arange(action_horizon)[None, :], n - 1)
        chunks = ep_action[idx].copy()  # (n, action_horizon, 14)
        if action_space == "delta":
            chunks[:, :, delta_mask] -= ep_state[:, None, delta_mask]
        action_list.append(chunks.reshape(-1, ACTION_DIM_MODEL))

    return {
        "state": np.concatenate(state_list, axis=0),
        "actions": np.concatenate(action_list, axis=0),
    }


def write_norm_stats(
    root: Path, info: dict, output_dir: Path, action_space: str, action_horizon: int = HORIZON
):
    """Compute and save OpenPI NormStats (mean, std, q01, q99) for 14-dim state and actions."""
    from openpi.shared import normalize

    episodes = read_episode_rows(root, info)
    arrays = compute_norm_arrays(episodes, action_space, action_horizon=action_horizon)
    stats = {}
    for name, rows in arrays.items():
        q01, q99 = np.percentile(rows, [1, 99], axis=0).astype(np.float32)
        mean = rows.mean(axis=0, dtype=np.float64).astype(np.float32)
        std = rows.std(axis=0, dtype=np.float64).astype(np.float32)
        if not (np.isfinite(q01).all() and np.isfinite(q99).all() and np.isfinite(mean).all() and np.isfinite(std).all()):
            raise ValueError(f"Non-finite normalization stats computed for {name}")
        if np.any(q99 - q01 < 1e-6):
            raise ValueError(f"Degenerate normalization range in {name}: q99 - q01 < 1e-6")
        stats[name] = normalize.NormStats(mean=mean, std=std, q01=q01, q99=q99)

        print(f"\n[{name}] ({rows.shape[0]:,} rows, action_space={action_space}, horizon={action_horizon})")
        for dim_idx, dim_name in enumerate(STATE_NAMES):
            print(
                f"  {dim_idx:2d} {dim_name:10s} q01={q01[dim_idx]:+.5f} mean={mean[dim_idx]:+.5f} "
                f"q99={q99[dim_idx]:+.5f} std={std[dim_idx]:.5f}"
            )

    normalize.save(output_dir, stats)
    print(f"\nWrote normalization stats to {output_dir / 'norm_stats.json'}")


def open_dataset(root: Path, info: dict, horizon: int, *, repo_id: str = REPO_ID):
    """Open LeRobot v2.1 dataset with PyAV backend and configurable 30 Hz action horizon."""
    from lerobot.common.datasets import lerobot_dataset

    if lerobot_dataset.CODEBASE_VERSION != "v2.1":
        raise RuntimeError("Use the LeRobot v2.1 reader pinned by OpenPI")
    return lerobot_dataset.LeRobotDataset(
        repo_id,
        root=root,
        episodes=list(range(info["total_episodes"])),
        delta_timestamps={"action": [i / FPS for i in range(horizon)]},
        video_backend="pyav",
        tolerance_s=0.040,
    )


def build_data_transforms(action_space: str, *, wrist_seed: int | None = None):
    """Create Piper input/output transforms, optionally converting arm joints to deltas."""
    from openpi import transforms

    group = transforms.Group(inputs=[PiperInputs()], outputs=[PiperOutputs()])
    if wrist_seed is not None:
        if __package__:
            from .piper_wrist_augmentation import RightWristAugment
        else:
            from piper_wrist_augmentation import RightWristAugment

        group = group.push(inputs=[RightWristAugment(wrist_seed)])
    if action_space == "delta":
        delta_mask = transforms.make_bool_mask(6, -1, 6, -1)
        group = group.push(
            inputs=[transforms.DeltaActions(delta_mask)],
            outputs=[transforms.AbsoluteActions(delta_mask)],
        )
    return group


def resolve_schedule(steps: int, warmup_steps: int, peak_lr: float, decay_lr: float):
    """Ensure CosineDecaySchedule stays valid even for short smoke-test runs."""
    effective_warmup = min(warmup_steps, max(1, steps // 10)) if steps <= warmup_steps else warmup_steps
    decay_steps = max(steps, effective_warmup + 1)
    return effective_warmup, decay_steps, peak_lr, decay_lr


def configure_python_paths(openpi_root: Path, vendor_root: Path | None):
    """Prepend vendored LeRobot v2.1 and OpenPI source paths to sys.path and PYTHONPATH."""
    ordered = []
    if vendor_root is not None:
        resolved_vendor = vendor_root.resolve()
        if resolved_vendor.is_dir():
            ordered.append(str(resolved_vendor))
    resolved_openpi = openpi_root.resolve()
    openpi_src = resolved_openpi / "src"
    if openpi_src.is_dir():
        ordered.append(str(openpi_src))
    ordered.append(str(resolved_openpi))

    for path in reversed(ordered):
        if path in sys.path:
            sys.path.remove(path)
        sys.path.insert(0, path)

    existing = [p for p in os.environ.get("PYTHONPATH", "").split(os.pathsep) if p and p not in ordered]
    os.environ["PYTHONPATH"] = os.pathsep.join([*ordered, *existing])


def install_gemma_fp32():
    """Override gemma.Module embed_dtype to float32 to prevent bfloat16 NaNs on A6000."""
    from openpi.models import gemma

    if getattr(gemma.Module, "_piper_gemma_fp32", False):
        return
    original = gemma.Module

    def transformer(*args, **kwargs):
        kwargs["embed_dtype"] = "float32"
        return original(*args, **kwargs)

    transformer._piper_gemma_fp32 = True
    gemma.Module = transformer


def install_ema_alias_fix(train_module):
    """Break params/ema_params buffer aliasing in init_train_state for donate_argnums=(1,)."""
    import jax

    original_init = train_module.init_train_state

    def init_train_state(config, init_rng, mesh, *, resume):
        state, state_sharding = original_init(config, init_rng, mesh, resume=resume)
        if not resume and state.ema_params is not None:
            state = replace(
                state,
                ema_params=jax.tree.map(lambda x: x.copy() if hasattr(x, "copy") else x, state.ema_params),
            )
        return state, state_sharding

    train_module.init_train_state = init_train_state
    return original_init


def build_config(args, *, for_training: bool = False):
    """Construct an OpenPI full fine-tuning TrainConfig for RTX A6000 and 14-dim PiPER control."""
    if args.model_dtype != "float32" and getattr(args, "gemma_fp32", False):
        install_gemma_fp32()

    from flax import nnx
    from openpi.models.pi0_config import Pi0Config
    from openpi.shared.nnx_utils import PathRegex
    from openpi.training import config, optimizer, weight_loaders

    action_horizon = getattr(args, "action_horizon", HORIZON)
    model = Pi0Config(
        pi05=True,
        dtype=args.model_dtype,
        action_dim=32,
        action_horizon=action_horizon,
        discrete_state_input=True,
    )
    # Freeze language-side Gemma 2B (including text token embedding), while full-training
    # the SigLIP vision encoder, Action Expert Gemma 300M (*_1), and action/time projections.
    freeze_filter = nnx.All(
        nnx.Param,
        PathRegex(r"PaliGemma/llm/.*"),
        nnx.Not(PathRegex(r"PaliGemma/llm/.*_1(?:/.*)?")),
    )
    warmup_steps, decay_steps, peak_lr, decay_lr = resolve_schedule(
        args.steps, args.warmup_steps, args.peak_lr, args.decay_lr
    )
    ema_decay = None if args.ema_decay <= 0 else args.ema_decay
    action_space = args.action_space
    preset = EXPERIMENT_PRESETS.get(getattr(args, "preset", None))
    # The serving helper also parses a "train" command to restore a checkpoint.
    # Only the dataset entry point opts into the extra transform.
    wrist_seed = args.seed if for_training and args.preset in WRIST_AUG_PRESETS else None

    return config.TrainConfig(
        name=experiment_config_name(args),
        project_name=preset.project_name if preset else "rollio_piper_book_cup",
        exp_name=args.exp_name,
        model=model,
        data=config.SimpleDataConfig(
            repo_id=experiment_repo_id(args),
            base_config=config.DataConfig(prompt_from_task=True, action_sequence_keys=("action",)),
            data_transforms=lambda _: build_data_transforms(action_space, wrist_seed=wrist_seed),
        ),
        weight_loader=weight_loaders.CheckpointWeightLoader(str(args.base_params)),
        freeze_filter=freeze_filter,
        ema_decay=ema_decay,
        assets_base_dir=str(STORAGE / "assets"),
        checkpoint_base_dir=str(STORAGE / "checkpoints"),
        batch_size=args.batch_size,
        fsdp_devices=args.fsdp_devices,
        num_workers=args.workers,
        seed=args.seed,
        num_train_steps=args.steps,
        lr_schedule=optimizer.CosineDecaySchedule(
            warmup_steps=warmup_steps,
            peak_lr=peak_lr,
            decay_steps=decay_steps,
            decay_lr=decay_lr,
        ),
        optimizer=optimizer.AdamW(clip_gradient_norm=1.0),
        log_interval=20,
        save_interval=args.save_interval,
        keep_period=args.keep_period,
        wandb_enabled=args.wandb,
        resume=args.resume,
        overwrite=args.overwrite,
    )


def run_check(cfg, *, check_wrist: bool = False):
    """Verify transformed sample shapes, discrete state tokenization, round-trip, and DataLoader."""
    from openpi import transforms
    from openpi.training import data_loader

    horizon = cfg.model.action_horizon
    dc = cfg.data.create(cfg.assets_dirs, cfg.model)
    raw_dataset = data_loader.create_torch_dataset(dc, horizon, cfg.model)
    dataset = data_loader.transform_dataset(raw_dataset, dc)

    for index in (0, len(dataset) // 2, len(dataset) - 1):
        item = dataset[index]
        if item["state"].shape != (32,) or item["actions"].shape != (horizon, 32):
            raise ValueError(f"Unexpected model tensor shapes at sample {index}")
        if not np.isfinite(item["state"]).all() or not np.isfinite(item["actions"]).all():
            raise ValueError(f"Non-finite normalized values at sample {index}")
        if not np.allclose(item["state"][STATE_DIM:], 0.0) or not np.allclose(
            item["actions"][:, ACTION_DIM_MODEL:], 0.0
        ):
            raise ValueError(f"Expected zero-padded tail dimensions at sample {index}")
        for view in CAMERA_KEYS:
            img = item["image"][view]
            if img.shape != (224, 224, 3) or not np.isfinite(img).all():
                raise ValueError(f"Invalid image tensor for {view} at sample {index}")
        prompt_mask = np.asarray(item["tokenized_prompt_mask"], dtype=bool)
        active_tokens = int(prompt_mask.sum())
        if active_tokens == 0 or active_tokens >= len(prompt_mask):
            raise ValueError(
                f"Unexpected tokenized_prompt_mask count {active_tokens}/{len(prompt_mask)} at sample {index}"
            )

    input_fn = transforms.compose(dc.data_transforms.inputs)
    output_fn = transforms.compose(dc.data_transforms.outputs)

    # Verify inference input compatibility (HWC uint8 images, 14d flat state, no action key).
    raw_sample = raw_dataset[0]
    live_obs = {
        "state": pack_state(raw_sample),
        "prompt": raw_sample["prompt"],
        **{key: parse_image(raw_sample[key]) for key in CAMERA_KEYS.values()},
    }
    infer_in = input_fn(live_obs)
    if infer_in["state"].shape != (STATE_DIM,) or "actions" in infer_in:
        raise ValueError("Inference input transform failed on live-style observation")
    for view in CAMERA_KEYS:
        if infer_in["image"][view].dtype != np.uint8 or infer_in["image"][view].shape[-1] != 3:
            raise ValueError(f"Live image transform produced unexpected format for {view}")
        np.testing.assert_array_equal(infer_in["image"][view], live_obs[CAMERA_KEYS[view]])

    if check_wrist:
        clean = transforms.compose(build_data_transforms("delta").inputs)(raw_sample)
        changed = 0
        for _ in range(32):
            augmented = input_fn(raw_sample)
            for key in ("state", "actions", "prompt"):
                np.testing.assert_array_equal(augmented[key], clean[key])
            for view in ("base_0_rgb", "left_wrist_0_rgb"):
                np.testing.assert_array_equal(augmented["image"][view], clean["image"][view])
            right = augmented["image"]["right_wrist_0_rgb"]
            changed += int(not np.array_equal(right, clean["image"]["right_wrist_0_rgb"]))
        if not 0 < changed < 32:
            raise ValueError(f"Expected both clean and augmented right wrist images, got {changed}/32 changed")
        print(f"Wrist check passed: {changed}/32 right images changed, other views, labels and live inputs unchanged")

    # Verify train-input -> model-output -> inference-output round-trip matches 14-dim ground truth.
    train_in = input_fn(raw_sample)
    padded_actions = np.zeros((horizon, 32), dtype=np.float32)
    padded_actions[:, :ACTION_DIM_MODEL] = train_in["actions"]
    round_trip = output_fn({"state": train_in["state"], "actions": padded_actions})
    expected_abs = slice_action(raw_sample["action"])
    if not np.allclose(round_trip["actions"], expected_abs, atol=1e-5):
        raise ValueError("Delta/Absolute round-trip mismatch against ground-truth 14-dim action")

    # Verify PyTorch spawn DataLoader pickling and PyAV decoding for 1 batch.
    check_cfg = replace(cfg, batch_size=min(cfg.batch_size, 4), fsdp_devices=1)
    loader = data_loader.create_data_loader(check_cfg, shuffle=False, num_batches=1)
    obs_batch, act_batch = next(iter(loader))
    if act_batch.shape != (check_cfg.batch_size, horizon, 32):
        raise ValueError(f"Unexpected DataLoader action batch shape: {act_batch.shape}")
    if obs_batch.state.shape != (check_cfg.batch_size, 32):
        raise ValueError(f"Unexpected DataLoader state batch shape: {obs_batch.state.shape}")

    print(
        f"OpenPI check passed [{cfg.name}]: state (32,), actions ({horizon}, 32), "
        f"3 RGB views (224, 224, 3), delta/inference round-trip OK, "
        f"DataLoader batch ({check_cfg.batch_size}, {horizon}, 32) OK"
    )


def resolve_preset_args(parser, args, *, default_exp_name: str):
    """Apply optional --preset defaults while rejecting conflicting explicit overrides."""
    preset = EXPERIMENT_PRESETS[args.preset] if args.preset is not None else None
    if args.action_horizon is None:
        args.action_horizon = preset.action_horizon if preset is not None else HORIZON
    elif preset is not None and args.action_horizon != preset.action_horizon:
        parser.error(
            f"--action-horizon {args.action_horizon} conflicts with --preset {args.preset} "
            f"(expected {preset.action_horizon})"
        )
    if args.action_space is None:
        args.action_space = preset.action_space if preset is not None else "delta"
    elif preset is not None and args.action_space != preset.action_space:
        parser.error(
            f"--action-space {args.action_space} conflicts with --preset {args.preset} "
            f"(expected {preset.action_space})"
        )
    if args.exp_name is None:
        args.exp_name = preset.exp_name if preset is not None else default_exp_name
    if preset and preset.fix_exp_name and args.exp_name != preset.exp_name:
        parser.error(f"--exp-name is fixed for --preset {args.preset}")
    if preset and preset.dataset_root is not None:
        if args.dataset_root is not None and args.dataset_root.resolve() != preset.dataset_root.resolve():
            parser.error(f"--preset {args.preset} requires --dataset-root {preset.dataset_root}")
        args.dataset_root = preset.dataset_root
    elif args.preset in ALIGNED_PRESETS:
        if args.exp_name != preset.exp_name:
            parser.error("Aligned experiment names are fixed to prevent mixing checkpoints")
        if args.dataset_root is None:
            args.dataset_root = ALIGNED_ROOT
        if args.dataset_root.name != ALIGNED_ROOT.name:
            parser.error("Aligned experiments require the aligned-v21 dataset")
    elif args.dataset_root is None:
        args.dataset_root = DEFAULT_DATASET_ROOT
    elif args.dataset_root.name == ALIGNED_ROOT.name:
        parser.error("Use an aligned preset for aligned-v21 data")
    elif args.dataset_root.resolve() == WATER_ROOT.resolve():
        parser.error("Use --preset ww-water-h50 for the ww_water dataset")
    elif args.dataset_root.resolve() == WATER_TRIMMED_ROOT.resolve():
        parser.error("Use --preset ww-water-h50-trimmed for the ww_water_trimmed dataset")
    if hasattr(args, "steps") and args.steps is None:
        args.steps = (preset.default_steps if preset else None) or 25_000
    if hasattr(args, "save_interval") and args.save_interval is None:
        args.save_interval = preset.save_interval if preset is not None else 2_000
    if hasattr(args, "keep_period") and args.keep_period is None:
        args.keep_period = preset.keep_period if preset is not None else 5_000
    return args


def parse_args(argv=None):
    """Parse CLI arguments with full fine-tuning defaults for RTX A6000."""
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("command", choices=("norm", "check", "train"))
    parser.add_argument("--preset", choices=tuple(EXPERIMENT_PRESETS), default=None)
    parser.add_argument("--action-space", choices=("delta", "absolute"), default=None)
    parser.add_argument("--action-horizon", type=int, default=None)
    parser.add_argument("--dataset-root", type=Path)
    parser.add_argument("--stop-at-fork", action="store_true")
    parser.add_argument("--openpi-root", type=Path, default=DEFAULT_OPENPI_ROOT)
    parser.add_argument("--vendor-root", type=Path, default=DEFAULT_VENDOR_ROOT)
    parser.add_argument("--base-params", type=Path, default=STORAGE / "models/pi05_base/params")
    parser.add_argument("--exp-name", default=None)
    parser.add_argument("--steps", type=int, default=None)
    parser.add_argument("--batch-size", type=int, default=16)
    parser.add_argument("--warmup-steps", type=int, default=1_000)
    parser.add_argument("--peak-lr", type=float, default=2e-5)
    parser.add_argument("--decay-lr", type=float, default=2e-6)
    parser.add_argument("--ema-decay", type=float, default=0.0)
    parser.add_argument("--model-dtype", choices=("float32", "bfloat16"), default="float32")
    parser.add_argument("--gemma-fp32", action=argparse.BooleanOptionalAction, default=True)
    parser.add_argument("--fsdp-devices", type=int, default=1)
    parser.add_argument("--workers", type=int, default=4)
    parser.add_argument("--seed", type=int, default=42)
    parser.add_argument("--save-interval", type=int, default=None)
    parser.add_argument("--keep-period", type=int, default=None)
    parser.add_argument("--wandb", action="store_true")
    parser.add_argument("--resume", action="store_true")
    parser.add_argument("--overwrite", action="store_true")
    args = parser.parse_args(argv)
    resolve_preset_args(parser, args, default_exp_name="seed42")
    if args.stop_at_fork and (args.preset != "h50-aligned" or args.command != "train"):
        parser.error("--stop-at-fork requires train --preset h50-aligned")
    if args.preset in ("ww-water-h50", "ww-water-h50-trimmed", *WRIST_AUG_PRESETS):
        steps = EXPERIMENT_PRESETS[args.preset].default_steps
        if args.steps != steps or args.overwrite:
            parser.error(f"{args.preset} requires {steps} scheduled steps and no overwrite")
    if args.preset in ALIGNED_PRESETS:
        if args.steps != 25_000 or args.overwrite:
            parser.error("Aligned runs require 25000 scheduled steps and no overwrite")
        if args.preset == "h50-trained-rtc" and args.command == "train" and not args.resume:
            parser.error("Training RTC requires --resume from the common checkpoint")

    if not re.fullmatch(r"[A-Za-z0-9][A-Za-z0-9_-]*", args.exp_name):
        parser.error("--exp-name accepts letters, digits, underscores and hyphens")
    if args.resume and args.overwrite:
        parser.error("--resume and --overwrite cannot be used together")
    if min(args.action_horizon, args.steps, args.batch_size, args.fsdp_devices, args.save_interval, args.keep_period) < 1:
        parser.error("action-horizon, steps, batch-size, fsdp-devices, save-interval and keep-period must be positive")
    if args.workers < 0 or args.ema_decay < 0 or args.warmup_steps < 0:
        parser.error("workers, ema-decay and warmup-steps must be nonnegative")
    if args.peak_lr <= 0 or args.decay_lr <= 0:
        parser.error("peak-lr and decay-lr must be positive")
    return args


def run_aligned(train, cfg, args):
    """Keep the original optimizer schedule and restore the full state in both branches."""
    if args.stop_at_fork:
        cfg = replace(cfg, num_train_steps=FORK_STEP + 1)
    if args.preset == "h50-trained-rtc":
        from piper_training_rtc import install_training_rtc

        install_training_rtc()
    if args.resume:
        steps = [int(p.name) for p in cfg.checkpoint_dir.iterdir() if p.is_dir() and p.name.isdecimal()]
        start = max(steps) + 1
        if start >= cfg.num_train_steps or (not args.stop_at_fork and start <= FORK_STEP):
            raise ValueError(f"Invalid resume point {start} for {args.preset}")
    else:
        start = 0
    original_loader = train._data_loader.create_data_loader

    def loader(config, **kwargs):
        # Orbax does not serialize the Torch sampler. Use a fresh, identical shuffle
        # for both suffixes, without changing the model's seed or per-step PRNG.
        return original_loader(replace(config, seed=config.seed + start), **kwargs)

    def verify_step(state, info, batch, step):
        if not bool(info["update_accepted"]) or int(state.step) != step + 1:
            raise FloatingPointError(f"Rejected update at {step}: {info}")
        if step == start:
            import hashlib

            digest = hashlib.sha256(np.asarray(batch[1]).tobytes()).hexdigest()
            print(f"FIRST_UPDATE step={step} loss={float(info['loss'])} actions_sha256={digest}", flush=True)

    started = False

    def verify_start(state, step):
        nonlocal started
        if not started and step != start:
            raise RuntimeError(f"Expected restored step {start}, got {step}")
        started = True

    train._data_loader.create_data_loader = loader
    train.step_callback = verify_step
    train.validation_callback = verify_start
    try:
        train.main(cfg)
        print(f"TRAIN_COMPLETE {args.preset} {cfg.num_train_steps}", flush=True)
    finally:
        train._data_loader.create_data_loader = original_loader
        train.step_callback = train.validation_callback = None


def run_wrist_resume(train, cfg):
    """Resume the 15k run with the same seeded shuffle and per-worker image draws."""
    # OpenPI saves after the update at zero-based `step`. Orbax restores the optimizer
    # and step counter, but not the PyTorch sampler or worker RNGs. Consume the same
    # batches in order without issuing extra optimizer updates.
    steps = [int(p.name) for p in cfg.checkpoint_dir.iterdir()
             if p.name.isdecimal() and (p / "_CHECKPOINT_METADATA").is_file()]
    if not steps or max(steps) + 1 >= cfg.num_train_steps:
        raise ValueError(f"No unfinished checkpoint in {cfg.checkpoint_dir}")
    start = max(steps) + 1
    create = train._data_loader.create_data_loader
    previous_callback = train.validation_callback

    class ResumedLoader:
        def __init__(self, config, **kwargs):
            self.loader = create(config, **kwargs)

        def data_config(self):
            return self.loader.data_config()

        def __iter__(self):
            print(f"Replaying {start} batches to restore the data stream", flush=True)
            return islice(self.loader, start, None)

    first = True

    def check_restore(state, step):
        nonlocal first
        if first:
            if step != start:
                raise RuntimeError(f"Expected restored step {start}, got {step}")
            print(f"Restored train state at {step}, total steps={cfg.num_train_steps}", flush=True)
            first = False
        if previous_callback is not None:
            previous_callback(state, step)

    train._data_loader.create_data_loader = ResumedLoader
    train.validation_callback = check_restore
    try:
        train.main(cfg)
    finally:
        train._data_loader.create_data_loader = create
        train.validation_callback = previous_callback


def main():
    args = parse_args()
    os.environ.setdefault("HF_HUB_OFFLINE", "1")
    os.environ.setdefault("HF_DATASETS_OFFLINE", "1")
    os.environ.setdefault("HF_HUB_DISABLE_TELEMETRY", "1")
    os.environ.setdefault("TOKENIZERS_PARALLELISM", "false")
    os.environ.setdefault("NUMPY_MADVISE_HUGEPAGE", "0")

    root = args.dataset_root.resolve()
    preset = EXPERIMENT_PRESETS.get(args.preset)
    info = verify_metadata(root, expected_prompt=preset.default_prompt if preset else None)
    configure_python_paths(args.openpi_root, args.vendor_root)

    name = experiment_config_name(args)
    repo_id = experiment_repo_id(args)
    expected_size = preset.expected_size if preset else None
    if args.preset in ALIGNED_PRESETS:
        expected_size = (100, 153049)
    if expected_size and (info["total_episodes"], info["total_frames"]) != expected_size:
        raise ValueError(f"Unexpected dataset size for {args.preset}, expected {expected_size}")
    norm_dir = STORAGE / "assets" / name / repo_id
    if args.command == "norm":
        if expected_size and (norm_dir / "norm_stats.json").exists():
            raise FileExistsError(norm_dir)
        write_norm_stats(root, info, norm_dir, args.action_space, action_horizon=args.action_horizon)
        return
    if not (norm_dir / "norm_stats.json").is_file():
        horizon_flag = f" --action-horizon {args.action_horizon}" if args.action_horizon != HORIZON else ""
        flags = f"--preset {args.preset}" if args.preset else f"--action-space {args.action_space}{horizon_flag}"
        raise SystemExit(
            f"Missing {norm_dir / 'norm_stats.json'}. "
            f"Run 'norm {flags}' first."
        )

    from openpi import transforms
    from openpi.training import data_loader

    cfg = build_config(args, for_training=True)
    if args.preset in WRIST_AUG_PRESETS:
        print(f"Right wrist augmentation enabled before resize, seed={args.seed}", flush=True)
    original_loader = data_loader.create_torch_dataset

    def create_torch_dataset(data_config, action_horizon, model_config):
        if data_config.repo_id == repo_id:
            dataset = open_dataset(root, info, action_horizon, repo_id=repo_id)
            if len(dataset) != info["total_frames"]:
                raise ValueError(f"Expected {info['total_frames']} samples, got {len(dataset)}")
            return data_loader.TransformedDataset(
                dataset,
                [transforms.PromptFromLeRobotTask(dataset.meta.tasks)],
            )
        return original_loader(data_config, action_horizon, model_config)

    data_loader.create_torch_dataset = create_torch_dataset
    try:
        if args.command == "check":
            run_check(cfg, check_wrist=args.preset in WRIST_AUG_PRESETS)
            return

        import jax
        from scripts import train

        if not args.resume and not args.base_params.is_dir():
            raise SystemExit(f"Base checkpoint parameters are missing: {args.base_params}")
        if jax.default_backend() != "gpu":
            raise SystemExit("The train command requires a CUDA-enabled JAX environment")
        num_devices = jax.device_count()
        if num_devices % args.fsdp_devices or args.batch_size % num_devices:
            raise SystemExit(
                f"FSDP devices ({args.fsdp_devices}) must divide GPU count ({num_devices}), "
                f"and batch size ({args.batch_size}) must divide across GPUs"
            )
        original_init_train_state = install_ema_alias_fix(train)
        try:
            logging.basicConfig(level=logging.INFO)
            if args.preset in ALIGNED_PRESETS:
                run_aligned(train, cfg, args)
            elif args.preset == WRIST_AUG_15K_PRESET and args.resume:
                run_wrist_resume(train, cfg)
            else:
                train.main(cfg)
        finally:
            train.init_train_state = original_init_train_state
    finally:
        data_loader.create_torch_dataset = original_loader


if __name__ == "__main__":
    main()
