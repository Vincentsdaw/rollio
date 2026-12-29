"""Tests for isolated horizon=30 and horizon=50 PiPER Pi0.5 experiment configurations."""

from contextlib import redirect_stderr
import io
import json
from pathlib import Path
import sys
from tempfile import TemporaryDirectory
from types import SimpleNamespace
import unittest
from unittest.mock import MagicMock, patch

import numpy as np

from scripts import serve_piper_pi05_book_cup as serve_mod
from scripts import train_piper_pi05_book_cup as train_mod


WATER_PROMPT = "Pick up the mineral water bottle on the table and pour water into the cup"
WATER_ROOT = train_mod.STORAGE / "datasets/piper/ww_water"
WATER_NAME = "pi05_rollio_piper_ww_water_v1_full_delta_h50"
WATER_EXP = "full_delta_h50_ww_water_fp32_20k_seed42"
WATER_REPO = "rollio/piper_ww_water_v1"


class TrainingExperimentConfigTests(unittest.TestCase):
    def test_wrist_15k_extends_schedule_and_keeps_each_checkpoint(self):
        preset = train_mod.WRIST_AUG_15K_PRESET
        for cmd in ("check", "train", "norm"):
            short = train_mod.parse_args([cmd, "--preset", train_mod.WRIST_AUG_PRESET])
            extended = train_mod.parse_args([cmd, "--preset", preset])
            self.assertEqual(vars(extended), {
                **vars(short), "steps": 15_000, "save_interval": 3000, "keep_period": 3000,
                "preset": preset, "exp_name": "full_delta_h50_ww_water_trimmed_wrist_aug_fp32_15k_seed42",
            })
            self.assertEqual(train_mod.experiment_repo_id(extended), train_mod.experiment_repo_id(short))
            self.assertNotEqual(train_mod.experiment_config_name(extended), train_mod.experiment_config_name(short))
        serve = serve_mod.parse_args(["--preset", preset])
        self.assertEqual((serve.exp_name, serve.checkpoint_step, serve.prompt), (extended.exp_name, 14999, WATER_PROMPT))
        for override in (["--steps", "10000"], ["--exp-name", short.exp_name], ["--overwrite"]):
            with self.subTest(override=override), redirect_stderr(io.StringIO()), self.assertRaises(SystemExit):
                train_mod.parse_args(["train", "--preset", preset, *override])

    def test_wrist_resume_matches_next_batch_and_checks_restored_step(self):
        with TemporaryDirectory() as tmp:
            cfg = SimpleNamespace(checkpoint_dir=Path(tmp), num_train_steps=15_000)
            loader = MagicMock()
            loader.__iter__.return_value = range(105)
            create = MagicMock(return_value=loader)
            train = SimpleNamespace(_data_loader=SimpleNamespace(create_data_loader=create), validation_callback=None)
            with self.assertRaises(ValueError):
                train_mod.run_wrist_resume(train, cfg)
            for label in ("99", "3000.orbax-checkpoint-tmp-0", "6000"):
                path = cfg.checkpoint_dir / label
                path.mkdir()
                if label != "6000":
                    (path / "_CHECKPOINT_METADATA").touch()

            def run(config):
                data = train._data_loader.create_data_loader(config, shuffle=True)
                self.assertEqual(list(data), list(range(100, 105)))
                self.assertIs(data.data_config(), loader.data_config())
                train.validation_callback(None, 100)
                train.validation_callback(None, 1000)

            train.main = run
            train_mod.run_wrist_resume(train, cfg)
            create.assert_called_once_with(cfg, shuffle=True)
            train.main = lambda _: train.validation_callback(None, 99)
            with self.assertRaisesRegex(RuntimeError, "Expected restored step 100"):
                train_mod.run_wrist_resume(train, cfg)
            self.assertIs(train._data_loader.create_data_loader, create)
            self.assertIsNone(train.validation_callback)
            (cfg.checkpoint_dir / "14999").mkdir()
            (cfg.checkpoint_dir / "14999/_CHECKPOINT_METADATA").touch()
            with self.assertRaises(ValueError):
                train_mod.run_wrist_resume(train, cfg)

    def test_wrist_augmentation_inherits_trimmed_run_with_isolated_outputs(self):
        preset = "ww-water-h50-trimmed-wrist-aug"
        for command in ("check", "train", "norm"):
            base = train_mod.parse_args([command, "--preset", "ww-water-h50-trimmed"])
            wrist = train_mod.parse_args([command, "--preset", preset])
            self.assertEqual(train_mod.experiment_repo_id(wrist), train_mod.experiment_repo_id(base))
            self.assertEqual(
                train_mod.experiment_config_name(wrist), "pi05_rollio_piper_ww_water_trimmed_v1_wrist_aug_full_delta_h50"
            )
            self.assertEqual(wrist.exp_name, "full_delta_h50_ww_water_trimmed_wrist_aug_fp32_10k_seed42")
            self.assertEqual(vars(wrist), {**vars(base), "exp_name": wrist.exp_name, "preset": preset})
        serve = serve_mod.parse_args(["--preset", preset])
        self.assertEqual((serve.exp_name, serve.prompt, serve.checkpoint_step), (wrist.exp_name, WATER_PROMPT, 9999))
        for override in (["--steps", "20000"], ["--overwrite"], ["--exp-name", base.exp_name],
                         ["--dataset-root", str(WATER_ROOT)], ["--action-horizon", "30"]):
            with self.subTest(override=override), redirect_stderr(io.StringIO()), self.assertRaises(SystemExit):
                train_mod.parse_args(["train", "--preset", preset, *override])

    def test_trimmed_water_isolation_and_schedule(self):
        preset = "ww-water-h50-trimmed"
        root = WATER_ROOT.with_name("ww_water_trimmed")
        spec = train_mod.EXPERIMENT_PRESETS[preset]
        self.assertEqual(spec.expected_size, (50, 70_776))
        self.assertEqual(spec.default_prompt, WATER_PROMPT)
        self.assertEqual(spec.project_name, "rollio_piper_ww_water")
        for command in ("norm", "check", "train"):
            args = train_mod.parse_args([command, "--preset", preset])
            self.assertEqual(args.exp_name, "full_delta_h50_ww_water_trimmed_fp32_10k_seed42")
            self.assertEqual((args.dataset_root, args.action_horizon, args.action_space), (root, 50, "delta"))
            self.assertEqual((args.steps, args.save_interval, args.keep_period), (10_000, 1000, 2000))
            self.assertEqual((args.model_dtype, args.seed, args.batch_size), ("float32", 42, 16))
            self.assertEqual(train_mod.experiment_repo_id(args), "rollio/piper_ww_water_trimmed_v1")
            self.assertEqual(train_mod.experiment_config_name(args), "pi05_rollio_piper_ww_water_trimmed_v1_full_delta_h50")
        for override in (["--steps", "20000"], ["--overwrite"], ["--exp-name", WATER_EXP],
                         ["--dataset-root", str(WATER_ROOT)], ["--action-horizon", "30"]):
            with self.subTest(override=override), redirect_stderr(io.StringIO()), self.assertRaises(SystemExit):
                train_mod.parse_args(["train", "--preset", preset, *override])
        with redirect_stderr(io.StringIO()), self.assertRaises(SystemExit):
            train_mod.parse_args(["norm", "--dataset-root", str(root)])

    def test_water_defaults_and_legacy_isolation(self):
        for command in ("norm", "check", "train"):
            with self.subTest(command=command):
                args = train_mod.parse_args([command, "--preset", "ww-water-h50"])
                self.assertEqual((args.dataset_root, args.exp_name), (WATER_ROOT, WATER_EXP))
                self.assertEqual((args.action_horizon, args.action_space), (50, "delta"))
                self.assertEqual((args.steps, args.save_interval, args.keep_period), (20_000, 1_000, 5_000))
                self.assertEqual((args.model_dtype, args.ema_decay, args.seed), ("float32", 0.0, 42))
                self.assertFalse(args.resume or args.overwrite or args.stop_at_fork or args.wandb)
                self.assertEqual(train_mod.experiment_config_name(args), WATER_NAME)
                self.assertEqual(train_mod.experiment_repo_id(args), WATER_REPO)
                self.assertNotIn(args.preset, train_mod.ALIGNED_PRESETS)
        self.assertTrue(train_mod.parse_args(["train", "--preset", "ww-water-h50", "--resume"]).resume)
        for preset in (None, "h30", "h50", "h50-aligned", "h50-trained-rtc"):
            argv = ["check"] + (["--preset", preset] if preset else [])
            legacy = train_mod.parse_args(argv)
            self.assertEqual(legacy.steps, 25_000)
            self.assertEqual(train_mod.experiment_repo_id(legacy), "rollio/piper_book_cup_v1")
            self.assertNotEqual(train_mod.experiment_config_name(legacy), WATER_NAME)
            self.assertNotEqual(legacy.dataset_root, WATER_ROOT)

    def test_water_rejects_mixed_runs(self):
        for override in (
            ["--dataset-root", str(train_mod.DEFAULT_DATASET_ROOT)],
            ["--dataset-root", "/wrong/ww_water"],
            ["--exp-name", "other"],
            ["--action-horizon", "30"],
            ["--action-space", "absolute"],
            ["--steps", "25000"],
            ["--overwrite"],
            ["--stop-at-fork"],
        ):
            with self.subTest(override=override), redirect_stderr(io.StringIO()), self.assertRaises(SystemExit):
                train_mod.parse_args(["train", "--preset", "ww-water-h50", *override])
        with redirect_stderr(io.StringIO()), self.assertRaises(SystemExit):
            train_mod.parse_args(["norm", "--dataset-root", str(WATER_ROOT)])

    def test_water_norm_checks_counts_and_protects_stats(self):
        with (
            patch.object(sys, "argv", ["train.py", "norm", "--preset", "ww-water-h50"]),
            patch.object(train_mod, "configure_python_paths"),
            patch.object(train_mod, "verify_metadata") as verify,
            patch.object(train_mod, "write_norm_stats") as write,
            patch.object(Path, "exists", return_value=False) as exists,
        ):
            for episodes, frames in ((49, 74_209), (50, 74_208)):
                verify.return_value = {"total_episodes": episodes, "total_frames": frames}
                with self.assertRaisesRegex(ValueError, "dataset size"):
                    train_mod.main()
            write.assert_not_called()
            info = {"total_episodes": 50, "total_frames": 74_209}
            verify.return_value = info
            train_mod.main()
            verify.assert_called_with(WATER_ROOT, expected_prompt=WATER_PROMPT)
            norm_dir = train_mod.STORAGE / "assets" / WATER_NAME / WATER_REPO
            write.assert_called_once_with(WATER_ROOT, info, norm_dir, "delta", action_horizon=50)
            exists.return_value = True
            with self.assertRaises(FileExistsError):
                train_mod.main()
            write.assert_called_once()

    def test_water_dataset_uses_every_episode_and_original_action(self):
        lerobot = SimpleNamespace(CODEBASE_VERSION="v2.1", LeRobotDataset=lambda *args, **kw: (args, kw))
        with patch.dict(sys.modules, {"lerobot.common.datasets": SimpleNamespace(lerobot_dataset=lerobot)}):
            args, kw = train_mod.open_dataset(WATER_ROOT, {"total_episodes": 50}, 50, repo_id=WATER_REPO)
            legacy_args, _ = train_mod.open_dataset(train_mod.DEFAULT_DATASET_ROOT, {"total_episodes": 1}, 30)
        self.assertEqual(args, (WATER_REPO,))
        self.assertEqual(legacy_args, ("rollio/piper_book_cup_v1",))
        self.assertEqual(kw["root"], WATER_ROOT)
        self.assertEqual(kw["episodes"], list(range(50)))
        self.assertEqual(kw["delta_timestamps"], {"action": [i / 30 for i in range(50)]})
        raw = np.arange(32, dtype=np.float32).reshape(2, 16)
        sliced = train_mod.slice_action(raw)
        np.testing.assert_array_equal(sliced, np.delete(raw, [7, 15], axis=1))
        state = np.ones((2, 14), dtype=np.float32)
        actions = train_mod.compute_norm_arrays([(state, sliced)], "delta", 50)["actions"]
        tail = sliced[-1].copy()
        tail[[0, 1, 2, 3, 4, 5, 7, 8, 9, 10, 11, 12]] -= 1
        np.testing.assert_array_equal(actions[-50:], np.tile(tail, (50, 1)))

    def test_shared_h50_and_trained_branch(self):
        shared = train_mod.parse_args(["train", "--preset", "h50-aligned", "--stop-at-fork"])
        trained = train_mod.parse_args(["train", "--preset", "h50-trained-rtc", "--resume"])
        for args in (shared, trained):
            self.assertEqual((args.action_horizon, args.steps, args.save_interval, args.keep_period),
                             (50, 25000, 5000, 5000))
            self.assertEqual(args.dataset_root, train_mod.ALIGNED_ROOT)
            self.assertTrue(train_mod.experiment_config_name(args).endswith("_h50_aligned_v21"))
            server = serve_mod.parse_args(["--preset", args.preset])
            self.assertEqual((server.exp_name, server.dataset_root), (args.exp_name, args.dataset_root))
            self.assertEqual(server.rtc_prefix_mode, "trained" if args.resume else "soft")
        self.assertNotEqual(shared.exp_name, trained.exp_name)
        for fn, argv in (
            (train_mod.parse_args, ["train", "--preset", "h50-trained-rtc"]),
            (train_mod.parse_args, ["norm", "--preset", "h50-aligned", "--dataset-root", "old"]),
            (serve_mod.parse_args, ["--preset", "h50-trained-rtc", "--checkpoint-step", "20000"]),
            (serve_mod.parse_args, ["--preset", "h50-trained-rtc", "--rtc-prefix-mode", "soft"]),
            (serve_mod.parse_args, ["--preset", "h50-aligned", "--rtc-prefix-mode", "trained"]),
        ):
            with self.subTest(argv=argv), redirect_stderr(io.StringIO()), self.assertRaises(SystemExit):
                fn(argv)

    def test_defaults_preserve_existing_30_step_experiment(self):
        args = train_mod.parse_args(["train"])
        self.assertEqual(args.steps, 25_000)
        self.assertEqual(train_mod.experiment_repo_id(args), "rollio/piper_book_cup_v1")
        self.assertEqual(args.action_horizon, 30)
        self.assertEqual(args.action_space, "delta")
        self.assertEqual(args.exp_name, "seed42")
        self.assertEqual(
            train_mod.config_name(args.action_space, args.action_horizon),
            "pi05_rollio_piper_book_cup_v2_full_delta",
        )

        h30 = train_mod.parse_args(["train", "--preset", "h30"])
        self.assertEqual((h30.action_horizon, h30.action_space, h30.exp_name), (30, "delta", "full_delta_allfp32_1gpu_25k_seed42"))
        self.assertEqual((h30.save_interval, h30.keep_period), (2000, 5000))
        self.assertEqual(
            train_mod.config_name(h30.action_space, h30.action_horizon),
            "pi05_rollio_piper_book_cup_v2_full_delta",
        )

    def test_h50_preset_and_manual_horizon_isolate_config_and_exp_name(self):
        h50 = train_mod.parse_args(["norm", "--preset", "h50"])
        self.assertEqual(h50.action_horizon, 50)
        self.assertEqual(h50.action_space, "delta")
        self.assertEqual(h50.exp_name, "full_delta_h50_allfp32_1gpu_25k_seed42")
        self.assertEqual((h50.save_interval, h50.keep_period), (5000, 5000))
        self.assertEqual(
            train_mod.config_name(h50.action_space, h50.action_horizon),
            "pi05_rollio_piper_book_cup_v2_full_delta_h50",
        )

        # Explicit --save-interval still overrides preset defaults when desired.
        h50_custom_save = train_mod.parse_args(["train", "--preset", "h50", "--save-interval", "1000"])
        self.assertEqual((h50_custom_save.save_interval, h50_custom_save.keep_period), (1000, 5000))

        # Explicit --action-horizon 50 without --preset still isolates config_name from 30-step assets/checkpoints.
        manual = train_mod.parse_args(["train", "--action-horizon", "50", "--exp-name", "custom_h50"])
        self.assertEqual(manual.action_horizon, 50)
        self.assertEqual(manual.exp_name, "custom_h50")
        self.assertEqual(
            train_mod.config_name(manual.action_space, manual.action_horizon),
            "pi05_rollio_piper_book_cup_v2_full_delta_h50",
        )

    def test_conflicting_preset_overrides_fail(self):
        for argv, msg in (
            (["train", "--preset", "h50", "--action-horizon", "30"], "conflicts with --preset h50"),
            (["train", "--preset", "h50", "--action-space", "absolute"], "conflicts with --preset h50"),
            (["train", "--action-horizon", "0"], "must be positive"),
        ):
            with self.subTest(argv=argv), redirect_stderr(io.StringIO()) as err, self.assertRaises(SystemExit) as exc:
                train_mod.parse_args(argv)
            self.assertEqual(exc.exception.code, 2)
            self.assertIn(msg, err.getvalue())

    def test_compute_norm_arrays_respects_horizon_and_delta_mask(self):
        ep_state = np.arange(5 * 14, dtype=np.float32).reshape(5, 14) / 100.0
        ep_action = np.arange(5 * 14, dtype=np.float32).reshape(5, 14) / 10.0
        out30 = train_mod.compute_norm_arrays([(ep_state, ep_action)], "delta", action_horizon=30)
        out50 = train_mod.compute_norm_arrays([(ep_state, ep_action)], "delta", action_horizon=50)
        self.assertEqual(out30["state"].shape, (5, 14))
        self.assertEqual(out30["actions"].shape, (5 * 30, 14))
        self.assertEqual(out50["actions"].shape, (5 * 50, 14))
        # Row 0 step 49 clamps to final action frame (index 4); arm joints subtract state, grippers stay absolute.
        row0_step49 = out50["actions"][49]
        np.testing.assert_allclose(row0_step49[0:6], ep_action[4, 0:6] - ep_state[0, 0:6])
        np.testing.assert_allclose(row0_step49[6], ep_action[4, 6])
        np.testing.assert_allclose(row0_step49[7:13], ep_action[4, 7:13] - ep_state[0, 7:13])
        np.testing.assert_allclose(row0_step49[13], ep_action[4, 13])

    def test_build_config_separates_h30_h50_and_water_paths(self):
        fake_pi0_calls = []

        def fake_pi0_config(**kwargs):
            fake_pi0_calls.append(kwargs)
            return SimpleNamespace(**kwargs)

        def fake_train_config(**kwargs):
            return SimpleNamespace(
                **kwargs,
                checkpoint_dir=f"{kwargs['checkpoint_base_dir']}/{kwargs['name']}/{kwargs['exp_name']}",
            )

        openpi_models_pi0_config = SimpleNamespace(Pi0Config=fake_pi0_config)
        openpi_models = SimpleNamespace(pi0_config=openpi_models_pi0_config)
        openpi_shared_nnx_utils = SimpleNamespace(PathRegex=lambda p: p)
        openpi_shared = SimpleNamespace(nnx_utils=openpi_shared_nnx_utils)
        openpi_training_config = SimpleNamespace(
            TrainConfig=fake_train_config,
            SimpleDataConfig=lambda **kw: kw,
            DataConfig=lambda **kw: kw,
        )
        openpi_training_optimizer = SimpleNamespace(
            CosineDecaySchedule=lambda **kw: kw,
            AdamW=lambda **kw: kw,
        )
        openpi_training_weight_loaders = SimpleNamespace(CheckpointWeightLoader=lambda p: p)
        openpi_training = SimpleNamespace(
            config=openpi_training_config,
            optimizer=openpi_training_optimizer,
            weight_loaders=openpi_training_weight_loaders,
        )
        fake_openpi = {
            "flax": SimpleNamespace(nnx=SimpleNamespace(Param="Param", All=lambda *a: a, Not=lambda x: x)),
            "openpi": SimpleNamespace(models=openpi_models, shared=openpi_shared, training=openpi_training),
            "openpi.models": openpi_models,
            "openpi.models.pi0_config": openpi_models_pi0_config,
            "openpi.shared": openpi_shared,
            "openpi.shared.nnx_utils": openpi_shared_nnx_utils,
            "openpi.training": openpi_training,
            "openpi.training.config": openpi_training_config,
            "openpi.training.optimizer": openpi_training_optimizer,
            "openpi.training.weight_loaders": openpi_training_weight_loaders,
        }
        with patch.dict(sys.modules, fake_openpi):
            cfg30 = train_mod.build_config(train_mod.parse_args(["train", "--preset", "h30"]))
            cfg50 = train_mod.build_config(train_mod.parse_args(["train", "--preset", "h50"]))
            water = train_mod.build_config(train_mod.parse_args(["train", "--preset", "ww-water-h50"]))
            augmented = train_mod.parse_args(["train", "--preset", train_mod.WRIST_AUG_PRESET])
            extended = train_mod.parse_args(["train", "--preset", train_mod.WRIST_AUG_15K_PRESET, "--resume"])
            extended_cfg = train_mod.build_config(extended, for_training=True)
            self.assertEqual(extended_cfg.lr_schedule, {
                "warmup_steps": 1_000, "decay_steps": 15_000, "peak_lr": 2e-5, "decay_lr": 2e-6,
            })
            self.assertEqual((extended_cfg.num_train_steps, extended_cfg.save_interval, extended_cfg.keep_period),
                             (15_000, 3_000, 3_000))
            self.assertTrue(extended_cfg.resume)
            trimmed = train_mod.parse_args(["train", "--preset", "ww-water-h50-trimmed"])
            with patch.object(train_mod, "build_data_transforms") as transforms:
                for args, for_training, expected in (
                    (augmented, True, 42), (augmented, False, None), (trimmed, True, None),
                    (extended, True, 42), (extended, False, None),
                ):
                    cfg = train_mod.build_config(args, for_training=for_training)
                    cfg.data["data_transforms"](cfg.model)
                    transforms.assert_called_with("delta", wrist_seed=expected)

        self.assertEqual(water.name, WATER_NAME)
        self.assertEqual(water.checkpoint_dir, f"{train_mod.STORAGE}/checkpoints/{WATER_NAME}/{WATER_EXP}")
        self.assertEqual(water.assets_base_dir, str(train_mod.STORAGE / "assets"))
        self.assertEqual(water.data["repo_id"], WATER_REPO)
        self.assertEqual(water.data["base_config"], {"prompt_from_task": True, "action_sequence_keys": ("action",)})
        self.assertEqual(water.weight_loader, str(train_mod.STORAGE / "models/pi05_base/params"))
        self.assertEqual((water.model.pi05, water.model.dtype, water.model.action_horizon), (True, "float32", 50))
        self.assertEqual((water.batch_size, water.fsdp_devices, water.num_workers, water.seed), (16, 1, 4, 42))
        self.assertEqual((water.num_train_steps, water.save_interval, water.keep_period), (20_000, 1_000, 5_000))
        self.assertIsNone(water.ema_decay)
        self.assertEqual(water.freeze_filter, cfg50.freeze_filter)
        self.assertEqual(water.optimizer, {"clip_gradient_norm": 1.0})
        self.assertEqual(
            water.lr_schedule, {"warmup_steps": 1_000, "decay_steps": 20_000, "peak_lr": 2e-5, "decay_lr": 2e-6}
        )
        self.assertEqual(cfg50.data["repo_id"], "rollio/piper_book_cup_v1")
        self.assertNotEqual(cfg50.project_name, water.project_name)
        self.assertEqual(cfg30.model.action_horizon, 30)
        self.assertEqual(cfg50.model.action_horizon, 50)
        self.assertEqual((cfg30.save_interval, cfg30.keep_period), (2000, 5000))
        self.assertEqual((cfg50.save_interval, cfg50.keep_period), (5000, 5000))
        self.assertEqual(cfg30.name, "pi05_rollio_piper_book_cup_v2_full_delta")
        self.assertEqual(cfg50.name, "pi05_rollio_piper_book_cup_v2_full_delta_h50")
        self.assertNotEqual(cfg30.checkpoint_dir, cfg50.checkpoint_dir)
        self.assertEqual(
            cfg50.checkpoint_dir,
            f"{train_mod.STORAGE}/checkpoints/pi05_rollio_piper_book_cup_v2_full_delta_h50/full_delta_h50_allfp32_1gpu_25k_seed42",
        )


class ServeArgConfigTests(unittest.TestCase):
    def test_trimmed_water_serving_and_client_match(self):
        args = serve_mod.parse_args(["--preset", "ww-water-h50-trimmed"])
        self.assertEqual((args.checkpoint_step, args.action_horizon, args.prompt), (9999, 50, WATER_PROMPT))
        self.assertEqual(args.dataset_root, WATER_ROOT.with_name("ww_water_trimmed"))
        self.assertEqual(serve_mod.train_mod.experiment_repo_id(args), "rollio/piper_ww_water_trimmed_v1")
        path = Path(__file__).resolve().parents[2] / "config/piper-pi05-ww-water-h50-trimmed.json"
        self.assertEqual(json.loads(path.read_text()), dict(policy_url="ws://127.0.0.1:18012",
                         exp_name=args.exp_name, profile=args.preset, prompt=args.prompt, checkpoint_step=9999))

    def test_water_defaults_match_client_profile(self):
        args = serve_mod.parse_args(["--preset", "ww-water-h50"])
        self.assertEqual((args.prompt, args.dataset_root, args.exp_name), (WATER_PROMPT, WATER_ROOT, WATER_EXP))
        self.assertEqual((args.action_horizon, args.checkpoint_step, args.rtc_prefix_mode), (50, 19_999, "soft"))
        self.assertEqual(serve_mod.train_mod.experiment_repo_id(args), WATER_REPO)
        path = Path(__file__).resolve().parents[2] / "config/piper-pi05-ww-water-h50.json"
        self.assertEqual(json.loads(path.read_text()), {
            "exp_name": args.exp_name, "prompt": args.prompt, "checkpoint_step": args.checkpoint_step,
            "profile": args.preset, "policy_url": "ws://127.0.0.1:18012",
        })
        custom = serve_mod.parse_args(["--preset", args.preset, "--prompt", "Custom", "--checkpoint-step", "5000"])
        self.assertEqual((custom.prompt, custom.checkpoint_step), ("Custom", 5_000))
        for override in (["--rtc-prefix-mode", "trained"], ["--prompt", " "], ["--dataset-root", "old"],
                         ["--exp-name", "other"]):
            with self.subTest(override=override), redirect_stderr(io.StringIO()), self.assertRaises(SystemExit):
                serve_mod.parse_args(["--preset", args.preset, *override])
        for preset in ("h30", "h50", "h50-aligned", "h50-trained-rtc"):
            legacy = serve_mod.parse_args(["--preset", preset])
            self.assertEqual((legacy.prompt, legacy.checkpoint_step), (serve_mod.PROMPT, 24_999))

    def test_water_policy_loads_checkpoint_stats_and_eval_opens_water_repo(self):
        args = serve_mod.parse_args(["--preset", "ww-water-h50", "--no-rtc"])
        ckpt = train_mod.STORAGE / "checkpoints" / WATER_NAME / WATER_EXP
        cfg = MagicMock(checkpoint_dir=ckpt)
        cfg.model.action_horizon = 50
        jax = MagicMock()
        jax.tree_util.tree_flatten_with_path.return_value = ([], None)
        training = MagicMock()
        modules = {
            "jax": jax, "openpi": MagicMock(), "openpi.models": MagicMock(),
            "openpi.policies.policy": MagicMock(), "openpi.training": training,
        }
        with (
            patch.dict(sys.modules, modules),
            patch.object(serve_mod.train_mod, "build_config", return_value=cfg) as build,
            patch.object(Path, "is_dir", return_value=True),
            patch("builtins.print"),
        ):
            serve_mod.build_policy(args)
            self.assertEqual(build.call_args.args[0].preset, "ww-water-h50")
            training.checkpoints.load_norm_stats.assert_called_once_with(ckpt / "19999/assets", WATER_REPO)
            # Stop before decoding videos, after checking the arguments to the LeRobot reader.
            info = {"total_episodes": 50, "total_frames": 74_209}
            with (
                patch.object(serve_mod.train_mod, "verify_metadata", return_value=info),
                patch.object(serve_mod.train_mod, "open_dataset", side_effect=FileNotFoundError) as reader,
                self.assertRaises(FileNotFoundError),
            ):
                serve_mod.run_eval(args, SimpleNamespace(metadata={"action_horizon": 50}))
            reader.assert_called_once_with(WATER_ROOT, info, 50, repo_id=WATER_REPO)

    def test_task_prompt_override(self):
        self.assertEqual(serve_mod.parse_args([]).prompt, serve_mod.PROMPT)
        args = serve_mod.parse_args(["--prompt", "New training instruction"])
        self.assertEqual(serve_mod.make_synthetic_probe(args.prompt)["prompt"], "New training instruction")

    def test_serve_defaults_and_h50_preset(self):
        default_args = serve_mod.parse_args([])
        self.assertEqual(default_args.action_horizon, 30)
        self.assertEqual(default_args.exp_name, "full_delta_allfp32_1gpu_25k_seed42")
        self.assertEqual((default_args.rtc_prefix_mode, default_args.num_steps), ("soft", 10))
        self.assertEqual(default_args.rtc_attention_schedule, "exp")
        self.assertEqual(serve_mod.RTC_CAPABILITY["protocol_version"], 3)
        self.assertEqual(serve_mod.RTC_CAPABILITY["prefix_conditioning"], "soft-vjp-v1")
        self.assertIs(serve_mod.RTC_CAPABILITY["hard_prefix_lock"], False)
        self.assertEqual(serve_mod.RTC_CAPABILITY["attention_schedule"], "exp")

        h50_args = serve_mod.parse_args(["--preset", "h50", "--port", "18013"])
        self.assertEqual(h50_args.action_horizon, 50)
        self.assertEqual(h50_args.action_space, "delta")
        self.assertEqual(h50_args.exp_name, "full_delta_h50_allfp32_1gpu_25k_seed42")
        self.assertEqual(h50_args.port, 18013)

        sync_h1 = serve_mod.parse_args(["--no-rtc", "--action-horizon", "1"])
        self.assertEqual(sync_h1.action_horizon, 1)

        with redirect_stderr(io.StringIO()) as err, self.assertRaises(SystemExit) as exc:
            serve_mod.parse_args(["--action-horizon", "1"])
        self.assertEqual(exc.exception.code, 2)
        self.assertIn("must be >= 2", err.getvalue())

    def test_server_attention_schedules(self):
        linear = np.array([1, 1, .75, .5, .25, 0])
        expected_weights = {
            "exp": linear * np.expm1(linear) / np.expm1(1),
            "linear": linear,
            "ones": [1, 1, 1, 1, 1, 0],
            "zeros": [1, 1, 0, 0, 0, 0],
        }
        with patch.dict(sys.modules, {"jax": SimpleNamespace(numpy=np), "jax.numpy": np}):
            for schedule, expected in expected_weights.items():
                with self.subTest(schedule=schedule):
                    args = serve_mod.parse_args(["--rtc-attention-schedule", schedule])
                    self.assertEqual(args.rtc_attention_schedule, schedule)
                    np.testing.assert_allclose(serve_mod.prefix_weights(2, 5, 6, schedule), expected)
        with redirect_stderr(io.StringIO()), self.assertRaises(SystemExit):
            serve_mod.parse_args(["--rtc-attention-schedule", "unknown"])

    def test_shorter_decay_preserves_the_delay_prefix(self):
        self.assertIsNone(serve_mod.parse_args([]).rtc_decay_steps)
        self.assertEqual(serve_mod.parse_args(["--rtc-decay-steps", "8"]).rtc_decay_steps, 8)
        for delay, prefix_length, expected in ((8, 22, 16), (20, 22, 22), (0, 22, 8)):
            end = serve_mod.rtc_weight_end(delay, prefix_length, 8)
            self.assertEqual(end, expected)
            with patch.dict(sys.modules, {"jax": SimpleNamespace(numpy=np), "jax.numpy": np}):
                weights = serve_mod.prefix_weights(delay, end, 30)
            np.testing.assert_array_equal(weights[:delay], 1.0)
            self.assertGreater(weights[end - 1], 0.0)
            np.testing.assert_array_equal(weights[end:], 0.0)
        self.assertEqual(serve_mod.rtc_weight_end(8, 22, None), 22)
        for argv in (["--rtc-decay-steps", "0"], ["--rtc-decay-steps", "8", "--no-rtc"]):
            with redirect_stderr(io.StringIO()), self.assertRaises(SystemExit):
                serve_mod.parse_args(argv)

    def test_explicit_soft_mode_and_legacy_training_helper(self):
        hard_args = serve_mod.parse_args(["--rtc-prefix-mode", "hard", "--num-steps", "5"])
        self.assertEqual((hard_args.rtc_prefix_mode, hard_args.num_steps), ("hard", 5))
        with patch.object(serve_mod, "EXPERIMENT_PRESETS", {}):
            legacy_args = serve_mod.parse_args(["--action-horizon", "30", "--rtc-prefix-mode", "soft"])
            self.assertEqual((legacy_args.rtc_prefix_mode, legacy_args.action_horizon, legacy_args.action_space), ("soft", 30, "delta"))
            self.assertEqual(legacy_args.exp_name, serve_mod.DEFAULT_EXP_NAME)
            with redirect_stderr(io.StringIO()) as err, self.assertRaises(SystemExit):
                serve_mod.parse_args(["--action-horizon", "50"])
            self.assertIn("only supports --action-horizon 30", err.getvalue())

    def test_guided_step_keeps_soft_prefix_in_denoising_and_hard_prefix_on_bridge(self):
        actions = np.array([.2, .4, .6])
        target = np.array([.6, .6, .6])
        weights = np.array([1., .5, 0.])
        locked = np.array([True, False, False])
        noise = np.array([1., 1., 1.])
        velocity = lambda candidate, _time: np.zeros_like(candidate)
        candidates = []

        def vjp(denoise, candidate, *, has_aux):
            candidates.append(candidate.copy())
            estimate, flow = denoise(candidate)
            return estimate, lambda residual: (residual,), flow

        with patch.dict(sys.modules, {"jax": SimpleNamespace(vjp=vjp, numpy=np), "jax.numpy": np}):
            soft = serve_mod.guided_step(velocity, actions, .5, target, weights, locked, noise, -.5, 1.)
            hard = serve_mod.guided_step(
                velocity, actions, .5, target, weights, locked, noise, -.5, 1., hard_lock=True
            )
        np.testing.assert_allclose(candidates, [[.2, .4, .6], [.8, .4, .6]])
        np.testing.assert_allclose(soft, [.4, .45, .6])
        np.testing.assert_allclose(hard, [.6, .45, .6])


if __name__ == "__main__":
    unittest.main()
