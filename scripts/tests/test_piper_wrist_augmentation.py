"""Right wrist perturbations and isolation from inference, other sensors and actions."""

from importlib.util import find_spec
import unittest
from unittest.mock import Mock, patch

import numpy as np

from scripts import piper_wrist_augmentation as wrist


class WristTests(unittest.TestCase):
    @classmethod
    def setUpClass(cls):
        cls.image = np.random.default_rng(17).integers(0, 256, (480, 640, 3), dtype=np.uint8)

    def test_shift_has_no_wrap_and_matches_reference_stress_test(self):
        for dx, dy in ((16, 0), (-16, 0), (0, 12), (0, -12), (-8, 5), (6, -4)):
            with self.subTest(dx=dx, dy=dy):
                y = np.clip(np.arange(480) - dy, 0, 479)
                x = np.clip(np.arange(640) - dx, 0, 639)
                np.testing.assert_array_equal(wrist.shift(self.image, dx, dy), self.image[y[:, None], x])

    def test_inputs_and_reproducible_worker_streams(self):
        sample = {
            "image": {k: self.image for k in (wrist.RIGHT, "base_0_rgb", "left_wrist_0_rgb")},
            "state": np.arange(14),
            "prompt": "water",
            "actions": np.ones((50, 14)),
        }
        live = {k: v for k, v in sample.items() if k != "actions"}
        aug = wrist.RightWristAugment(42)
        with patch.object(wrist, "_worker_seed", side_effect=[1, 1, 2]) as seed:
            self.assertIs(aug(live), live)
            seed.assert_not_called()
            a = aug(sample)
            again = wrist.RightWristAugment(42)(sample)
            self.assertEqual(seed.call_count, 2)
            np.testing.assert_array_equal(a["image"][wrist.RIGHT], again["image"][wrist.RIGHT])
            self.assertFalse(np.array_equal(a["image"][wrist.RIGHT], self.image))
            with patch.object(wrist.os, "getpid", return_value=-1):
                after_spawn = aug(sample)
            self.assertEqual(seed.call_count, 3)
            self.assertIs(after_spawn["image"][wrist.RIGHT], self.image)
        self.assertIs(sample["image"][wrist.RIGHT], self.image)
        for key in ("base_0_rgb", "left_wrist_0_rgb"):
            self.assertIs(a["image"][key], self.image)
        for key in ("actions", "state", "prompt"):
            self.assertIs(a[key], sample[key])

    def test_clean_and_translation_branches(self):
        for p, offsets, xy in (
            (0.11, [], (0, 0)),
            (0.40, [16, 0], (-16, 0)),
            (0.55, [12, 1], (0, 12)),
            (0.70, [8, 1, 5, 0], (8, -5)),
        ):
            with self.subTest(p=p):
                rng = Mock()
                rng.random.return_value = p
                rng.integers.side_effect = offsets
                actual = wrist.augment(self.image, rng)
                np.testing.assert_array_equal(actual, wrist.shift(self.image, *xy))
                self.assertEqual(rng.integers.call_count, len(offsets))

    @unittest.skipUnless(find_spec("PIL"), "Pillow is provided by the GPU training environment")
    def test_zoom_and_blur_at_stress_limits(self):
        from PIL import Image, ImageFilter

        rng = Mock()
        rng.random.return_value = 0.8
        rng.integers.return_value = 8
        expected = Image.fromarray(self.image[24:-24, 32:-32]).resize(
            (640, 480), getattr(Image, "Resampling", Image).BILINEAR
        )
        np.testing.assert_array_equal(wrist.augment(self.image, rng), np.asarray(expected))
        rng.random.return_value = 0.9
        rng.uniform.return_value = 2.5
        blurred = Image.fromarray(self.image).filter(ImageFilter.GaussianBlur(2.5))
        np.testing.assert_array_equal(wrist.augment(self.image, rng), np.asarray(blurred))
        rng.uniform.assert_called_once_with(0.5, 2.5)

    def test_rejects_wrong_color_layout_or_resolution(self):
        for bad in (self.image.astype(np.float32), self.image.transpose(2, 0, 1), self.image[:224, :224]):
            with self.assertRaises(ValueError):
                wrist.augment(bad, np.random.default_rng(0))
