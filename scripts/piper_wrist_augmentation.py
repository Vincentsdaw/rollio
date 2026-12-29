"""Extra training augmentation for the right wrist in the 640x480 PiPER water demonstrations."""

import os

import numpy as np


RIGHT = "right_wrist_0_rgb"


def _worker_seed(fallback: int) -> int:
    from torch.utils.data import get_worker_info

    worker = get_worker_info()
    return fallback if worker is None else worker.seed


def _offset(rng, limit: int) -> int:
    magnitude = int(rng.integers(1, limit + 1))
    return magnitude if rng.integers(2) else -magnitude


def shift(image: np.ndarray, dx: int, dy: int) -> np.ndarray:
    """Translate in source pixels, replicating the edge instead of wrapping."""
    h, w = image.shape[:2]
    padded = np.pad(image, ((max(dy, 0), max(-dy, 0)), (max(dx, 0), max(-dx, 0)), (0, 0)), mode="edge")
    x, y = max(-dx, 0), max(-dy, 0)
    return np.ascontiguousarray(padded[y:y + h, x:x + w])


def augment(image: np.ndarray, rng: np.random.Generator) -> np.ndarray:
    """Sample one transformation before OpenPI resizes/pads and applies its standard color jitter."""
    if image.shape != (480, 640, 3) or image.dtype != np.uint8:
        raise ValueError(f"Expected 640x480 uint8 right wrist RGB, got {image.shape} {image.dtype}")
    u = rng.random()
    if u < 0.40:
        return image
    if u < 0.55:
        return shift(image, _offset(rng, 16), 0)
    if u < 0.70:
        return shift(image, 0, _offset(rng, 12))
    if u < 0.80:
        return shift(image, _offset(rng, 16), _offset(rng, 12))

    from PIL import Image, ImageFilter

    if u < 0.90:
        # Remove 1.25–10% of both dimensions while keeping the 4:3 aspect ratio.
        margin = int(rng.integers(1, 9))
        x, y = 4 * margin, 3 * margin
        crop = Image.fromarray(image[y:-y, x:-x])
        return np.asarray(crop.resize((640, 480), getattr(Image, "Resampling", Image).BILINEAR))
    radius = float(rng.uniform(0.5, 2.5))
    return np.asarray(Image.fromarray(image).filter(ImageFilter.GaussianBlur(radius)))


class RightWristAugment:
    """Use a private stream per seeded PyTorch worker, including after a spawn."""

    def __init__(self, seed: int):
        self.seed = seed
        self._pid = None

    def __call__(self, sample):
        if "actions" not in sample:
            return sample
        if self._pid != os.getpid():
            self._rng = np.random.default_rng(_worker_seed(self.seed))
            self._pid = os.getpid()
        images = sample["image"]
        right = augment(images[RIGHT], self._rng)
        return {**sample, "image": {**images, RIGHT: right}}
