import numpy as np
import pytest

from rollio_harness.core.config_validator import Config, load_config
from rollio_harness.core.types import Observation


@pytest.fixture
def cfg():
    return load_config()


@pytest.fixture
def calibrated(cfg):
    data = cfg.model_dump()
    ev = data["evaluator_valen"]
    ev.update(backend="valen_4b_calib", model_sha256="a" * 64)
    ev["calibration"].update(status="calibrated", tau_ok=0.9)
    data["task_contracts"]["arrange_book_and_cup"]["allow_auto_commit"] = True
    return Config.model_validate(data)


@pytest.fixture
def obs():
    return Observation(
        100.0,
        ((0.0,) * 6 + (0.099,)) * 2,
        tuple(np.full((480, 640, 3), i, dtype=np.uint8) for i in (10, 20, 30)),
    )


@pytest.fixture
def valen_response():
    def response(cfg):
        def choice(key, winner):
            names = cfg.task_contracts.arrange_book_and_cup.questions[key].criteria
            return dict(
                type="choice",
                choice=winner,
                confidence=(0.98 - 0.25) / 0.75,
                probabilities={k: 0.98 if k == winner else 0.02 / 3 for k in names},
            )

        return dict(
            model=cfg.evaluator_valen.model,
            answers=dict(
                book_status=choice("book_status", "upright_leaning"),
                cup_status=choice("cup_status", "on_coaster"),
                bimanual_safe_clear=dict(type="noul", noul=0.96),
                cup_box=dict(type="bbox", bbox=[0.60, 0.45, 0.71, 0.62], confidence=0.85),
                coaster_box=dict(type="bbox", bbox=[0.61, 0.51, 0.72, 0.61], confidence=0.88),
            ),
        )

    return response
