import math

from ..core.config_validator import Calibration
from .consistency import probability


def scale(p: float, temperature: float) -> float:
    """Temperature on the binary joint success score, once, client-side."""
    p = probability(p)
    if not math.isfinite(temperature) or temperature <= 0:
        raise ValueError("invalid T")
    if p in (0.0, 1.0):
        return p
    z = math.log(p / (1 - p)) / temperature
    e = math.exp(-abs(z))
    return 1 / (1 + e) if z >= 0 else e / (1 + e)


def accepts(score: float, cal: Calibration) -> bool:
    return (
        cal.status == "calibrated"
        and cal.tau_ok is not None
        and scale(score, cal.temperature) >= cal.tau_ok
    )
