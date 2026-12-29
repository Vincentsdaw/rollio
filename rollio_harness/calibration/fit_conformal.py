"""Split calibration by episode. CRC bounds false acceptance on negative episodes."""

import math

import numpy as np

from ..evaluators.conformal_gate import scale
from .eval_metrics import arrays


def fit_temperature(labels, scores) -> float:
    y, p = arrays(labels, scores)
    if len(set(y)) != 2:
        raise ValueError("temperature split needs both classes")
    p = np.clip(p, 1e-12, 1 - 1e-12)
    logits = np.log(p / (1 - p))
    if not logits.any():
        return 1.0
    # Binary NLL is convex in inverse temperature.
    lo, hi = 0.05, 20.0
    for _ in range(60):
        mid = (lo + hi) / 2
        if np.dot(1 / (1 + np.exp(-mid * logits)) - y, logits) < 0:
            lo = mid
        else:
            hi = mid
    return 2 / (lo + hi)


def risk_threshold(negatives, alpha=0.02) -> float | None:
    """Smallest tau > .5 with (false accepts + 1)/(n_neg + 1) <= alpha."""
    if not 0 < alpha < 1:
        raise ValueError("invalid alpha")
    if not len(negatives):
        return None
    _, p = arrays([0] * len(negatives), negatives)
    rank = math.floor(alpha * (len(p) + 1))
    if rank < 1:
        return None
    limit = max(0.5, float(np.sort(p)[-rank]))
    return math.nextafter(limit, 1.0) if limit < 1 else None


def fit_conformal(rows: list[dict], alpha=0.02) -> dict:
    """Calib rows: split, episode_index, score (pre-temperature), label (binary)."""
    if any(
        r["split"] != "calib" or type(r["episode_index"]) is not int or r["episode_index"] < 0
        for r in rows
    ):
        raise ValueError("calib episodes only")
    ids = sorted({r["episode_index"] for r in rows})
    if len(ids) < 3:
        raise ValueError("insufficient independent episodes")
    rng = np.random.default_rng(42)
    rng.shuffle(ids)
    fit = set(ids[: max(2, len(ids) // 3)])
    y, p = arrays([r["label"] for r in rows], [r["score"] for r in rows])
    mask = np.array([r["episode_index"] in fit for r in rows])
    t = fit_temperature(y[mask], p[mask])
    worst = {}
    for row in rows:
        ep = row["episode_index"]
        if ep not in fit and row["label"] == 0:
            worst[ep] = max(worst.get(ep, 0.0), scale(row["score"], t))
    tau = risk_threshold(list(worst.values()), alpha)
    fp = sum(v >= tau for v in worst.values()) if tau is not None else 0
    return dict(
        temperature=t,
        tau_ok=tau,
        alpha=alpha,
        negative_episodes=len(worst),
        fsr=fp / len(worst) if tau is not None else None,
        status="candidate" if tau is not None else "PENDING_CALIBRATION",
    )
