import numpy as np


def arrays(labels, scores):
    y = np.asarray(labels)
    p = np.asarray(scores, dtype=float)
    if (
        y.ndim != 1
        or not len(y)
        or y.shape != p.shape
        or not np.isin(y, [0, 1]).all()
        or not ((p >= 0) & (p <= 1)).all()
    ):
        raise ValueError("invalid binary predictions")
    return y.astype(int), p


def metrics(labels, scores, threshold=0.5, bins=10) -> dict:
    """Binary metrics. FSR denominator is all ground-truth negatives."""
    y, p = arrays(labels, scores)
    if not 0 <= threshold <= 1 or bins < 1:
        raise ValueError("invalid threshold/bins")
    pred = p >= threshold
    err = pred != y
    neg = y == 0
    groups = np.minimum((p * bins).astype(int), bins - 1)
    ece = sum(abs((p - y)[groups == i].sum()) for i in range(bins)) / len(p)
    confidence = np.where(pred, p, 1 - p)
    order = np.argsort(-confidence, kind="stable")
    ends = np.flatnonzero(np.r_[np.diff(confidence[order]) != 0, True]) + 1
    risks = np.cumsum(err[order])[ends - 1] / ends
    return dict(
        accuracy=float(1 - err.mean()),
        fsr=float(pred[neg].mean()) if neg.any() else None,
        ece=float(ece),
        brier=float(np.mean((p - y) ** 2)),
        nll=float(-np.log(np.clip(np.where(y, p, 1 - p), 1e-15, 1)).mean()),
        aurc=float(np.dot(risks, np.diff(np.r_[0, ends])) / len(p)),
    )
