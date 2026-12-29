import math


def probability(value) -> float:
    if type(value) not in (int, float) or not math.isfinite(value) or not 0 <= value <= 1:
        raise ValueError("invalid probability/coordinate")
    return float(value)


def distribution(data: dict, keys: set[str], tol: float = 1e-6) -> dict[str, float]:
    if (
        not isinstance(data, dict)
        or set(data) != keys
        or abs(sum(map(probability, data.values())) - 1) > tol
    ):
        raise ValueError("invalid distribution")
    return data


def bbox(values) -> tuple[float, float, float, float]:
    if not isinstance(values, list) or len(values) != 4:
        raise ValueError("expected xyxy")
    x, y, r, b = map(probability, values)
    if x >= r or y >= b:
        raise ValueError("degenerate box")
    return x, y, r, b


def consistent(cup, coaster) -> bool:
    """Veto obvious contradictions only. The base must overlap the support."""
    x, y, r, b = bbox(cup)
    left, top, right, bottom = bbox(coaster)
    return (
        left <= (x + r) / 2 <= right and top <= b <= bottom + 0.15 * (bottom - top) and y < bottom
    )
