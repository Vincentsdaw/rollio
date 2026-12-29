import hashlib
import json
import time
from abc import ABC, abstractmethod
from pathlib import Path

from ..core.config_validator import Contract
from ..core.types import EvaluationRequest, EvaluatorVerdict, Verdict


class ReviewBackend(ABC):
    @abstractmethod
    def evaluate(self, request: EvaluationRequest) -> EvaluatorVerdict: ...


def verdict(kind: Verdict, reason: str, *evidence: str, score: float = 0.0) -> EvaluatorVerdict:
    return EvaluatorVerdict(kind, reason, evidence, score)


def build_request(
    contract: Contract,
    urls: list[str],
    grippers_mm: tuple[float, float],
    z: tuple[float, float] | None = None,
    *,
    initial: bool = False,
) -> dict:
    if len(urls) != 3 or contract.phase != "arrange_verify" or len(contract.questions) != 5:
        raise ValueError("unsupported request")
    text = (
        "Dual-arm PiPER tabletop manipulation. image 0=third_person, image 1=wrist_left, image 2=wrist_right. "
        f"left_gripper_mm={grippers_mm[0]:.1f}, right_gripper_mm={grippers_mm[1]:.1f}"
    )
    if z is not None:
        text += f", left_ee_z_m={z[0]:.3f}, right_ee_z_m={z[1]:.3f}"
    content = [{"type": "text", "text": text + "."}] + [
        {"type": "image_url", "image_url": {"url": url}} for url in urls
    ]
    questions = {key: q.model_dump() for key, q in contract.questions.items()}
    if initial:
        questions["book_status"]["instructions"] += (
            " In the initial scene, classify a book lying flat on the table as in_progress."
        )
        questions["cup_status"]["instructions"] += (
            " In the initial scene, classify an upright cup outside the coaster as in_progress."
        )
    return {
        "state": {"messages": [{"role": "user", "content": content}]},
        "questions": questions,
    }


def audit(
    directory: Path, request: EvaluationRequest, body: bytes, result: EvaluatorVerdict
) -> None:
    directory.mkdir(parents=True, exist_ok=True)
    record = dict(
        ts=time.time(),
        phase=request.phase,
        sha256=hashlib.sha256(body).hexdigest(),
        verdict=result.verdict,
        reason=result.reason,
        evidence=result.evidence,
        score=result.score,
    )
    with (directory / "evaluation-api-requests.jsonl").open("a") as log:
        log.write(json.dumps(record, allow_nan=False) + "\n")
