import base64
import io
import json
from pathlib import Path

import httpx
from PIL import Image

from ..core.config_validator import Config
from ..core.types import EvaluationRequest, EvaluatorVerdict, Phase, Verdict
from .base import ReviewBackend, audit, build_request, verdict
from .conformal_gate import accepts
from .consistency import consistent, distribution, probability


def image_url(frame) -> str:
    buf = io.BytesIO()
    Image.fromarray(frame).save(buf, format="JPEG", quality=95)
    return "data:image/jpeg;base64," + base64.b64encode(buf.getvalue()).decode("ascii")


def _choice_confidence(answer: dict) -> float:
    return min(
        probability(answer["probabilities"][answer["choice"]]), probability(answer["confidence"])
    )


def score_from_answers(answers: dict) -> float:
    """Raw joint score before temperature. Called after deterministic evidence checks."""
    book, cup = answers["book_status"], answers["cup_status"]
    if (book["choice"], cup["choice"]) != ("upright_leaning", "on_coaster"):
        return 0.0
    return min(
        _choice_confidence(book),
        _choice_confidence(cup),
        probability(answers["bimanual_safe_clear"]["noul"]),
    )


class ValenBackend(ReviewBackend):
    def __init__(
        self, config: Config, directory: Path, transport: httpx.BaseTransport | None = None
    ):
        self.cfg = config.evaluator_valen
        self.contract = config.task_contracts.arrange_book_and_cup
        self.directory = directory
        self.transport = transport

    def evaluate(self, request: EvaluationRequest) -> EvaluatorVerdict:
        cfg = self.cfg
        body = b""
        try:
            if request.phase not in (
                "PRE_CHECK",
                "arrange_verify",
                "evaluate_run",
            ) or not cfg.backend.startswith("valen_"):
                raise ValueError("unsupported backend/phase")
            obs = request.observation
            payload = build_request(
                self.contract,
                [image_url(a) for a in obs.images],
                (1000 * obs.state[6], 1000 * obs.state[13]),
                obs.ee_z_m,
                initial=request.phase == "PRE_CHECK",
            )
            body = json.dumps(dict(model=cfg.model, **payload), allow_nan=False).encode()
            with httpx.Client(
                transport=self.transport,
                timeout=cfg.timeout_s,
                follow_redirects=False,
                trust_env=False,
            ) as client:
                response = client.post(
                    cfg.base_url.rstrip("/") + cfg.endpoint,
                    content=body,
                    headers={"Content-Type": "application/json"},
                )
                response.raise_for_status()
                data = response.json()
            if data.get("model") != cfg.model:
                raise ValueError("model mismatch")
            result = self.decide(data["answers"], request)
        except httpx.HTTPError:
            result = verdict(Verdict.UNKNOWN, "http_error")
        except Exception:
            result = verdict(Verdict.UNKNOWN, "invalid_response_or_request")
        try:
            audit(self.directory, request, body, result)
        except OSError:
            return verdict(Verdict.UNKNOWN, "audit_failed")
        return result

    def decide(self, answers: dict, request: EvaluationRequest) -> EvaluatorVerdict:
        try:
            return self.assess(answers, request.phase, request.observation.open_grippers)
        except (ValueError, KeyError, TypeError, AttributeError):
            return verdict(Verdict.UNKNOWN, "invalid_response_or_request")

    def assess(self, answers: dict, phase: Phase, open_grippers: bool) -> EvaluatorVerdict:
        """Shared online and offline decision path. Only success needs placement evidence."""
        if phase not in ("PRE_CHECK", "arrange_verify", "evaluate_run"):
            raise ValueError("unsupported phase")
        c = self.cfg.calibration
        questions = self.contract.questions
        if set(answers) != set(questions) or any(
            answers[k]["type"] != q.type for k, q in questions.items()
        ):
            raise ValueError("answer mismatch")
        labels = []
        scores = []
        for key in ("book_status", "cup_status"):
            answer = answers[key]
            probs = distribution(answer["probabilities"], set(questions[key].criteria), 0.0003)
            label = answer["choice"]
            if label != max(probs, key=probs.get):
                raise ValueError("inconsistent choice")
            labels.append(label)
            scores.append(_choice_confidence(answer))
        if min(scores) < c.fallback_choice_min_confidence or "insufficient_evidence" in labels:
            return verdict(Verdict.UNKNOWN, "weak_choice", *labels)
        if "bad_placement" in labels or "edge_or_outside" in labels:
            if phase == "PRE_CHECK":
                return verdict(Verdict.IN_PROGRESS, "initial_placement", *labels)
            return verdict(Verdict.FAILURE, "bad_placement", *labels)
        if "in_progress" in labels:
            return verdict(Verdict.IN_PROGRESS, "not_arranged", *labels)

        cup, coaster = (answers[k] for k in ("cup_box", "coaster_box"))
        for box in (cup, coaster):
            if probability(box["confidence"]) < c.bbox_min_confidence:
                return verdict(Verdict.UNKNOWN, "weak_bbox", *labels)
        if not consistent(cup["bbox"], coaster["bbox"]):
            return verdict(Verdict.UNKNOWN, "bbox_conflict", *labels)
        safe = probability(answers["bimanual_safe_clear"]["noul"])
        if safe < c.fallback_noul_true_min or open_grippers is not True:
            return verdict(Verdict.UNKNOWN, "clear_unverified", *labels)
        score = score_from_answers(answers)
        if (
            self.cfg.backend != "valen_4b_calib"
            or self.cfg.model_sha256.startswith("PENDING")
            or not accepts(score, c)
        ):
            return verdict(Verdict.UNKNOWN, "uncalibrated_or_below_tau", *labels, score=score)
        return verdict(Verdict.SUCCESS, "arranged_and_clear", *labels, "safe_clear", score=score)
