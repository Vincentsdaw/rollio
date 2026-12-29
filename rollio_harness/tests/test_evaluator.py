import hashlib
import json

import httpx
import pytest

from rollio_harness.calibration.eval_metrics import metrics
from rollio_harness.calibration.fit_conformal import fit_conformal, risk_threshold
from rollio_harness.core.types import EvaluationRequest, Verdict
from rollio_harness.evaluators.conformal_gate import scale
from rollio_harness.evaluators.valen_backend import ValenBackend


def evaluate(cfg, obs, tmp_path, handler, phase="PRE_CHECK"):
    return ValenBackend(cfg, tmp_path, httpx.MockTransport(handler)).evaluate(
        EvaluationRequest(phase, obs)
    )


def test_request(valen_response, calibrated, obs, tmp_path):
    requests = []

    def handler(req):
        requests.append(req)
        return httpx.Response(200, json=valen_response(calibrated))

    result = evaluate(calibrated, obs, tmp_path, handler)
    assert result.verdict is Verdict.SUCCESS
    (req,) = requests
    assert req.method == "POST" and str(req.url) == "http://127.0.0.1:18020/v1/systemone"
    body = json.loads(req.content)
    assert set(body) == {"model", "questions", "state"} and len(body["questions"]) == 5
    assert body["questions"]["cup_box"]["image"] == 0
    text, *images = body["state"]["messages"][0]["content"]
    assert "left_gripper_mm=99.0" in text["text"]
    assert len(images) == 3 and all(
        i["image_url"]["url"].startswith("data:image/jpeg;base64,") for i in images
    )
    log = (tmp_path / "evaluation-api-requests.jsonl").read_text()
    assert "base64" not in log and "gripper_mm" not in log and "127.0" not in log
    assert json.loads(log)["sha256"] == hashlib.sha256(req.content).hexdigest()


@pytest.mark.parametrize("code", [0, 302, 403, 503, 200])
def test_no_retry(code, calibrated, obs, tmp_path):
    calls = []

    def handler(req):
        calls.append(req)
        if not code:
            raise httpx.ReadTimeout("secret")
        return httpx.Response(
            code, json={"secret": 1}, headers={"location": "https://invalid.test/secret"}
        )

    assert evaluate(calibrated, obs, tmp_path, handler).verdict is Verdict.UNKNOWN
    assert len(calls) == 1
    assert "secret" not in (tmp_path / "evaluation-api-requests.jsonl").read_text()


@pytest.mark.parametrize(
    "key,patch,reason",
    [
        ("cup_box", dict(bbox=[0, 0.1, 0.1, 0.2]), "bbox_conflict"),
        ("cup_box", dict(bbox=[0, 0.1, 1.1, 0.2]), "invalid_response_or_request"),
        ("cup_box", dict(confidence=0.3), "weak_bbox"),
        ("cup_status", dict(confidence=0.6), "weak_choice"),
        ("bimanual_safe_clear", dict(noul=0.51), "clear_unverified"),
        ("bimanual_safe_clear", dict(noul=0.83), "uncalibrated_or_below_tau"),
        ("bimanual_safe_clear", dict(noul=True), "invalid_response_or_request"),
        ("book_status", dict(choice="in_progress"), "invalid_response_or_request"),
        ("cup_status", None, "invalid_response_or_request"),
    ],
)
def test_abstain(valen_response, key, patch, reason, calibrated, obs, tmp_path):
    data = valen_response(calibrated)
    if patch:
        data["answers"][key].update(patch)
    else:
        del data["answers"][key]
    result = evaluate(calibrated, obs, tmp_path, lambda r: httpx.Response(200, json=data))
    assert result.verdict is Verdict.UNKNOWN and result.reason == reason


def test_pending(valen_response, cfg, obs, tmp_path):
    assert (
        evaluate(
            cfg, obs, tmp_path, lambda r: httpx.Response(200, json=valen_response(cfg))
        ).verdict
        is Verdict.UNKNOWN
    )


def test_calibration():
    rows = [
        dict(episode_index=i, score=score, label=y, split="calib")
        for i in range(300)
        for y, score in [(1, 0.9), (0, 0.96 if i % 100 == 0 else 0.7), (0, 0.4)]
    ]
    fit = fit_conformal(rows)
    assert fit["tau_ok"] > scale(0.7, fit["temperature"])
    assert fit["fsr"] <= 0.02 and fit["negative_episodes"] == 200
    assert risk_threshold([0.1] * 48) is None
    assert risk_threshold([1.0] * 99) is None
    assert risk_threshold([0.9] * 49) > 0.9
    rows[0]["split"] = "test"
    with pytest.raises(ValueError):
        fit_conformal(rows)


def test_metrics():
    m = metrics([1, 0, 0, 1], [0.9, 0.1, 0.6, 0.6])
    assert m["accuracy"] == 0.75 and m["fsr"] == 0.5
    assert m["brier"] == pytest.approx(0.135) and m["ece"] == pytest.approx(0.1)
    assert m["nll"] > 0 and m["aurc"] == pytest.approx(0.125)
    assert scale(0.8, 2) == pytest.approx(2 / 3)


@pytest.mark.parametrize(
    "key,label,expected",
    [
        ("book_status", "in_progress", Verdict.IN_PROGRESS),
        ("book_status", "bad_placement", Verdict.FAILURE),
        ("cup_status", "edge_or_outside", Verdict.FAILURE),
        ("cup_status", "insufficient_evidence", Verdict.UNKNOWN),
    ],
)
def test_task_failures(valen_response, calibrated, obs, tmp_path, key, label, expected):
    data = valen_response(calibrated)
    item = data["answers"][key]
    p = item["probabilities"]
    p[label], p[item["choice"]] = p[item["choice"]], p[label]
    item["choice"] = label
    result = evaluate(
        calibrated, obs, tmp_path, lambda r: httpx.Response(200, json=data), "evaluate_run"
    )
    assert result.verdict is expected and result.score == 0


@pytest.mark.parametrize("safe", [0.0, 0.15, 0.5])
def test_clear_required_for_success_only(calibrated, obs, tmp_path, valen_response, safe):
    data = valen_response(calibrated)
    data["answers"]["bimanual_safe_clear"]["noul"] = safe
    result = evaluate(calibrated, obs, tmp_path, lambda req: httpx.Response(200, json=data))
    assert result.verdict is Verdict.UNKNOWN and result.reason == "clear_unverified"


def test_offline_score_matches_online(cfg, obs, tmp_path, valen_response, capsys):
    from rollio_harness.cli import main
    from rollio_harness.evaluators.valen_backend import score_from_answers

    data = valen_response(cfg)
    data["answers"]["bimanual_safe_clear"]["noul"] = 0.99
    result = evaluate(cfg, obs, tmp_path, lambda req: httpx.Response(200, json=data))
    assert (
        result.score == score_from_answers(data["answers"]) == pytest.approx((0.98 - 0.25) / 0.75)
    )
    path = tmp_path / "vals.jsonl"
    path.write_text(json.dumps(dict(answers=data["answers"], open_grippers=True, label=0)))
    assert main(["eval-offline", str(path)]) == 0
    assert json.loads(capsys.readouterr().out)["brier"] == pytest.approx(result.score**2)
