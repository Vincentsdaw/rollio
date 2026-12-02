"""Example helper tests for periodic env-state reporting."""

from __future__ import annotations

import sys
from pathlib import Path

from rollio_policy_client import TypedStateInput

EXAMPLES_DIR = Path(__file__).resolve().parents[1] / "examples"
sys.path.insert(0, str(EXAMPLES_DIR))

from env_reporting import EnvStateReporter  # noqa: E402


def _state(
    name: str,
    data: dict,
    payload_type: str = "vector",
    obs_ts_us: int = 100,
) -> TypedStateInput:
    return TypedStateInput(
        name=name,
        payload_type=payload_type,
        values=[],
        data=data,
        obs_ts_us=obs_ts_us,
        transport_recv_ts_us=200,
        local_recv_ts_us=300,
        sdk_recv_ts_us=400,
    )


def test_env_state_reporter_prints_latest_values_and_period_rates(capsys):
    reporter = EnvStateReporter(period_s=1.0)

    reporter.record(_state("door", {"ok": 1.0, "angle_deg": 45.0}, obs_ts_us=100), now_s=0.0)
    reporter.record(_state("door", {"ok": 1.0, "angle_deg": 46.0}, obs_ts_us=200), now_s=0.25)
    reporter.record(
        _state("door_handle_lock", {"value": "lock-7"}, "fixed_string64", obs_ts_us=300),
        now_s=0.50,
    )

    assert reporter.maybe_report(now_s=0.75) is False
    assert capsys.readouterr().out == ""

    assert reporter.maybe_report(now_s=1.0) is True
    out = capsys.readouterr().out

    assert "env states:" in out
    assert "door: 2.0 Hz vector ok=1.0 angle_deg=46.0" in out
    assert "door_handle_lock: 1.0 Hz fixed_string64 value=lock-7" in out


def test_env_state_reporter_resets_rate_window_after_reporting(capsys):
    reporter = EnvStateReporter(period_s=1.0)

    reporter.record(_state("switch", {"ok": True, "count": 4}, obs_ts_us=100), now_s=0.0)
    assert reporter.maybe_report(now_s=1.0) is True
    capsys.readouterr()

    reporter.record(_state("switch", {"ok": True, "count": 4}, obs_ts_us=200), now_s=1.2)
    assert reporter.maybe_report(now_s=2.0) is True
    out = capsys.readouterr().out

    assert "switch: 1.0 Hz vector ok=True count=4" in out


def test_env_state_reporter_does_not_count_repeated_snapshot_samples(capsys):
    reporter = EnvStateReporter(period_s=1.0)

    same_sample = _state("door", {"ok": 1.0, "angle_deg": 45.0}, obs_ts_us=100)
    reporter.record(same_sample, now_s=0.0)
    reporter.record(same_sample, now_s=0.5)

    assert reporter.maybe_report(now_s=1.0) is True
    out = capsys.readouterr().out

    assert "door: 1.0 Hz vector ok=1.0 angle_deg=45.0" in out
