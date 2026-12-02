"""Periodic env-state reporting helpers for policy-client examples."""

from __future__ import annotations

import time
from collections.abc import Iterable
from dataclasses import dataclass, field
from typing import Any

from rollio_policy_client import TypedStateInput


def _format_value(value: Any) -> str:
    if isinstance(value, float):
        return str(value)
    if isinstance(value, list):
        if len(value) > 16 and all(isinstance(item, bool) for item in value):
            active = [str(index) for index, item in enumerate(value) if item]
            shown = ",".join(active[:16])
            if len(active) > 16:
                shown += ",..."
            return f"[active={shown or '-'} total={len(value)}]"
        if len(value) > 8:
            shown = ", ".join(str(item) for item in value[:8])
            return f"[{shown}, ... total={len(value)}]"
        return "[" + ", ".join(str(item) for item in value) + "]"
    return str(value)


def _format_data(data: dict[str, Any]) -> str:
    if not data:
        return "{}"
    return " ".join(f"{key}={_format_value(value)}" for key, value in data.items())


@dataclass
class EnvStateReporter:
    """Track latest typed env states and print per-channel update rates."""

    period_s: float = 2.0
    _latest: dict[str, TypedStateInput] = field(default_factory=dict)
    _counts: dict[str, int] = field(default_factory=dict)
    _last_seen: dict[str, tuple] = field(default_factory=dict)
    _window_start_s: float | None = None
    _next_report_s: float | None = None

    def __post_init__(self) -> None:
        if self.period_s <= 0.0:
            raise ValueError("env report period must be positive")

    def record(self, state: TypedStateInput, now_s: float | None = None) -> None:
        now_s = time.monotonic() if now_s is None else now_s
        if self._window_start_s is None:
            self._window_start_s = now_s
            self._next_report_s = now_s + self.period_s
        self._latest[state.name] = state
        fingerprint = (
            state.obs_ts_us,
            state.transport_recv_ts_us,
            tuple(state.values),
            tuple(state.data.items()),
        )
        if self._last_seen.get(state.name) != fingerprint:
            self._counts[state.name] = self._counts.get(state.name, 0) + 1
            self._last_seen[state.name] = fingerprint

    def record_many(
        self,
        states: Iterable[TypedStateInput],
        now_s: float | None = None,
    ) -> None:
        now_s = time.monotonic() if now_s is None else now_s
        for state in states:
            self.record(state, now_s=now_s)

    def maybe_report(self, now_s: float | None = None) -> bool:
        now_s = time.monotonic() if now_s is None else now_s
        if not self._latest:
            return False
        if self._next_report_s is None:
            self._window_start_s = now_s
            self._next_report_s = now_s + self.period_s
            return False
        if now_s < self._next_report_s:
            return False

        window_start_s = self._window_start_s if self._window_start_s is not None else now_s
        elapsed_s = max(now_s - window_start_s, 1e-9)
        print("env states:")
        for name in sorted(self._latest):
            state = self._latest[name]
            hz = self._counts.get(name, 0) / elapsed_s
            print(f"  {name}: {hz:.1f} Hz {state.payload_type} {_format_data(state.data)}")

        self._counts.clear()
        self._window_start_s = now_s
        self._next_report_s = now_s + self.period_s
        return True
