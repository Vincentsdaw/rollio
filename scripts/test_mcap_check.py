#!/usr/bin/env python3
"""Tests for the MCAP regression checker.

Synthesizes tiny MCAP files with ``mcap.writer.Writer`` and exercises the
reusable analysis helpers directly. Runs under pytest if available, otherwise
``python3 scripts/test_mcap_check.py`` executes the same checks via plain
asserts.
"""

from __future__ import annotations

import io
import sys
from pathlib import Path

sys.path.insert(0, str(Path(__file__).resolve().parent))

from mcap.writer import Writer
from mcap_check import (
    analyze,
    compute_chunk_overlap,
    main,
    per_channel_stats,
)

NS_PER_MS = 1_000_000


def _write_mcap(messages: list[tuple[str, int]], *, chunk_size: int = 1 << 20) -> io.BytesIO:
    """Write an MCAP with the given (topic, log_time_ns) messages in this order.

    A single schema is shared; one channel is registered per distinct topic.
    Messages are written in the *given* order (which may be out of log_time
    order) so file order is controlled by the caller.
    """
    buf = io.BytesIO()
    writer = Writer(buf, chunk_size=chunk_size)
    writer.start()
    schema_id = writer.register_schema(name="raw", encoding="", data=b"")
    channels: dict[str, int] = {}
    for topic, log_time in messages:
        if topic not in channels:
            channels[topic] = writer.register_channel(
                topic=topic, message_encoding="raw", schema_id=schema_id
            )
        writer.add_message(
            channel_id=channels[topic],
            log_time=log_time,
            data=b"x",
            publish_time=log_time,
        )
    writer.finish()
    buf.seek(0)
    return buf


def test_disordered_file_fails_gate() -> None:
    # Two channels interleaved out of log_time order: the second message on
    # topic /b jumps backward by 5 ms relative to the prior /a message.
    ms = NS_PER_MS
    messages = [
        ("/a", 100 * ms),
        ("/b", 101 * ms),
        ("/a", 96 * ms),  # backward jump of 5 ms vs previous (101)
        ("/b", 102 * ms),
        ("/a", 103 * ms),
    ]
    buf = _write_mcap(messages)
    report = analyze(buf, path="disordered")

    assert report.file_order.total_messages == 5
    assert report.file_order.backward_count == 1
    assert report.file_order.max_backward_jump_ns == 5 * ms
    assert abs(report.file_order.max_backward_jump_ms - 5.0) < 1e-9
    assert report.passed is False


def test_ordered_file_passes_gate() -> None:
    ms = NS_PER_MS
    messages = [
        ("/a", 100 * ms),
        ("/b", 100 * ms),
        ("/a", 110 * ms),
        ("/b", 110 * ms),
        ("/a", 120 * ms),
        ("/b", 120 * ms),
    ]
    buf = _write_mcap(messages)
    report = analyze(buf, path="ordered")

    assert report.file_order.total_messages == 6
    assert report.file_order.backward_count == 0
    assert report.file_order.max_backward_jump_ns == 0
    # Small file -> single chunk -> no overlap.
    assert report.overlap.available is True
    assert report.overlap.max_concurrent == 1
    assert report.passed is True


def test_multiple_backward_jumps_max_is_largest() -> None:
    ms = NS_PER_MS
    messages = [
        ("/a", 200 * ms),
        ("/a", 190 * ms),  # jump 10 ms
        ("/a", 195 * ms),
        ("/a", 150 * ms),  # jump 45 ms (largest)
        ("/a", 151 * ms),
    ]
    buf = _write_mcap(messages)
    report = analyze(buf, path="multi")

    assert report.file_order.backward_count == 2
    assert report.file_order.max_backward_jump_ns == 45 * ms
    assert report.passed is False


def test_overlap_sweep_counts_concurrent_ranges() -> None:
    class _FakeChunk:
        def __init__(self, start: int, end: int) -> None:
            self.message_start_time = start
            self.message_end_time = end

    class _FakeSummary:
        def __init__(self, chunks: list[_FakeChunk]) -> None:
            self.chunk_indexes = chunks

    # Three ranges, two of which overlap at instant 15.
    summary = _FakeSummary([_FakeChunk(0, 10), _FakeChunk(5, 20), _FakeChunk(30, 40)])
    result = compute_chunk_overlap(summary)  # type: ignore[arg-type]
    assert result.available is True
    assert result.chunk_count == 3
    assert result.max_concurrent == 2

    # Touching-but-not-overlapping ranges (end == next start) stay at 1.
    summary2 = _FakeSummary([_FakeChunk(0, 10), _FakeChunk(10, 20)])
    assert compute_chunk_overlap(summary2).max_concurrent == 1  # type: ignore[arg-type]


def test_overlap_unavailable_when_no_summary() -> None:
    result = compute_chunk_overlap(None)
    assert result.available is False
    assert result.max_concurrent == 0


def test_per_channel_gap_detection() -> None:
    ms = NS_PER_MS
    # Regular 10 ms cadence with one 40 ms gap (> 3x median).
    times = [0, 10 * ms, 20 * ms, 30 * ms, 70 * ms, 80 * ms]
    stats = per_channel_stats({"/c": times})
    assert len(stats) == 1
    ch = stats[0]
    assert ch.topic == "/c"
    assert ch.message_count == 6
    assert ch.median_interval_ns == 10 * ms
    assert ch.gap_count == 1


def test_main_returns_2_on_bad_input() -> None:
    # Missing file -> friendly error, exit code 2 (not the gate-fail code 1).
    assert main(["/no/such/file.mcap"]) == 2
    # A real but non-MCAP file -> mcap parse error, also exit code 2.
    non_mcap = Path(__file__)  # this test source is decidedly not an MCAP
    assert main([str(non_mcap)]) == 2


def _run_all() -> int:
    tests = [v for k, v in sorted(globals().items()) if k.startswith("test_") and callable(v)]
    failures = 0
    for test in tests:
        try:
            test()
            print(f"PASS {test.__name__}")
        except AssertionError as exc:
            failures += 1
            print(f"FAIL {test.__name__}: {exc}")
    print(f"\n{len(tests) - failures}/{len(tests)} passed")
    return 1 if failures else 0


if __name__ == "__main__":
    sys.exit(_run_all())
