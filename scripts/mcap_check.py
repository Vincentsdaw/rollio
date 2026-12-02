#!/usr/bin/env python3
"""MCAP ordering/overlap/drop regression checker.

Reusable analysis helpers plus a CLI ``main`` that reports, for a given MCAP
file:

* file-order out-of-order count + max backward jump (scan in *file* order, not
  log_time-sorted);
* chunk max-concurrent-overlap (sweep-line over chunk index time ranges);
* per-channel stats (count, median interval, p99 interval, gap count).

The ordering+overlap invariants are the hard-fail acceptance gate:
``main`` exits non-zero unless there are 0 backward jumps AND chunk overlap
max-concurrent == 1. Per-channel gaps are reported but never fail the gate.

Depends only on the stdlib plus ``mcap``.
"""

from __future__ import annotations

import argparse
import json
import sys
from dataclasses import dataclass, field
from typing import TYPE_CHECKING, Any, BinaryIO

from mcap.exceptions import McapError
from mcap.reader import make_reader

if TYPE_CHECKING:
    from mcap.reader import McapReader
    from mcap.summary import Summary

NS_PER_MS = 1_000_000

# A channel interval larger than this multiple of the channel median counts as a
# gap (a likely missing sample).
GAP_MULTIPLE = 3.0


@dataclass
class FileOrderResult:
    """Result of scanning messages in file order for backward log_time jumps."""

    total_messages: int
    backward_count: int
    max_backward_jump_ns: int

    @property
    def max_backward_jump_ms(self) -> float:
        return self.max_backward_jump_ns / NS_PER_MS


@dataclass
class OverlapResult:
    """Result of the chunk-index overlap sweep."""

    available: bool
    chunk_count: int = 0
    max_concurrent: int = 0


@dataclass
class ChannelStat:
    """Per-channel interval statistics."""

    topic: str
    message_count: int
    median_interval_ns: float
    p99_interval_ns: float
    gap_count: int

    def as_dict(self) -> dict[str, Any]:
        return {
            "topic": self.topic,
            "message_count": self.message_count,
            "median_interval_ms": self.median_interval_ns / NS_PER_MS,
            "p99_interval_ms": self.p99_interval_ns / NS_PER_MS,
            "gap_count": self.gap_count,
        }


@dataclass
class CheckReport:
    """Full report bundling every sub-result."""

    path: str
    file_order: FileOrderResult
    overlap: OverlapResult
    channels: list[ChannelStat] = field(default_factory=list)

    @property
    def passed(self) -> bool:
        """The hard-fail gate: 0 backward jumps AND overlap max-concurrent == 1.

        When overlap is unavailable (unchunked/unindexed file) the overlap part
        of the gate is treated as satisfied -- there is nothing to overlap.
        """
        order_ok = self.file_order.backward_count == 0
        overlap_ok = (not self.overlap.available) or self.overlap.max_concurrent <= 1
        return order_ok and overlap_ok


def scan_file_order(reader: McapReader) -> FileOrderResult:
    """Scan messages in FILE order and count backward log_time jumps.

    Iterates ``reader.iter_messages(log_time_order=False)`` so messages arrive
    in the physical file order rather than sorted by log_time. Counts adjacent
    pairs where ``log_time`` decreases and tracks the largest decrease.
    """
    total = 0
    backward_count = 0
    max_jump = 0
    prev: int | None = None
    for _schema, _channel, message in reader.iter_messages(log_time_order=False):
        total += 1
        log_time = message.log_time
        if prev is not None and log_time < prev:
            backward_count += 1
            jump = prev - log_time
            if jump > max_jump:
                max_jump = jump
        prev = log_time
    return FileOrderResult(
        total_messages=total,
        backward_count=backward_count,
        max_backward_jump_ns=max_jump,
    )


def compute_chunk_overlap(summary: Summary | None) -> OverlapResult:
    """Compute the max number of chunk time-ranges overlapping at any instant.

    Uses a sweep-line over each chunk index's
    ``[message_start_time, message_end_time]`` interval. A well-formed file has
    max-concurrent == 1. Returns ``available=False`` when there is no summary or
    no chunk indexes (unchunked/unindexed file).
    """
    if summary is None or not summary.chunk_indexes:
        return OverlapResult(available=False)

    # +1 at each start, -1 just after each end. End events are processed before
    # start events at the same timestamp so that a chunk ending exactly where
    # the next begins is not counted as an overlap.
    events: list[tuple[int, int]] = []
    for chunk in summary.chunk_indexes:
        events.append((chunk.message_start_time, 1))
        events.append((chunk.message_end_time, -1))
    # Sort by time; at equal time, process -1 (delta=1 sorts after delta=-1
    # because we sort on (time, delta) and -1 < 1).
    events.sort(key=lambda e: (e[0], e[1]))

    running = 0
    max_concurrent = 0
    for _time, delta in events:
        running += delta
        if running > max_concurrent:
            max_concurrent = running

    return OverlapResult(
        available=True,
        chunk_count=len(summary.chunk_indexes),
        max_concurrent=max_concurrent,
    )


def _percentile(sorted_values: list[int], pct: float) -> float:
    """Nearest-rank percentile of an already-sorted, non-empty list."""
    if not sorted_values:
        return 0.0
    if len(sorted_values) == 1:
        return float(sorted_values[0])
    rank = pct / 100.0 * (len(sorted_values) - 1)
    lo = int(rank)
    hi = min(lo + 1, len(sorted_values) - 1)
    frac = rank - lo
    return sorted_values[lo] * (1.0 - frac) + sorted_values[hi] * frac


def _median(sorted_values: list[int]) -> float:
    n = len(sorted_values)
    if n == 0:
        return 0.0
    mid = n // 2
    if n % 2:
        return float(sorted_values[mid])
    return (sorted_values[mid - 1] + sorted_values[mid]) / 2.0


def per_channel_stats(
    log_times_by_topic: dict[str, list[int]],
    gap_multiple: float = GAP_MULTIPLE,
) -> list[ChannelStat]:
    """Compute per-channel interval stats from log_times grouped by topic.

    For each topic: sort the log_times, diff consecutive values, then compute
    median, p99 and the count of intervals exceeding ``gap_multiple`` times the
    median (a likely missing sample).
    """
    stats: list[ChannelStat] = []
    for topic in sorted(log_times_by_topic):
        times = sorted(log_times_by_topic[topic])
        count = len(times)
        intervals = [times[i] - times[i - 1] for i in range(1, count)]
        if intervals:
            intervals_sorted = sorted(intervals)
            median = _median(intervals_sorted)
            p99 = _percentile(intervals_sorted, 99.0)
            threshold = median * gap_multiple
            gap_count = sum(1 for iv in intervals if median > 0 and iv > threshold)
        else:
            median = 0.0
            p99 = 0.0
            gap_count = 0
        stats.append(
            ChannelStat(
                topic=topic,
                message_count=count,
                median_interval_ns=median,
                p99_interval_ns=p99,
                gap_count=gap_count,
            )
        )
    return stats


def collect_log_times(reader: McapReader) -> dict[str, list[int]]:
    """Group message log_times by channel topic (single file pass)."""
    by_topic: dict[str, list[int]] = {}
    for _schema, channel, message in reader.iter_messages(log_time_order=False):
        by_topic.setdefault(channel.topic, []).append(message.log_time)
    return by_topic


def analyze(stream: BinaryIO, path: str = "<stream>") -> CheckReport:
    """Run all checks against an open binary MCAP stream."""
    reader = make_reader(stream)
    file_order = scan_file_order(reader)

    summary: Summary | None = reader.get_summary()
    overlap = compute_chunk_overlap(summary)

    by_topic = collect_log_times(reader)
    channels = per_channel_stats(by_topic)

    return CheckReport(path=path, file_order=file_order, overlap=overlap, channels=channels)


def analyze_path(path: str) -> CheckReport:
    """Open ``path`` and analyze it."""
    with open(path, "rb") as f:
        return analyze(f, path=path)


def format_report(report: CheckReport) -> str:
    """Render a human-readable report."""
    fo = report.file_order
    ov = report.overlap
    lines: list[str] = []
    lines.append(f"MCAP check: {report.path}")
    lines.append("")
    lines.append("File order (physical, not log_time-sorted):")
    lines.append(f"  total messages     : {fo.total_messages}")
    lines.append(f"  backward jumps     : {fo.backward_count}")
    lines.append(f"  max backward jump  : {fo.max_backward_jump_ms:.3f} ms")
    lines.append("")
    lines.append("Chunk overlap (sweep over chunk index ranges):")
    if ov.available:
        lines.append(f"  chunk count        : {ov.chunk_count}")
        lines.append(f"  max concurrent     : {ov.max_concurrent}")
    else:
        lines.append("  overlap            : n/a (no chunk index / unchunked file)")
    lines.append("")
    lines.append("Per-channel stats (interval in ms):")
    lines.append(f"  {'topic':<40} {'count':>8} {'median':>10} {'p99':>10} {'gaps':>6}")
    for ch in report.channels:
        lines.append(
            f"  {ch.topic:<40} {ch.message_count:>8} "
            f"{ch.median_interval_ns / NS_PER_MS:>10.3f} "
            f"{ch.p99_interval_ns / NS_PER_MS:>10.3f} {ch.gap_count:>6}"
        )
    lines.append("")
    gate = "PASS" if report.passed else "FAIL"
    order_ok = "ok" if fo.backward_count == 0 else f"{fo.backward_count} backward"
    if not ov.available:
        overlap_ok = "n/a"
    elif ov.max_concurrent <= 1:
        overlap_ok = "ok"
    else:
        overlap_ok = f"max-concurrent {ov.max_concurrent}"
    lines.append(f"GATE: {gate}  (order: {order_ok}; overlap: {overlap_ok})")
    return "\n".join(lines)


def report_to_dict(report: CheckReport) -> dict[str, Any]:
    """Machine-readable view of the report."""
    return {
        "path": report.path,
        "passed": report.passed,
        "file_order": {
            "total_messages": report.file_order.total_messages,
            "backward_count": report.file_order.backward_count,
            "max_backward_jump_ms": report.file_order.max_backward_jump_ms,
        },
        "overlap": {
            "available": report.overlap.available,
            "chunk_count": report.overlap.chunk_count,
            "max_concurrent": report.overlap.max_concurrent,
        },
        "channels": [ch.as_dict() for ch in report.channels],
    }


def main(argv: list[str] | None = None) -> int:
    """CLI entry point.

    Returns 0 on pass, 1 on gate failure, and 2 when the input could not be
    analyzed (missing, unreadable, or not a valid MCAP file).
    """
    parser = argparse.ArgumentParser(
        description="MCAP ordering/overlap/drop regression checker.",
    )
    parser.add_argument("mcap_path", help="Path to the .mcap file to check.")
    parser.add_argument(
        "--json",
        action="store_true",
        help="Emit machine-readable JSON instead of a human-readable report.",
    )
    args = parser.parse_args(argv)

    try:
        report = analyze_path(args.mcap_path)
    except (OSError, McapError) as exc:
        print(f"error: {args.mcap_path}: {exc}", file=sys.stderr)
        return 2

    if args.json:
        print(json.dumps(report_to_dict(report), indent=2))
    else:
        print(format_report(report))

    return 0 if report.passed else 1


if __name__ == "__main__":
    sys.exit(main())
