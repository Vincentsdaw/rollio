#!/usr/bin/env python3
# /// script
# requires-python = ">=3.10"
# dependencies = ["websockets>=14"]
# ///
"""WebSocket performance test — subscriber (client).

Connects to the ws_publisher and measures latency, throughput, and dropped
frames. Reports the same metrics as iox2-perf-subscriber.

Usage:
    uv run ws_subscriber.py --url ws://localhost:9876 --duration 15 --warmup 3
"""

import argparse
import asyncio
import struct
import time

import websockets

HEADER_FMT = "<QQd"  # seq (u64), payload_size (u64), timestamp_us (f64)
HEADER_SIZE = struct.calcsize(HEADER_FMT)


class LatencyStats:
    def __init__(self):
        self.samples = []
        self.total_bytes = 0
        self.dropped_frames = 0
        self.last_seq = None

    def record(self, latency_us: float, payload_bytes: int, seq: int):
        self.samples.append(latency_us)
        self.total_bytes += payload_bytes
        if self.last_seq is not None:
            gap = seq - (self.last_seq + 1)
            if gap > 0:
                self.dropped_frames += gap
        self.last_seq = seq

    def report(self, elapsed_secs: float):
        if not self.samples:
            print("No samples collected.")
            return
        self.samples.sort()
        n = len(self.samples)
        avg = sum(self.samples) / n
        p50 = self.samples[n * 50 // 100]
        p95 = self.samples[n * 95 // 100]
        p99 = self.samples[n * 99 // 100]
        fps = n / elapsed_secs
        mbps = (self.total_bytes * 8) / (elapsed_secs * 1_000_000)

        print("--- Performance Report ---")
        print(f"Frames received: {n}")
        print(f"Frames dropped:  {self.dropped_frames}")
        print(f"Duration:        {elapsed_secs:.2f} s")
        print(f"Throughput:      {fps:.1f} fps, {mbps:.2f} Mbps")
        print(
            f"Latency (us):    min={self.samples[0]:.0f} avg={avg:.0f} "
            f"p50={p50:.0f} p95={p95:.0f} p99={p99:.0f} max={self.samples[-1]:.0f}"
        )


async def subscriber(args):
    stats = LatencyStats()
    warmup_end = time.monotonic() + args.warmup
    warmed_up = False
    measure_start = None
    last_status = time.monotonic()
    frames_since_status = 0

    print(
        f"ws-subscriber: connecting to {args.url}, duration={args.duration}s, warmup={args.warmup}s"
    )

    async with websockets.connect(args.url, max_size=2**22) as ws:
        start = time.monotonic()
        print("waiting for frames...")

        while True:
            if args.duration > 0 and (time.monotonic() - start) >= args.duration + args.warmup:
                break

            try:
                message = await asyncio.wait_for(ws.recv(), timeout=1.0)
            except asyncio.TimeoutError:
                continue

            now_us = time.time() * 1_000_000
            seq, _payload_size, timestamp_us = struct.unpack_from(HEADER_FMT, message)
            latency_us = now_us - timestamp_us

            now = time.monotonic()
            if not warmed_up and now >= warmup_end:
                warmed_up = True
                measure_start = now
                print("warmup complete, measuring...")

            if warmed_up:
                stats.record(latency_us, len(message), seq)

            frames_since_status += 1
            if now - last_status >= 1.0:
                fps = frames_since_status / (now - last_status)
                print(f"  seq={seq}, latency={latency_us:.0f}us, fps={fps:.1f}")
                last_status = now
                frames_since_status = 0

    elapsed = time.monotonic() - measure_start if measure_start else 0
    stats.report(elapsed)


def main():
    parser = argparse.ArgumentParser(description="WebSocket perf test — subscriber")
    parser.add_argument("--url", default="ws://localhost:9876")
    parser.add_argument("--duration", type=int, default=10, help="seconds (0=infinite)")
    parser.add_argument("--warmup", type=int, default=2, help="warmup seconds")
    args = parser.parse_args()
    asyncio.run(subscriber(args))


if __name__ == "__main__":
    main()
