#!/usr/bin/env python3
"""Perf harness for both transports.

  # Install once:
  uv pip install dist/iceoryx2-*.whl -e robots/policy-client

  # WebSocket:
  python robots/policy-client/examples/perf_client.py --transport websocket --url ws://localhost:9100

  # iceoryx2:
  python robots/policy-client/examples/perf_client.py --transport iceoryx2 --bus-root policy

Reports latency, per-channel fps, and inbound bandwidth.

Two latencies are reported:
  * source -> cmd : measured entirely on the cmd-server clock (obs_ts_us ->
    recv_ts_us), so it is always valid regardless of client/server clock skew.
  * cmd -> client : cmd-server send time vs client receive time. This crosses
    two machines, so it is only meaningful when both clocks are NTP-synced;
    a negative/huge value means the clocks differ (the "timezone" symptom).
"""

import argparse
import asyncio
import time
from collections import defaultdict
from contextlib import suppress

from rollio_policy_client import (
    CameraObservation,
    Client,
    RobotStateObservation,
)


class LatencyStats:
    def __init__(self) -> None:
        self.samples: list = []

    def record(self, value_us: float) -> None:
        self.samples.append(value_us)

    def report(self, label: str) -> None:
        if not self.samples:
            print(f"  {label}: no samples")
            return
        self.samples.sort()
        n = len(self.samples)
        avg = sum(self.samples) / n
        p50 = self.samples[n * 50 // 100]
        p95 = self.samples[n * 95 // 100]
        p99 = self.samples[n * 99 // 100]
        print(
            f"  {label} (us): min={self.samples[0]:.0f} avg={avg:.0f} "
            f"p50={p50:.0f} p95={p95:.0f} p99={p99:.0f} max={self.samples[-1]:.0f} "
            f"(n={n})"
        )


async def run(args: argparse.Namespace) -> None:
    if args.transport == "websocket":
        client = await Client.connect(transport="websocket", url=args.url)
    else:
        client = await Client.connect(
            transport="iceoryx2",
            bus_root=args.bus_root,
            manifest_timeout_s=args.manifest_timeout,
        )

    manifest = client.manifest
    print(
        f"perf-client: transport={args.transport!r} duration={args.duration}s warmup={args.warmup}s"
    )
    print(
        f"  device={manifest.device_name!r} channels={[c.channel_type for c in manifest.channels]}"
    )

    server_lat = LatencyStats()  # source -> cmd, single (server) clock
    transit_lat = LatencyStats()  # cmd -> client, cross-host (needs synced clocks)
    counts: dict = defaultdict(int)
    bytes_per_name: dict = defaultdict(int)
    start = time.monotonic()
    warmup_end = start + args.warmup
    warmed_up = False

    async def consume():
        nonlocal warmed_up
        async for obs in client.observations():
            now = time.monotonic()
            counts[obs.name] += 1
            if isinstance(obs, CameraObservation):
                bytes_per_name[obs.name] += len(obs.payload)
            elif isinstance(obs, RobotStateObservation):
                bytes_per_name[obs.name] += 8 * len(obs.values) + 32
            if not warmed_up and now >= warmup_end:
                warmed_up = True
                print("warmup complete, measuring...")
            if not warmed_up:
                continue
            obs_ts = getattr(obs, "obs_ts_us", 0)
            recv_ts = getattr(obs, "recv_ts_us", 0)
            # local_recv_ts_us is stamped by the transport; fall back to a
            # reading here for older client builds that don't set it.
            local_ts = getattr(obs, "local_recv_ts_us", 0) or int(time.time() * 1_000_000)
            if obs_ts > 0 and recv_ts > 0:
                server_lat.record(recv_ts - obs_ts)
            if recv_ts > 0 and local_ts > 0:
                transit_lat.record(local_ts - recv_ts)

    consume_task = asyncio.create_task(consume())
    try:
        target_end = start + args.duration + args.warmup
        while time.monotonic() < target_end:
            await asyncio.sleep(0.1)
    finally:
        consume_task.cancel()
        with suppress(asyncio.CancelledError, Exception):
            await consume_task
        await client.close()

    measure_secs = max(time.monotonic() - start - args.warmup, 1e-9)
    total_bytes = sum(bytes_per_name.values())
    print("--- Performance Report ---")
    print(f"Duration:      {measure_secs:.2f}s (warmup={args.warmup}s)")
    for name in sorted(counts):
        fps = counts[name] / measure_secs
        mbps = bytes_per_name[name] * 8 / measure_secs / 1_000_000
        print(f"  {name}: {counts[name]} samples ({fps:.1f}/s, {mbps:.2f} Mbps)")
    print(f"Total inbound: {total_bytes * 8 / measure_secs / 1_000_000:.2f} Mbps")
    print("Latency:")
    server_lat.report("source -> cmd  (server clock)")
    transit_lat.report("cmd -> client  (needs NTP-synced clocks)")
    if transit_lat.samples and transit_lat.samples[len(transit_lat.samples) // 2] < 0:
        print(
            "  note: negative cmd->client latency means the client and cmd-server "
            "clocks are not synchronized (check NTP / timedatectl)."
        )


def main():
    parser = argparse.ArgumentParser(description="Perf test for unified rollio policy client")
    parser.add_argument("--transport", choices=("websocket", "iceoryx2"), required=True)
    parser.add_argument("--url", default="ws://localhost:9100")
    parser.add_argument("--bus-root", default="policy")
    parser.add_argument("--duration", type=int, default=30, help="measure seconds")
    parser.add_argument("--warmup", type=int, default=3, help="warmup seconds")
    parser.add_argument("--manifest-timeout", type=float, default=5.0)
    args = parser.parse_args()
    asyncio.run(run(args))


if __name__ == "__main__":
    main()
