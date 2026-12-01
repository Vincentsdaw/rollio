#!/usr/bin/env python3
# /// script
# requires-python = ">=3.10"
# dependencies = ["websockets>=14"]
# ///
"""WebSocket performance test — publisher (server).

Sends frames at a target FPS with embedded timestamps, mirroring the
iox2-perf-publisher payload and header structure.

Usage:
    uv run ws_publisher.py --host 0.0.0.0 --port 9876 --fps 30 --payload-size 40000 --duration 15
"""

import argparse
import asyncio
import struct
import time

import websockets

HEADER_FMT = "<QQd"  # seq (u64), payload_size (u64), timestamp_us (f64)
HEADER_SIZE = struct.calcsize(HEADER_FMT)


async def publisher(args):
    frame_interval = 1.0 / args.fps
    payload = b"\xab" * args.payload_size
    seq = 0
    clients = set()

    async def handler(ws):
        clients.add(ws)
        try:
            await ws.wait_closed()
        finally:
            clients.discard(ws)

    async with websockets.serve(handler, args.host, args.port):
        print(
            f"ws-publisher: listening on ws://{args.host}:{args.port}, "
            f"fps={args.fps}, payload={args.payload_size}B, duration={args.duration}s"
        )

        start = time.monotonic()
        next_frame = start

        while True:
            if args.duration > 0 and (time.monotonic() - start) >= args.duration:
                break

            timestamp_us = time.time() * 1_000_000
            header = struct.pack(HEADER_FMT, seq, args.payload_size, timestamp_us)
            message = header + payload

            if clients:
                await asyncio.gather(
                    *[ws.send(message) for ws in clients.copy()],
                    return_exceptions=True,
                )

            seq += 1
            next_frame += frame_interval
            sleep_for = next_frame - time.monotonic()
            if sleep_for > 0:
                await asyncio.sleep(sleep_for)
            else:
                next_frame = time.monotonic()

    print(f"done. published {seq} frames.")


def main():
    parser = argparse.ArgumentParser(description="WebSocket perf test — publisher")
    parser.add_argument("--host", default="0.0.0.0")
    parser.add_argument("--port", type=int, default=9876)
    parser.add_argument("--fps", type=int, default=30)
    parser.add_argument("--payload-size", type=int, default=40000)
    parser.add_argument("--duration", type=int, default=10, help="seconds (0=infinite)")
    args = parser.parse_args()
    asyncio.run(publisher(args))


if __name__ == "__main__":
    main()
