"""Cached PyAV H.264 -> RGB decoder, one per camera name."""

from __future__ import annotations


class H264Decoder:
    """Stateful H.264 -> RGB decoder backed by libavcodec via PyAV.

    The decoder must be fed packets in order starting from a keyframe; the
    transports drop pre-keyframe deltas before they reach the algorithm.
    """

    def __init__(self) -> None:
        import av  # imported lazily so the wheel is usable without PyAV when
        # the algorithm doesn't need to decode camera frames

        self._codec = av.CodecContext.create("h264", "r")

    def decode(self, buf: bytes):
        """Decode one H.264 access unit; returns a list of RGB ndarrays."""
        import av

        packet = av.Packet(buf)
        frames = []
        for frame in self._codec.decode(packet):
            frames.append(frame.to_ndarray(format="rgb24"))
        return frames
