#!/usr/bin/env -S uv run --script
# /// script
# requires-python = ">=3.10"
# dependencies = [
#   "av>=12",
#   "mcap>=1.3",
#   "matplotlib>=3.8",
#   "numpy>=1.24",
#   "pillow>=10",
# ]
# ///
"""Render a Rollio MCAP episode as a synchronized review video.

The script is for the MCAP layout produced by the Rollio Nero + dual RealSense
+ dual PaXini collection configuration.  It reads the stored FlatBuffer payloads
directly; the robot, cameras, CAN, and tactile hardware do not need to be running.

Example:

    uv run visualize_mcap_episode.py \
      output/xrobot-nero-paxini-dual-rgb-collect/episode_000001/episode.mcap

The output contains, from top to bottom:

* D435i RGB, D405 RGB, and both PaXini tactile arrays.  Tactile colour encodes
  normal force, circle size encodes total force, and arrows encode XY shear;
* grouped plots for every recorded Nero state and action, including the optional
  IK joint-position action, with a moving time cursor.
"""

from __future__ import annotations

import argparse
import math
import struct
import sys
from collections.abc import Iterable
from dataclasses import dataclass
from pathlib import Path
from typing import Any

import numpy as np

WIDTH = 1920
HEIGHT = 1080
HEADER_HEIGHT = 48
SENSOR_HEIGHT = 430
PANEL_WIDTH = WIDTH // 4
PLOT_WIDTH = WIDTH // 2
PLOT_HEIGHT = HEIGHT - HEADER_HEIGHT - SENSOR_HEIGHT

STATE_FRAGMENTS = {
    "joint_position": "/observation/nero/arm/joint_position",
    "joint_velocity": "/observation/nero/arm/joint_velocity",
    "joint_effort": "/observation/nero/arm/joint_effort",
    "end_effector_pose": "/observation/nero/arm/end_effector_pose",
    "gripper_position": "/observation/nero/gripper/parallel_position",
    "gripper_effort": "/observation/nero/gripper/parallel_effort",
}
ACTION_FRAGMENTS = {
    "end_pose": "/action/nero/arm/end_pose",
    "joint_position_ik": "/action/nero/arm/joint_position_ik",
    "gripper_mit": "/action/nero/gripper/parallel_mit",
}
OPTIONAL_ACTION_NAMES = frozenset({"joint_position_ik"})

TACTILE_PERCENTILE = 99.5
TAXEL_MIN_RADIUS = 8.0
TAXEL_MAX_RADIUS = 28.0
TAXEL_MAX_ARROW_LENGTH = 30.0


class FlatbufferError(ValueError):
    """Raised when a selected MCAP payload is not a valid expected FlatBuffer."""


@dataclass
class JointSeries:
    """One `foxglove.JointStates` topic, sorted by MCAP log time."""

    topic: str
    times: np.ndarray  # seconds since episode start, [sample]
    names: list[str]
    values: np.ndarray  # [sample, joint, (position, velocity, acceleration, effort)]


@dataclass
class TactileSeries:
    """One `discover.TactileData` topic, sorted by MCAP log time."""

    topic: str
    times: np.ndarray  # seconds since episode start, [sample]
    points: np.ndarray  # [sample, point, (x, y, z, fx, fy, fz)]


@dataclass
class VideoSeries:
    """One compressed video topic, sorted by MCAP log time."""

    topic: str
    times: np.ndarray  # seconds since episode start, [packet]
    packets: list[bytes]


@dataclass
class EpisodeData:
    """All channels needed to render one review video."""

    metadata: dict[str, str]
    duration: float
    d435i: VideoSeries
    d405: VideoSeries
    tactile_left: TactileSeries
    tactile_right: TactileSeries
    states: dict[str, JointSeries]
    actions: dict[str, JointSeries]


@dataclass
class ChartImage:
    """Static chart image plus data-area rectangles for time-cursor drawing."""

    image: Any  # PIL.Image.Image; kept Any so importing this module stays lightweight.
    cursor_regions: list[tuple[int, int, int, int]]


@dataclass(frozen=True)
class TactileScale:
    """Shared left/right ceilings for the three tactile visual channels."""

    normal_max: float
    shear_max: float
    magnitude_max: float


# ---------------------------------------------------------------------------
# Minimal FlatBuffer reader
#
# Rollio embeds FlatBuffer schema files in the MCAP, but Python bindings are not
# generated in this repository.  These schema-specific readers avoid a runtime
# flatc dependency while retaining bounds checks for every indirection used.


def _require(data: bytes, offset: int, size: int, what: str) -> None:
    if offset < 0 or size < 0 or offset + size > len(data):
        raise FlatbufferError(
            f"{what} is outside payload bounds (offset={offset}, size={size}, len={len(data)})"
        )


def _u16(data: bytes, offset: int, what: str) -> int:
    _require(data, offset, 2, what)
    return struct.unpack_from("<H", data, offset)[0]


def _u32(data: bytes, offset: int, what: str) -> int:
    _require(data, offset, 4, what)
    return struct.unpack_from("<I", data, offset)[0]


def _i32(data: bytes, offset: int, what: str) -> int:
    _require(data, offset, 4, what)
    return struct.unpack_from("<i", data, offset)[0]


def _root_table(data: bytes) -> int:
    root = _u32(data, 0, "root offset")
    _require(data, root, 4, "root table")
    return root


def _field_address(data: bytes, table: int, field_id: int) -> int | None:
    """Return the inline address for a table field, or None when absent."""
    vtable_offset = _i32(data, table, "vtable offset")
    vtable = table - vtable_offset
    _require(data, vtable, 4, "vtable")
    vtable_size = _u16(data, vtable, "vtable size")
    entry = vtable + 4 + field_id * 2
    if entry + 2 > vtable + vtable_size:
        return None
    offset = _u16(data, entry, "vtable field offset")
    if offset == 0:
        return None
    address = table + offset
    _require(data, address, 1, "table field")
    return address


def _indirect(data: bytes, address: int, what: str) -> int:
    target = address + _u32(data, address, what + " offset")
    _require(data, target, 4, what)
    return target


def _vector_from_field(data: bytes, table: int, field_id: int) -> tuple[int, int] | None:
    address = _field_address(data, table, field_id)
    if address is None:
        return None
    vector = _indirect(data, address, "vector")
    count = _u32(data, vector, "vector length")
    _require(data, vector + 4, 0, "vector data")
    return vector + 4, count


def _string_from_field(data: bytes, table: int, field_id: int) -> str | None:
    address = _field_address(data, table, field_id)
    if address is None:
        return None
    string = _indirect(data, address, "string")
    length = _u32(data, string, "string length")
    _require(data, string + 4, length, "string bytes")
    return data[string + 4 : string + 4 + length].decode("utf-8", errors="replace")


def _f64_from_field(data: bytes, table: int, field_id: int) -> float:
    address = _field_address(data, table, field_id)
    if address is None:
        return math.nan
    _require(data, address, 8, "float64 field")
    return struct.unpack_from("<d", data, address)[0]


def parse_compressed_video(payload: bytes) -> bytes:
    """Return the Annex-B data vector from `foxglove.CompressedVideo`."""
    vector = _vector_from_field(payload, _root_table(payload), 2)
    if vector is None:
        raise FlatbufferError("foxglove.CompressedVideo.data is absent")
    start, count = vector
    _require(payload, start, count, "CompressedVideo.data")
    return bytes(payload[start : start + count])


def parse_joint_states(payload: bytes) -> tuple[list[str], np.ndarray]:
    """Decode `foxglove.JointStates` to names and [joint, 4-field] values."""
    vector = _vector_from_field(payload, _root_table(payload), 1)
    if vector is None:
        raise FlatbufferError("foxglove.JointStates.joints is absent")
    start, count = vector
    _require(payload, start, count * 4, "JointStates.joints offsets")

    names: list[str] = []
    values = np.full((count, 4), np.nan, dtype=np.float64)
    for index in range(count):
        entry = start + 4 * index
        joint = _indirect(payload, entry, "joint table")
        names.append(_string_from_field(payload, joint, 0) or f"j{index}")
        # `JointState`: position, velocity, acceleration, effort use IDs 1..4.
        for field in range(4):
            values[index, field] = _f64_from_field(payload, joint, field + 1)
    return names, values


def parse_tactile_data(payload: bytes) -> np.ndarray:
    """Decode `discover.TactileData.points` to a [point, 6] float32 array."""
    vector = _vector_from_field(payload, _root_table(payload), 2)
    if vector is None:
        raise FlatbufferError("discover.TactileData.points is absent")
    start, count = vector
    point_size = 6 * 4
    _require(payload, start, count * point_size, "TactileData.points")
    return (
        np.frombuffer(payload, dtype="<f4", count=count * 6, offset=start).reshape(count, 6).copy()
    )


# ---------------------------------------------------------------------------
# Time series helpers


def nearest_indices(source: np.ndarray, targets: np.ndarray) -> np.ndarray:
    """Return the nearest sorted source index for each target, clamping edges."""
    if source.ndim != 1 or targets.ndim != 1:
        raise ValueError("source and targets must be one-dimensional")
    if source.size == 0:
        raise ValueError("cannot select from an empty source time series")
    right = np.searchsorted(source, targets, side="left")
    right = np.clip(right, 0, source.size - 1)
    left = np.clip(right - 1, 0, source.size - 1)
    choose_left = np.abs(targets - source[left]) <= np.abs(source[right] - targets)
    return np.where(choose_left, left, right).astype(np.int64)


def hold_indices(source: np.ndarray, targets: np.ndarray) -> np.ndarray:
    """Return previous-value-hold indices for a sorted source time series."""
    if source.size == 0:
        raise ValueError("cannot select from an empty source time series")
    return np.clip(np.searchsorted(source, targets, side="right") - 1, 0, source.size - 1)


def has_recorded_values(values: np.ndarray) -> bool:
    """Return whether a JointStates field was actually present in any message."""
    return bool(np.any(np.isfinite(values)))


def linear_sample(series: JointSeries, time_s: float) -> np.ndarray:
    """Linearly interpolate each joint field at a time, clamping episode edges."""
    values = series.values
    flat = values.reshape(values.shape[0], -1)
    out = np.empty(flat.shape[1], dtype=np.float64)
    for column in range(flat.shape[1]):
        valid = np.isfinite(flat[:, column])
        if not np.any(valid):
            out[column] = math.nan
        else:
            out[column] = np.interp(time_s, series.times[valid], flat[valid, column])
    return out.reshape(values.shape[1:])


def action_hold_sample(series: JointSeries, time_s: float) -> np.ndarray:
    return series.values[hold_indices(series.times, np.array([time_s]))[0]]


def _stable_order(times_ns: Iterable[int]) -> np.ndarray:
    return np.argsort(np.asarray(list(times_ns), dtype=np.int64), kind="stable")


# ---------------------------------------------------------------------------
# MCAP loading


def _find_one_topic(topics: Iterable[str], fragment: str) -> str:
    matches = sorted(topic for topic in topics if fragment in topic)
    if not matches:
        raise ValueError(f"required topic containing {fragment!r} was not found")
    if len(matches) > 1:
        raise ValueError(f"topic fragment {fragment!r} is ambiguous: {matches}")
    return matches[0]


def _find_optional_topic(topics: Iterable[str], fragment: str) -> str | None:
    matches = sorted(topic for topic in topics if fragment in topic)
    if len(matches) > 1:
        raise ValueError(f"topic fragment {fragment!r} is ambiguous: {matches}")
    return matches[0] if matches else None


def _read_episode_metadata(path: Path) -> dict[str, str]:
    from mcap.reader import make_reader

    with path.open("rb") as stream:
        reader = make_reader(stream)
        metadata: dict[str, str] = {}
        for record in reader.iter_metadata():
            if record.name == "episode":
                metadata.update(record.metadata)
        return metadata


def _build_joint_series(
    topic: str,
    records: list[tuple[int, bytes]],
    episode_start_ns: int,
) -> JointSeries:
    ordered = _stable_order(time for time, _ in records)
    names: list[str] | None = None
    times: list[float] = []
    rows: list[np.ndarray] = []
    for record_index in ordered:
        timestamp_ns, payload = records[int(record_index)]
        row_names, row = parse_joint_states(payload)
        if names is None:
            names = row_names
        if row.shape != rows[0].shape if rows else False:
            raise FlatbufferError(f"{topic}: changing JointStates shape is unsupported")
        times.append((timestamp_ns - episode_start_ns) / 1e9)
        rows.append(row)
    if names is None or not rows:
        raise ValueError(f"{topic} has no messages")
    return JointSeries(topic, np.asarray(times), names, np.stack(rows))


def _build_tactile_series(
    topic: str,
    records: list[tuple[int, bytes]],
    episode_start_ns: int,
) -> TactileSeries:
    ordered = _stable_order(time for time, _ in records)
    times: list[float] = []
    rows: list[np.ndarray] = []
    for record_index in ordered:
        timestamp_ns, payload = records[int(record_index)]
        points = parse_tactile_data(payload)
        if rows and points.shape != rows[0].shape:
            raise FlatbufferError(f"{topic}: changing tactile point count is unsupported")
        times.append((timestamp_ns - episode_start_ns) / 1e9)
        rows.append(points)
    if not rows:
        raise ValueError(f"{topic} has no messages")
    return TactileSeries(topic, np.asarray(times), np.stack(rows))


def _build_video_series(
    topic: str,
    records: list[tuple[int, bytes]],
    episode_start_ns: int,
) -> VideoSeries:
    ordered = _stable_order(time for time, _ in records)
    times: list[float] = []
    packets: list[bytes] = []
    for record_index in ordered:
        timestamp_ns, payload = records[int(record_index)]
        times.append((timestamp_ns - episode_start_ns) / 1e9)
        packets.append(parse_compressed_video(payload))
    if not packets:
        raise ValueError(f"{topic} has no messages")
    return VideoSeries(topic, np.asarray(times), packets)


def load_episode(path: Path) -> EpisodeData:
    """Load and validate the supported Rollio channels from one MCAP file."""
    from mcap.reader import make_reader

    if not path.is_file():
        raise FileNotFoundError(path)
    metadata = _read_episode_metadata(path)

    with path.open("rb") as stream:
        reader = make_reader(stream)
        summary = reader.get_summary()
        if summary is None:
            raise ValueError(f"{path} has no MCAP summary")
        topics = {channel.topic for channel in summary.channels.values()}

        selected = {
            "d435i": _find_one_topic(topics, "/camera/d435i/"),
            "d405": _find_one_topic(topics, "/camera/d405/"),
            "tactile_left": _find_one_topic(topics, "/observation/paxini/tactile_left/"),
            "tactile_right": _find_one_topic(topics, "/observation/paxini/tactile_right/"),
        }
        selected.update(
            {name: _find_one_topic(topics, fragment) for name, fragment in STATE_FRAGMENTS.items()}
        )
        for name, fragment in ACTION_FRAGMENTS.items():
            if name in OPTIONAL_ACTION_NAMES:
                topic = _find_optional_topic(topics, fragment)
                if topic is not None:
                    selected[name] = topic
            else:
                selected[name] = _find_one_topic(topics, fragment)
        selected_topics = set(selected.values())

        records: dict[str, list[tuple[int, bytes]]] = {topic: [] for topic in selected_topics}
        for _schema, channel, message in reader.iter_messages(log_time_order=False):
            if channel.topic in selected_topics:
                records[channel.topic].append((message.log_time, bytes(message.data)))

    missing = [topic for topic, messages in records.items() if not messages]
    if missing:
        raise ValueError(f"selected topics with no messages: {missing}")

    all_times = [time for messages in records.values() for time, _ in messages]
    fallback_start = min(all_times)
    fallback_stop = max(all_times)
    start_ns = int(metadata.get("start_time_us", fallback_start // 1000)) * 1000
    stop_ns = int(metadata.get("stop_time_us", fallback_stop // 1000)) * 1000
    if stop_ns <= start_ns:
        start_ns, stop_ns = fallback_start, fallback_stop
    duration = (stop_ns - start_ns) / 1e9

    return EpisodeData(
        metadata=metadata,
        duration=duration,
        d435i=_build_video_series(selected["d435i"], records[selected["d435i"]], start_ns),
        d405=_build_video_series(selected["d405"], records[selected["d405"]], start_ns),
        tactile_left=_build_tactile_series(
            selected["tactile_left"], records[selected["tactile_left"]], start_ns
        ),
        tactile_right=_build_tactile_series(
            selected["tactile_right"], records[selected["tactile_right"]], start_ns
        ),
        states={
            name: _build_joint_series(topic, records[topic], start_ns)
            for name, topic in selected.items()
            if name in STATE_FRAGMENTS
        },
        actions={
            name: _build_joint_series(topic, records[topic], start_ns)
            for name, topic in selected.items()
            if name in ACTION_FRAGMENTS
        },
    )


# ---------------------------------------------------------------------------
# Plot construction and image panels


def _graphics() -> tuple[Any, Any, Any, Any, Any]:
    """Import render-only packages after unit-testable parsing functions exist."""
    import matplotlib

    matplotlib.use("Agg")
    import matplotlib.pyplot as plt
    from matplotlib import colormaps
    from PIL import Image, ImageDraw, ImageFont

    return plt, colormaps, Image, ImageDraw, ImageFont


def _font(size: int) -> Any:
    _, _, _, _, image_font = _graphics()
    for candidate in (
        "/usr/share/fonts/truetype/dejavu/DejaVuSans.ttf",
        "/usr/share/fonts/truetype/liberation2/LiberationSans-Regular.ttf",
    ):
        if Path(candidate).is_file():
            return image_font.truetype(candidate, size)
    return image_font.load_default()


def _label_values(
    series: JointSeries, field: int, preferred: list[str] | None = None
) -> tuple[np.ndarray, list[str]]:
    values = series.values[:, :, field]
    if preferred is not None and len(preferred) == values.shape[1]:
        return values, preferred
    return values, series.names


def _plot_lines(
    axis: Any, times: np.ndarray, values: np.ndarray, labels: list[str], title: str
) -> None:
    plotted = 0
    for index, label in enumerate(labels):
        if index >= values.shape[1]:
            break
        column = values[:, index]
        valid = np.isfinite(column)
        if np.any(valid):
            axis.plot(times[valid], column[valid], linewidth=0.65, label=label)
            plotted += 1
    axis.set_title(title, fontsize=8, pad=3)
    axis.grid(alpha=0.22, linewidth=0.45)
    axis.tick_params(labelsize=6, length=2)
    if plotted and values.shape[1] <= 8:
        axis.legend(fontsize=5.2, ncol=min(4, values.shape[1]), loc="upper right", framealpha=0.3)


def _chart_from_figure(figure: Any, axes: Iterable[Any]) -> ChartImage:
    plt, _, image_module, _, _ = _graphics()
    figure.canvas.draw()
    rgba = np.asarray(figure.canvas.buffer_rgba())
    image = image_module.fromarray(rgba[:, :, :3].copy(), mode="RGB")
    width, height = image.size
    regions: list[tuple[int, int, int, int]] = []
    for axis in axes:
        if not axis.axison:
            continue
        box = axis.get_position()
        regions.append(
            (
                round(box.x0 * width),
                round((1.0 - box.y1) * height),
                round(box.x1 * width),
                round((1.0 - box.y0) * height),
            )
        )
    plt.close(figure)
    return ChartImage(image, regions)


def render_state_chart(states: dict[str, JointSeries], duration: float) -> ChartImage:
    plt, _, _, _, _ = _graphics()
    figure, axes = plt.subplots(3, 2, figsize=(PLOT_WIDTH / 100, PLOT_HEIGHT / 100), dpi=100)
    figure.patch.set_facecolor("#10151d")
    flat = list(axes.flat)
    for axis in flat:
        axis.set_facecolor("#151d28")
        axis.xaxis.label.set_color("#d8dde6")
        axis.yaxis.label.set_color("#d8dde6")
        axis.title.set_color("#f4f7fb")
        axis.tick_params(colors="#d8dde6")
        for spine in axis.spines.values():
            spine.set_color("#6d7786")
        axis.set_xlim(0.0, duration)

    arm_labels = [f"j{i}" for i in range(7)]
    for key, title, axis in (
        ("joint_position", "Arm joint position [rad]", flat[0]),
        ("joint_velocity", "Arm joint velocity [rad/s]", flat[1]),
        ("joint_effort", "Arm joint effort [Nm]", flat[2]),
    ):
        series = states[key]
        values, labels = _label_values(series, 0, arm_labels)
        _plot_lines(axis, series.times, values, labels, title)

    pose = states["end_effector_pose"]
    pose_values, _ = _label_values(pose, 0)
    _plot_lines(flat[3], pose.times, pose_values[:, :3], ["x", "y", "z"], "EEF position [m]")
    _plot_lines(
        flat[4],
        pose.times,
        pose_values[:, 3:7],
        ["qx", "qy", "qz", "qw"],
        "EEF orientation quaternion",
    )

    grip_pos = states["gripper_position"]
    grip_effort = states["gripper_effort"]
    _plot_lines(
        flat[5],
        grip_pos.times,
        grip_pos.values[:, :, 0],
        ["parallel position"],
        "Gripper position [m] (all recorded gripper state)",
    )
    effort = grip_effort.values[:, :, 0]
    valid = np.isfinite(effort[:, 0])
    if np.any(valid):
        effort_axis = flat[5].twinx()
        effort_axis.plot(
            grip_effort.times[valid],
            effort[valid, 0],
            color="#ffb000",
            linewidth=0.65,
            label="parallel effort",
        )
        effort_axis.tick_params(axis="y", labelsize=6, colors="#ffb000")
        effort_axis.set_ylabel("effort [N]", fontsize=6, color="#ffb000")

    figure.suptitle(
        "Nero observation / state — all recorded scalar values",
        color="#f4f7fb",
        fontsize=10,
        y=0.995,
    )
    figure.tight_layout(pad=0.8, rect=(0, 0, 1, 0.975))
    return _chart_from_figure(figure, flat)


def render_action_chart(actions: dict[str, JointSeries], duration: float) -> ChartImage:
    plt, _, _, _, _ = _graphics()
    figure, axes = plt.subplots(
        3,
        2,
        figsize=(PLOT_WIDTH / 100, PLOT_HEIGHT / 100),
        dpi=100,
    )
    figure.patch.set_facecolor("#10151d")
    flat = list(axes.flat)
    for axis in flat:
        axis.set_facecolor("#151d28")
        axis.xaxis.label.set_color("#d8dde6")
        axis.yaxis.label.set_color("#d8dde6")
        axis.title.set_color("#f4f7fb")
        axis.tick_params(colors="#d8dde6")
        for spine in axis.spines.values():
            spine.set_color("#6d7786")
        axis.set_xlim(0.0, duration)

    pose = actions["end_pose"]
    pose_values = pose.values[:, :, 0]
    _plot_lines(
        flat[0],
        pose.times,
        pose_values[:, :3],
        ["x", "y", "z"],
        "Arm end-pose action: position [m]",
    )
    _plot_lines(
        flat[1],
        pose.times,
        pose_values[:, 3:7],
        ["qx", "qy", "qz", "qw"],
        "Arm end-pose action: orientation",
    )

    joint_action = actions.get("joint_position_ik")
    if joint_action is None:
        for axis, suffix in zip(flat[2:4], ("j0-j3", "j4-j6"), strict=True):
            axis.set_title(f"Arm IK joint-position action: {suffix} [rad]", fontsize=8, pad=3)
            axis.text(
                0.5,
                0.5,
                "Not recorded in this MCAP",
                ha="center",
                va="center",
                fontsize=9,
                color="#b9c4d2",
                transform=axis.transAxes,
            )
    else:
        joint_values = joint_action.values[:, :, 0]
        split = min(4, joint_values.shape[1])
        labels = joint_action.names
        _plot_lines(
            flat[2],
            joint_action.times,
            joint_values[:, :split],
            labels[:split],
            "Arm IK joint-position action: j0-j3 [rad]",
        )
        if split < joint_values.shape[1]:
            _plot_lines(
                flat[3],
                joint_action.times,
                joint_values[:, split:],
                labels[split:],
                "Arm IK joint-position action: j4-j6 [rad]",
            )
        else:
            flat[3].set_title("Arm IK joint-position action: remaining joints", fontsize=8, pad=3)
            flat[3].text(
                0.5,
                0.5,
                "No additional joints",
                ha="center",
                va="center",
                fontsize=9,
                color="#b9c4d2",
                transform=flat[3].transAxes,
            )

    gripper = actions["gripper_mit"]
    _plot_lines(
        flat[4],
        gripper.times,
        gripper.values[:, :, 0],
        ["position"],
        "Gripper MIT action: position [m]",
    )
    velocity_effort = np.column_stack((gripper.values[:, :, 1], gripper.values[:, :, 3]))
    if has_recorded_values(velocity_effort):
        _plot_lines(
            flat[5],
            gripper.times,
            velocity_effort,
            ["velocity [m/s]", "effort [N]"],
            "Gripper MIT action: velocity and effort",
        )
    else:
        flat[5].set_title("Gripper MIT action: velocity and effort", fontsize=8, pad=3)
        flat[5].text(
            0.5,
            0.5,
            "Not recorded in this MCAP\n(position command is shown at left)",
            ha="center",
            va="center",
            fontsize=9,
            color="#b9c4d2",
            transform=flat[5].transAxes,
        )

    figure.suptitle(
        "Nero action — all recorded command scalar values", color="#f4f7fb", fontsize=10, y=0.995
    )
    figure.tight_layout(pad=0.85, rect=(0, 0, 1, 0.975))
    return _chart_from_figure(figure, flat)


def with_cursor(chart: ChartImage, time_s: float, duration: float) -> Any:
    _, _, _, image_draw, _ = _graphics()
    image = chart.image.copy()
    drawer = image_draw.Draw(image)
    ratio = 0.0 if duration <= 0 else float(np.clip(time_s / duration, 0.0, 1.0))
    for left, top, right, bottom in chart.cursor_regions:
        x = round(left + ratio * (right - left))
        drawer.line((x, top, x, bottom), fill="#ff4050", width=2)
    return image


def _paste_contain(canvas: Any, image: Any, box: tuple[int, int, int, int]) -> None:
    from PIL import Image

    left, top, right, bottom = box
    target_w, target_h = right - left, bottom - top
    scale = min(target_w / image.width, target_h / image.height)
    resized = image.resize(
        (max(1, round(image.width * scale)), max(1, round(image.height * scale))),
        resample=Image.Resampling.LANCZOS,
    )
    x = left + (target_w - resized.width) // 2
    y = top + (target_h - resized.height) // 2
    canvas.paste(resized, (x, y))


def rgb_panel(rgb: np.ndarray | None, title: str) -> Any:
    _, _, image_module, image_draw, _ = _graphics()
    panel = image_module.new("RGB", (PANEL_WIDTH, SENSOR_HEIGHT), "#111923")
    drawer = image_draw.Draw(panel)
    drawer.text((12, 8), title, font=_font(20), fill="#f4f7fb")
    if rgb is None:
        drawer.text(
            (PANEL_WIDTH // 2 - 82, SENSOR_HEIGHT // 2),
            "no decoded frame",
            font=_font(18),
            fill="#ff8f80",
        )
    else:
        _paste_contain(
            panel,
            image_module.fromarray(rgb, mode="RGB"),
            (0, 38, PANEL_WIDTH, SENSOR_HEIGHT),
        )
    return panel


def _tactile_percentile_ceiling(values: np.ndarray) -> float:
    finite = values[np.isfinite(values)]
    if finite.size == 0:
        return 1.0
    ceiling = float(np.percentile(finite, TACTILE_PERCENTILE))
    return max(ceiling, 1e-6)


def tactile_force_scale(*series: TactileSeries) -> TactileScale:
    """Calculate one robust visual scale shared by both tactile arrays."""
    forces = np.concatenate(
        [tactile.points[:, :, 3:6].reshape(-1, 3) for tactile in series],
        axis=0,
    ).astype(np.float64, copy=False)
    return TactileScale(
        normal_max=_tactile_percentile_ceiling(np.abs(forces[:, 2])),
        shear_max=_tactile_percentile_ceiling(np.linalg.norm(forces[:, :2], axis=1)),
        magnitude_max=_tactile_percentile_ceiling(np.linalg.norm(forces, axis=1)),
    )


def tactile_glyph_values(
    points: np.ndarray,
    scale: TactileScale,
) -> tuple[np.ndarray, np.ndarray, np.ndarray]:
    """Return normal colour levels, circle radii, and image-space XY arrows.

    Positive sensor-local X points right.  Positive sensor-local Y points up,
    hence the sign inversion for the image-space arrow Y component.
    """
    if points.ndim != 2 or points.shape[1] != 6:
        raise ValueError("tactile glyphs expect [point_count, x, y, z, fx, fy, fz]")
    forces = points[:, 3:6].astype(np.float64, copy=False)
    normal_level = np.clip(np.abs(forces[:, 2]) / scale.normal_max, 0.0, 1.0)
    magnitude = np.linalg.norm(forces, axis=1)
    magnitude_level = np.clip(magnitude / scale.magnitude_max, 0.0, 1.0)
    radii = TAXEL_MIN_RADIUS + (TAXEL_MAX_RADIUS - TAXEL_MIN_RADIUS) * np.sqrt(magnitude_level)

    shear = np.linalg.norm(forces[:, :2], axis=1)
    shear_level = np.clip(shear / scale.shear_max, 0.0, 1.0)
    arrow_lengths = TAXEL_MAX_ARROW_LENGTH * np.sqrt(shear_level)
    arrow_offsets = np.zeros((len(points), 2), dtype=np.float64)
    nonzero = shear > 1e-9
    arrow_offsets[nonzero, 0] = forces[nonzero, 0] / shear[nonzero] * arrow_lengths[nonzero]
    arrow_offsets[nonzero, 1] = -forces[nonzero, 1] / shear[nonzero] * arrow_lengths[nonzero]
    return normal_level, radii, arrow_offsets


def taxel_pixel_positions(
    points: np.ndarray,
    *,
    left: int,
    top: int,
    width: int,
    height: int,
    padding: int,
) -> np.ndarray:
    """Map recorded sensor-local x/y millimetres to image pixel coordinates.

    PaXini S1610 packet order is a vendor transport order, not raster order.
    This function deliberately derives placement only from each stored x/y pair;
    y increases upward in the rendered sensor-local view.
    """
    if points.ndim != 2 or points.shape[1] < 2 or points.shape[0] == 0:
        raise ValueError("tactile points must have shape [point_count, at least x/y]")
    xy = points[:, :2].astype(np.float64, copy=False)
    x_min, y_min = np.min(xy, axis=0)
    x_max, y_max = np.max(xy, axis=0)
    x_span = max(float(x_max - x_min), 1e-9)
    y_span = max(float(y_max - y_min), 1e-9)
    display_width = width - 2 * padding
    display_height = height - 2 * padding
    if display_width <= 0 or display_height <= 0:
        raise ValueError("tactile display box is smaller than its padding")
    pixels = np.empty((len(points), 2), dtype=np.float64)
    pixels[:, 0] = left + padding + (xy[:, 0] - x_min) / x_span * display_width
    pixels[:, 1] = top + padding + (y_max - xy[:, 1]) / y_span * display_height
    return pixels


def _draw_arrow(
    drawer: Any,
    start: tuple[float, float],
    offset: tuple[float, float],
    *,
    color: str,
) -> None:
    length = math.hypot(*offset)
    if length < 2.0:
        return
    start_x, start_y = start
    offset_x, offset_y = offset
    end_x = start_x + offset_x
    end_y = start_y + offset_y
    unit_x = offset_x / length
    unit_y = offset_y / length
    perpendicular_x = -unit_y
    perpendicular_y = unit_x
    head_length = min(8.0, max(4.0, length * 0.32))
    head_width = head_length * 0.55
    base_x = end_x - unit_x * head_length
    base_y = end_y - unit_y * head_length
    line = (round(start_x), round(start_y), round(end_x), round(end_y))
    drawer.line(line, fill="#06101a", width=5)
    drawer.line(line, fill=color, width=2)
    drawer.polygon(
        (
            (round(end_x), round(end_y)),
            (
                round(base_x + perpendicular_x * head_width),
                round(base_y + perpendicular_y * head_width),
            ),
            (
                round(base_x - perpendicular_x * head_width),
                round(base_y - perpendicular_y * head_width),
            ),
        ),
        fill=color,
    )


def tactile_panel(points: np.ndarray, title: str, scale: TactileScale) -> Any:
    _, colormaps, image_module, image_draw, _ = _graphics()
    if points.ndim != 2 or points.shape[1] != 6:
        raise ValueError("tactile panel expects [point_count, x, y, z, fx, fy, fz]")
    panel = image_module.new("RGB", (PANEL_WIDTH, SENSOR_HEIGHT), "#111923")
    drawer = image_draw.Draw(panel)
    drawer.text((12, 8), title, font=_font(20), fill="#f4f7fb")

    cmap = colormaps.get_cmap("inferno")
    normal_level, radii, arrow_offsets = tactile_glyph_values(points, scale)
    colours = (cmap(normal_level)[:, :3] * 255).astype(np.uint8)
    map_left, map_top, map_width, map_height = 28, 55, 340, 335
    pixels = taxel_pixel_positions(
        points, left=map_left, top=map_top, width=map_width, height=map_height, padding=22
    )
    drawer.rectangle(
        (map_left, map_top, map_left + map_width, map_top + map_height), outline="#6d7786", width=1
    )
    for center, colour, radius in zip(pixels, colours, radii, strict=True):
        x, y = map(float, center)
        drawer.ellipse(
            (round(x - radius), round(y - radius), round(x + radius), round(y + radius)),
            fill=tuple(int(component) for component in colour),
            outline="#e8e8e8",
            width=1,
        )
    for center, offset in zip(pixels, arrow_offsets, strict=True):
        _draw_arrow(
            drawer,
            tuple(map(float, center)),
            tuple(map(float, offset)),
            color="#65dcff",
        )

    axis_origin = (350.0, 42.0)
    _draw_arrow(drawer, axis_origin, (28.0, 0.0), color="#d8dde6")
    _draw_arrow(drawer, axis_origin, (0.0, -28.0), color="#d8dde6")
    drawer.text((380, 33), "+x", font=_font(11), fill="#d8dde6")
    drawer.text((333, 4), "+y", font=_font(11), fill="#d8dde6")

    bar_x = map_left + map_width + 32
    bar_y = map_top
    bar_h = map_height
    gradient = np.linspace(1.0, 0.0, bar_h, dtype=np.float32)[:, None]
    bar_rgb = (cmap(gradient)[:, :, :3] * 255).astype(np.uint8)
    bar = image_module.fromarray(bar_rgb, mode="RGB").resize(
        (26, bar_h), resample=image_module.Resampling.NEAREST
    )
    panel.paste(bar, (bar_x, bar_y))
    drawer.rectangle((bar_x, bar_y, bar_x + 26, bar_y + bar_h), outline="#e8e8e8", width=1)
    drawer.text((bar_x + 34, bar_y - 4), f"{scale.normal_max:.2f}", font=_font(14), fill="#d8dde6")
    drawer.text((bar_x + 34, bar_y + bar_h - 15), "0.00", font=_font(14), fill="#d8dde6")
    drawer.text((bar_x - 3, bar_y + bar_h + 9), "|Fz| [N]", font=_font(14), fill="#d8dde6")
    drawer.text(
        (12, SENSOR_HEIGHT - 31),
        "color=|Fz|; size=|F|; arrow=(Fx,Fy)",
        font=_font(12),
        fill="#b9c4d2",
    )
    drawer.text(
        (12, SENSOR_HEIGHT - 16),
        f"p{TACTILE_PERCENTILE:g} scales: z={scale.normal_max:.2f}, total={scale.magnitude_max:.2f}, xy={scale.shear_max:.2f} N",
        font=_font(11),
        fill="#8f9dad",
    )
    return panel


# ---------------------------------------------------------------------------
# Sequential H.264 decode and MP4 writer


class SequentialH264Decoder:
    """Decode Annex-B packets in order and retain only the current RGB frame."""

    def __init__(self, series: VideoSeries) -> None:
        import av

        self.series = series
        self.decoder = av.CodecContext.create("h264", "r")
        self.packet_index = -1
        self.last_image: np.ndarray | None = None

    def image_at(self, packet_index: int) -> np.ndarray | None:
        if packet_index < self.packet_index:
            raise RuntimeError("video packet selection must be monotonic")
        import av

        while self.packet_index < packet_index:
            self.packet_index += 1
            packet = av.Packet(self.series.packets[self.packet_index])
            try:
                decoded = self.decoder.decode(packet)
            except Exception as exc:  # Decoder errors should not discard the full episode review.
                print(
                    f"warning: {self.series.topic}: H.264 packet {self.packet_index} failed to decode: {exc}",
                    file=sys.stderr,
                )
                continue
            if decoded:
                self.last_image = decoded[-1].to_ndarray(format="rgb24")
        return self.last_image


def _write_video_frame(container: Any, stream: Any, image: Any) -> None:
    import av

    frame = av.VideoFrame.from_ndarray(np.asarray(image), format="rgb24")
    for packet in stream.encode(frame):
        container.mux(packet)


def render_episode(
    episode: EpisodeData,
    output: Path,
    fps: int,
    crf: int,
    max_frames: int | None,
) -> int:
    """Render the complete six-panel video and return the number of frames written."""
    import av
    from PIL import Image, ImageDraw

    if fps <= 0:
        raise ValueError("fps must be positive")
    frame_count = max(1, math.ceil(episode.duration * fps))
    if max_frames is not None:
        frame_count = min(frame_count, max_frames)
    timeline = np.arange(frame_count, dtype=np.float64) / fps
    d435_indices = nearest_indices(episode.d435i.times, timeline)
    d405_indices = nearest_indices(episode.d405.times, timeline)
    left_indices = nearest_indices(episode.tactile_left.times, timeline)
    right_indices = nearest_indices(episode.tactile_right.times, timeline)
    tactile_scale = tactile_force_scale(episode.tactile_left, episode.tactile_right)
    state_chart = render_state_chart(episode.states, episode.duration)
    action_chart = render_action_chart(episode.actions, episode.duration)

    output.parent.mkdir(parents=True, exist_ok=True)
    d435_decoder = SequentialH264Decoder(episode.d435i)
    d405_decoder = SequentialH264Decoder(episode.d405)
    task = episode.metadata.get("task", "Rollio MCAP episode")
    scene = episode.metadata.get("scene_id", "unknown scene")

    with av.open(str(output), mode="w") as container:
        stream = container.add_stream("libx264", rate=fps)
        stream.width = WIDTH
        stream.height = HEIGHT
        stream.pix_fmt = "yuv420p"
        stream.options = {"crf": str(crf), "preset": "medium"}

        for frame_number, time_s in enumerate(timeline):
            canvas = Image.new("RGB", (WIDTH, HEIGHT), "#0d121a")
            header = ImageDraw.Draw(canvas)
            header.text(
                (18, 12),
                f"{task}   |   scene={scene}   |   t={time_s:05.2f}/{episode.duration:.2f}s",
                font=_font(21),
                fill="#f4f7fb",
            )

            rgb_a = d435_decoder.image_at(int(d435_indices[frame_number]))
            rgb_b = d405_decoder.image_at(int(d405_indices[frame_number]))
            panels = (
                rgb_panel(rgb_a, "D435i RGB"),
                rgb_panel(rgb_b, "D405 RGB"),
                tactile_panel(
                    episode.tactile_left.points[left_indices[frame_number]],
                    "PaXini tactile — left",
                    tactile_scale,
                ),
                tactile_panel(
                    episode.tactile_right.points[right_indices[frame_number]],
                    "PaXini tactile — right",
                    tactile_scale,
                ),
            )
            for panel_index, panel in enumerate(panels):
                canvas.paste(panel, (panel_index * PANEL_WIDTH, HEADER_HEIGHT))
            canvas.paste(
                with_cursor(state_chart, time_s, episode.duration),
                (0, HEADER_HEIGHT + SENSOR_HEIGHT),
            )
            canvas.paste(
                with_cursor(action_chart, time_s, episode.duration),
                (PLOT_WIDTH, HEADER_HEIGHT + SENSOR_HEIGHT),
            )
            _write_video_frame(container, stream, canvas)

            if (
                frame_number == 0
                or (frame_number + 1) % fps == 0
                or frame_number + 1 == frame_count
            ):
                print(f"rendered {frame_number + 1}/{frame_count} frames", flush=True)

        for packet in stream.encode():
            container.mux(packet)
    return frame_count


# ---------------------------------------------------------------------------
# CLI


def _default_output(mcap_path: Path) -> Path:
    return mcap_path.with_name("episode_visualization.mp4")


def parse_args(argv: list[str] | None = None) -> argparse.Namespace:
    parser = argparse.ArgumentParser(
        description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter
    )
    parser.add_argument("mcap", type=Path, help="Path to one Rollio episode.mcap file.")
    parser.add_argument("--output", "-o", type=Path, help="Output MP4 path (default: beside MCAP).")
    parser.add_argument("--fps", type=int, default=30, help="Output frame rate (default: 30).")
    parser.add_argument(
        "--crf",
        type=int,
        default=20,
        help="libx264 quality CRF; lower is higher quality (default: 20).",
    )
    parser.add_argument(
        "--max-frames",
        type=int,
        help="Render only this many initial frames; useful for a fast smoke test.",
    )
    return parser.parse_args(argv)


def main(argv: list[str] | None = None) -> int:
    args = parse_args(argv)
    if args.max_frames is not None and args.max_frames <= 0:
        raise ValueError("--max-frames must be positive")
    episode = load_episode(args.mcap)
    print(f"loaded {args.mcap}")
    print(f"duration: {episode.duration:.3f} s")
    print(f"D435i: {episode.d435i.topic} ({len(episode.d435i.packets)} packets)")
    print(f"D405: {episode.d405.topic} ({len(episode.d405.packets)} packets)")
    print(f"tactile left: {episode.tactile_left.topic} ({len(episode.tactile_left.times)} samples)")
    print(
        f"tactile right: {episode.tactile_right.topic} ({len(episode.tactile_right.times)} samples)"
    )
    print("state topics:")
    for name, series in episode.states.items():
        print(
            f"  {name}: {series.topic} ({len(series.times)} samples, {series.values.shape[1]} values)"
        )
    print("action topics:")
    for name, series in episode.actions.items():
        print(
            f"  {name}: {series.topic} ({len(series.times)} samples, {series.values.shape[1]} values)"
        )

    output = args.output or _default_output(args.mcap)
    count = render_episode(episode, output, args.fps, args.crf, args.max_frames)
    print(f"wrote {output} ({count} frames, {args.fps} FPS)")
    return 0


if __name__ == "__main__":
    try:
        raise SystemExit(main())
    except (FileNotFoundError, FlatbufferError, ValueError, RuntimeError) as exc:
        print(f"error: {exc}", file=sys.stderr)
        raise SystemExit(2) from exc
