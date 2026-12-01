from __future__ import annotations

import flatbuffers
import numpy as np
import pytest

from visualize_mcap_episode import (
    TactileScale,
    _find_optional_topic,
    nearest_indices,
    parse_compressed_video,
    tactile_glyph_values,
)


def _compressed_video_payload(data: bytes) -> bytes:
    """Build the one field needed by foxglove.CompressedVideo for parser tests."""
    builder = flatbuffers.Builder(64)
    data_offset = builder.CreateByteVector(data)
    builder.StartObject(4)
    builder.PrependUOffsetTRelativeSlot(2, data_offset, 0)
    root = builder.EndObject()
    builder.Finish(root)
    return bytes(builder.Output())


def test_nearest_indices_uses_the_closest_timestamp_and_clamps_edges() -> None:
    source = np.array([0.0, 0.10, 0.20])
    targets = np.array([-0.01, 0.08, 0.18, 0.31])

    np.testing.assert_array_equal(nearest_indices(source, targets), np.array([0, 1, 2, 2]))


def test_parse_compressed_video_reads_annex_b_payload() -> None:
    payload = b"\x00\x00\x00\x01\x65\x88\x84"

    assert parse_compressed_video(_compressed_video_payload(payload)) == payload


def test_paste_contain_resizes_a_pillow_image() -> None:
    from PIL import Image

    from visualize_mcap_episode import _paste_contain

    canvas = Image.new("RGB", (40, 20), "black")
    _paste_contain(canvas, Image.new("RGB", (10, 10), "white"), (0, 0, 40, 20))

    assert canvas.getpixel((20, 10)) == (255, 255, 255)


def test_has_recorded_values_excludes_all_missing_joint_fields() -> None:
    from visualize_mcap_episode import has_recorded_values

    assert not has_recorded_values(np.array([[np.nan, np.nan]]))
    assert has_recorded_values(np.array([[np.nan, 0.0]]))


def test_taxel_pixel_positions_follow_recorded_sensor_xy_not_payload_order() -> None:
    from visualize_mcap_episode import taxel_pixel_positions

    # The first row deliberately has a larger x than the second: payload order
    # must not dictate horizontal display order.
    points = np.array(
        [
            [10.0, 10.0, 0.0, 0.0, 0.0, 0.0],
            [-10.0, 10.0, 0.0, 0.0, 0.0, 0.0],
            [0.0, 20.0, 0.0, 0.0, 0.0, 0.0],
        ]
    )

    pixels = taxel_pixel_positions(points, left=10, top=20, width=100, height=100, padding=10)

    assert pixels[1, 0] < pixels[0, 0]  # x=-10 appears left of x=+10
    assert pixels[2, 1] < pixels[0, 1]  # larger physical y appears higher in the image


def test_tactile_glyphs_encode_fz_colour_total_size_and_xy_arrow() -> None:
    points = np.array(
        [
            [0.0, 0.0, 0.0, 0.0, 0.0, 2.0],
            [0.0, 0.0, 0.0, 3.0, 4.0, 2.0],
            [0.0, 0.0, 0.0, 1.0, 1.0, 2.0],
        ]
    )
    scale = TactileScale(normal_max=4.0, shear_max=5.0, magnitude_max=np.sqrt(29.0))

    normal_level, radii, arrow_offsets = tactile_glyph_values(points, scale)

    np.testing.assert_allclose(normal_level, [0.5, 0.5, 0.5])
    assert radii[1] > radii[0]
    np.testing.assert_array_equal(arrow_offsets[0], [0.0, 0.0])
    assert arrow_offsets[2, 0] > 0.0  # +Fx points right
    assert arrow_offsets[2, 1] < 0.0  # +Fy points up in image coordinates


def test_optional_topic_lookup_accepts_missing_and_rejects_ambiguity() -> None:
    fragment = "/action/nero/arm/joint_position_ik"

    assert _find_optional_topic(["/action/nero/arm/end_pose"], fragment) is None
    assert _find_optional_topic([fragment], fragment) == fragment
    with pytest.raises(ValueError, match="ambiguous"):
        _find_optional_topic([fragment, f"/duplicate{fragment}"], fragment)
