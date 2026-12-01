//! Frames publisher for camera-cora: opens the per-channel
//! `channel_frames_service_name(..)` iceoryx2 `publish_subscribe::<[u8]>()`
//! service with `CameraFrameHeader` as the user header and republishes decoded
//! frames as zero-copy slice payloads — wire-compatible with every other
//! Rollio camera driver (v4l2, pseudo) so the downstream consumer matches.
//!
//! Also hosts the NV12 → BGR24 conversion ported from
//! `channel_worker.cpp:406-444` (ITU-R BT.601).

use iceoryx2::prelude::*;
use rollio_types::messages::CameraFrameHeader;

/// iceoryx2 frames publisher. Like the bridge relay and the v4l2 driver, the
/// service is opened with iceoryx2 DEFAULTS for buffer/history (no explicit
/// caps) so the downstream `CameraFrameHeader` consumer matches exactly. The
/// publisher uses `initial_max_slice_len` + `PowerOfTwo` so a pathological
/// large frame grows the slot instead of failing.
pub struct FramesPublisher {
    publisher: iceoryx2::port::publisher::Publisher<ipc::Service, [u8], CameraFrameHeader>,
}

impl FramesPublisher {
    pub fn open(
        node: &Node<ipc::Service>,
        service_name: &str,
        initial_slice: usize,
    ) -> anyhow::Result<Self> {
        let name: ServiceName = service_name
            .try_into()
            .map_err(|e| anyhow::anyhow!("bad frames service name \"{service_name}\": {e}"))?;
        let service = node
            .service_builder(&name)
            .publish_subscribe::<[u8]>()
            .user_header::<CameraFrameHeader>()
            .open_or_create()
            .map_err(|e| {
                anyhow::anyhow!("open_or_create frames service \"{service_name}\": {e}")
            })?;
        let publisher = service
            .publisher_builder()
            .initial_max_slice_len(initial_slice)
            .allocation_strategy(AllocationStrategy::PowerOfTwo)
            .create()
            .map_err(|e| anyhow::anyhow!("frames publisher_builder \"{service_name}\": {e}"))?;
        Ok(Self { publisher })
    }

    /// Loan a slot sized to `payload`, stamp the header, copy the bytes and
    /// send. Mirrors the loan/write/send sequence in `cora-bridge/src/relay.rs`.
    pub fn publish(&self, hdr: CameraFrameHeader, payload: &[u8]) -> anyhow::Result<()> {
        let sample = self
            .publisher
            .loan_slice_uninit(payload.len())
            .map_err(|e| anyhow::anyhow!("frames loan_slice_uninit({}): {e}", payload.len()))?;
        let mut sample = sample;
        *sample.user_header_mut() = hdr;
        let sample = sample.write_from_slice(payload);
        sample
            .send()
            .map_err(|e| anyhow::anyhow!("frames send: {e}"))?;
        Ok(())
    }
}

/// Clamp an `i32` to a `u8` (saturating at 0 and 255).
#[inline]
fn clamp_u8(v: i32) -> u8 {
    v.clamp(0, 255) as u8
}

/// NV12 → BGR24 (ITU-R BT.601). Port of `nv12_to_bgr24` in
/// `channel_worker.cpp:406-444`.
///
/// Returns `None` for zero/odd dimensions, a `step` narrower than `width`, or a
/// `src` too short for the Y + UV planes. The output is packed BGR (3 bytes per
/// pixel, B first) of length `width * height * 3`.
pub fn nv12_to_bgr24(src: &[u8], width: u32, height: u32, step: u32) -> Option<Vec<u8>> {
    if width == 0 || height == 0 || !width.is_multiple_of(2) || !height.is_multiple_of(2) {
        return None;
    }
    let y_step = if step != 0 { step } else { width };
    if y_step < width {
        return None;
    }
    let y_len = height as usize * y_step as usize;
    let uv_len = (height / 2) as usize * y_step as usize;
    if src.len() < y_len + uv_len {
        return None;
    }

    let y_plane = &src[..y_len];
    let uv_plane = &src[y_len..];
    let (w, h, y_step) = (width as usize, height as usize, y_step as usize);
    let mut out = vec![0u8; w * h * 3];
    for y in 0..h {
        for x in 0..w {
            let y_val = y_plane[y * y_step + x] as i32;
            let uv_index = (y / 2) * y_step + (x / 2) * 2;
            let u = uv_plane[uv_index] as i32 - 128;
            let v = uv_plane[uv_index + 1] as i32 - 128;
            let c = (y_val - 16).max(0);

            let red = (298 * c + 409 * v + 128) >> 8;
            let green = (298 * c - 100 * u - 208 * v + 128) >> 8;
            let blue = (298 * c + 516 * u + 128) >> 8;

            let dst = (y * w + x) * 3;
            out[dst] = clamp_u8(blue);
            out[dst + 1] = clamp_u8(green);
            out[dst + 2] = clamp_u8(red);
        }
    }
    Some(out)
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn nv12_grey_maps_to_grey_bgr() {
        // 2x2 all-128 NV12: Y plane (4 bytes) + UV plane (2 bytes) all 128.
        let src = vec![128u8; 6];
        let out = nv12_to_bgr24(&src, 2, 2, 2).expect("2x2 grey NV12 must convert");
        assert_eq!(out.len(), 2 * 2 * 3);
        for px in out.chunks_exact(3) {
            let (b, g, r) = (px[0] as i32, px[1] as i32, px[2] as i32);
            // Neutral chroma (U=V=128) → near-grey: B≈G≈R.
            assert!((b - r).abs() < 24, "B={b} R={r} not near-grey");
            assert!((b - g).abs() < 24, "B={b} G={g} not near-grey");
        }
    }

    #[test]
    fn nv12_rejects_odd_dims() {
        // 3x2 has odd width → rejected.
        let src = vec![128u8; 3 * 2 + 3];
        assert!(nv12_to_bgr24(&src, 3, 2, 3).is_none());
    }

    #[test]
    fn nv12_rejects_short_src() {
        // 2x2 needs 6 bytes; give 5.
        let src = vec![128u8; 5];
        assert!(nv12_to_bgr24(&src, 2, 2, 2).is_none());
    }
}
