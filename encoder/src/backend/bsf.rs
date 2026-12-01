//! Minimal libav bitstream-filter wrapper.
//!
//! ffmpeg-sys-next does not expose the BSF API consistently across all
//! supported build modes, so we declare just the symbols we need. The public
//! API is stable, but `AVBSFContext` gained an `internal` pointer in
//! libavcodec 58 and lost it again in libavcodec 59. We select the matching
//! public layout from `avcodec_version()` before touching `par_in`.
//!
//! Only `mjpeg2jpeg` is exercised today — it injects a standard JFIF
//! DHT (Huffman table) segment into V4L2 / UVC MJPG frames so hardware
//! JPEG decoders can accept them. UVC strips DHT to save bandwidth,
//! citing "use the standard tables" in spec, but hardware parsers
//! generally require the DHT segment to be present in the stream.
//!
//! The wrapper is general enough to plug other BSFs in later
//! (e.g. `h264_mp4toannexb` if a future camera publishes AVCC).
//!
//! Lifetime: the safe wrapper owns the AVBSFContext and frees it on
//! Drop. Filter and codec-parameters pointers internal to the context
//! belong to libav; we never read them after free.
//!
//! Reentrancy: a BSF context is not internally synchronised. Each
//! NVIDIA session owns its own context; no sharing across threads.
//!
//! Error model: the C API returns negative `int` on error. We surface
//! these as `EncoderError::message` with the libav rc embedded so
//! callers can diagnose against `av_err2str`.

use std::ffi::{c_char, c_int, c_void, CString};
use std::ptr;

use ffmpeg::ffi as f;
use ffmpeg::packet::Mut;
use ffmpeg_next as ffmpeg;

use crate::error::{EncoderError, Result};

/// Opaque BSF descriptor returned by `av_bsf_get_by_name`. libav owns
/// it; we only ever pass the pointer through.
#[repr(C)]
struct AVBitStreamFilter {
    _opaque: [u8; 0],
}

/// Partial `AVBSFContext` layout used by libavcodec 59 and newer.
#[repr(C)]
struct AVBSFContext {
    _av_class: *const c_void,
    _filter: *const AVBitStreamFilter,
    _priv_data: *mut c_void,
    par_in: *mut f::AVCodecParameters,
    _par_out: *mut f::AVCodecParameters,
    // Remaining fields (time_base_in, time_base_out, priv_data, …)
    // intentionally elided. We never touch them.
}

/// libavcodec 58 (FFmpeg 4.x) has one additional opaque `internal` pointer
/// between `filter` and `priv_data`. The X5 BSP ships this ABI.
#[repr(C)]
struct AVBSFContextV58 {
    _av_class: *const c_void,
    _filter: *const AVBitStreamFilter,
    _internal: *mut c_void,
    _priv_data: *mut c_void,
    par_in: *mut f::AVCodecParameters,
    _par_out: *mut f::AVCodecParameters,
}

unsafe fn bsf_par_in(ctx: *mut AVBSFContext) -> Result<*mut f::AVCodecParameters> {
    let version = unsafe { f::avcodec_version() };
    let major = version >> 16;
    match major {
        58 => Ok(unsafe { (*ctx.cast::<AVBSFContextV58>()).par_in }),
        59..=62 => Ok(unsafe { (*ctx).par_in }),
        _ => Err(EncoderError::message(format!(
            "unsupported libavcodec major version {major} for mjpeg2jpeg BSF"
        ))),
    }
}

extern "C" {
    fn av_bsf_get_by_name(name: *const c_char) -> *const AVBitStreamFilter;
    fn av_bsf_alloc(filter: *const AVBitStreamFilter, ctx: *mut *mut AVBSFContext) -> c_int;
    fn av_bsf_init(ctx: *mut AVBSFContext) -> c_int;
    fn av_bsf_send_packet(ctx: *mut AVBSFContext, pkt: *mut f::AVPacket) -> c_int;
    fn av_bsf_receive_packet(ctx: *mut AVBSFContext, pkt: *mut f::AVPacket) -> c_int;
    fn av_bsf_free(ctx: *mut *mut AVBSFContext);
}

/// Safe wrapper around an `mjpeg2jpeg` BSF context. Transforms each
/// MJPG packet by prepending a standard JFIF DHT segment, then hands
/// the packet back to the caller for forwarding to a hardware decoder.
pub struct Mjpeg2JpegBsf {
    ctx: *mut AVBSFContext,
}

// The underlying AVBSFContext is not Sync (no internal locking), but
// each encoder session owns one BSF used from a single thread.
// `Send` is the only one we need; mirror the ffmpeg-next convention.
unsafe impl Send for Mjpeg2JpegBsf {}

impl Mjpeg2JpegBsf {
    /// Allocate, configure for MJPEG input, and init the BSF. The
    /// width / height we set on `par_in` are advisory — `mjpeg2jpeg`
    /// itself doesn't read them, but `av_bsf_init` validates that
    /// `codec_id` is what the named BSF supports.
    pub fn new() -> Result<Self> {
        let name = CString::new("mjpeg2jpeg").unwrap();
        let filter = unsafe { av_bsf_get_by_name(name.as_ptr()) };
        if filter.is_null() {
            return Err(EncoderError::message(
                "BSF `mjpeg2jpeg` not registered in libavcodec (hardware MJPG decode requires it)",
            ));
        }
        let mut ctx: *mut AVBSFContext = ptr::null_mut();
        let rc = unsafe { av_bsf_alloc(filter, &mut ctx as *mut _) };
        if rc < 0 || ctx.is_null() {
            return Err(EncoderError::message(format!(
                "av_bsf_alloc(mjpeg2jpeg) failed: rc={rc}"
            )));
        }
        unsafe {
            let par_in = match bsf_par_in(ctx) {
                Ok(par_in) => par_in,
                Err(error) => {
                    av_bsf_free(&mut ctx as *mut _);
                    return Err(error);
                }
            };
            if par_in.is_null() {
                av_bsf_free(&mut ctx as *mut _);
                return Err(EncoderError::message(
                    "av_bsf_alloc returned a context with null par_in",
                ));
            }
            (*par_in).codec_type = f::AVMediaType::AVMEDIA_TYPE_VIDEO;
            (*par_in).codec_id = f::AVCodecID::AV_CODEC_ID_MJPEG;
        }
        let rc = unsafe { av_bsf_init(ctx) };
        if rc < 0 {
            unsafe { av_bsf_free(&mut ctx as *mut _) };
            return Err(EncoderError::message(format!(
                "av_bsf_init(mjpeg2jpeg) failed: rc={rc}"
            )));
        }
        Ok(Self { ctx })
    }

    /// Run one MJPG packet through the BSF in place. On success the
    /// caller can hand the (now-JFIF-compliant) packet to
    /// `mjpeg_cuvid`. The BSF is documented to produce exactly one
    /// output packet per input packet for `mjpeg2jpeg`, so the
    /// receive loop runs once; we still drain to be defensive against
    /// future filter variants.
    pub fn filter(&mut self, packet: &mut ffmpeg::Packet) -> Result<()> {
        let input = packet
            .data()
            .ok_or_else(|| EncoderError::message("mjpeg2jpeg input packet has no payload"))?;
        if jpeg_has_dht(input)? {
            return Ok(());
        }

        // Hand ownership of the source packet over to the BSF; the
        // libav contract is that `av_bsf_send_packet` consumes the
        // input packet (after which it's empty), and
        // `av_bsf_receive_packet` fills it with the transformed
        // payload. We use the same Packet struct for both ends.
        let rc = unsafe { av_bsf_send_packet(self.ctx, packet.as_mut_ptr()) };
        if rc < 0 {
            return Err(EncoderError::message(format!(
                "av_bsf_send_packet(mjpeg2jpeg) failed: rc={rc}"
            )));
        }
        let rc = unsafe { av_bsf_receive_packet(self.ctx, packet.as_mut_ptr()) };
        if rc < 0 {
            return Err(EncoderError::message(format!(
                "av_bsf_receive_packet(mjpeg2jpeg) failed: rc={rc}"
            )));
        }
        // Sanity-check: mjpeg2jpeg is documented as 1-in-1-out, so a
        // second `receive_packet` must report EAGAIN. Anything else
        // (another packet, an error) is unexpected and worth
        // surfacing loudly rather than silently dropping payload.
        let mut extra = ffmpeg::Packet::empty();
        let rc = unsafe { av_bsf_receive_packet(self.ctx, extra.as_mut_ptr()) };
        if rc == f::AVERROR(f::EAGAIN) || rc == f::AVERROR_EOF {
            return Ok(());
        }
        if rc < 0 {
            return Err(EncoderError::message(format!(
                "av_bsf_receive_packet drain failed: rc={rc}"
            )));
        }
        Err(EncoderError::message(
            "mjpeg2jpeg BSF unexpectedly emitted >1 packet for one input",
        ))
    }
}

/// Return whether a JPEG carries a DHT marker before its first scan.
///
/// Entropy-coded scan bytes may contain marker-shaped byte sequences,
/// so only parse the marker stream up to SOS. Standalone markers have
/// no length; all other markers carry a big-endian length that includes
/// the two length bytes themselves.
fn jpeg_has_dht(data: &[u8]) -> Result<bool> {
    if data.len() < 2 || data[..2] != [0xff, 0xd8] {
        return Err(EncoderError::message(
            "mjpeg2jpeg input is not a JPEG stream (SOI missing)",
        ));
    }

    let mut offset = 2usize;
    while offset < data.len() {
        while offset < data.len() && data[offset] == 0xff {
            offset += 1;
        }
        if offset >= data.len() {
            break;
        }

        let marker = data[offset];
        offset += 1;
        match marker {
            0x00 => continue,
            0xc4 => return Ok(true),
            0xda | 0xd9 => return Ok(false),
            0x01 | 0xd0..=0xd8 => continue,
            _ => {
                if offset + 2 > data.len() {
                    return Err(EncoderError::message(
                        "mjpeg2jpeg input has a truncated JPEG marker length",
                    ));
                }
                let segment_len = u16::from_be_bytes([data[offset], data[offset + 1]]) as usize;
                if segment_len < 2 || offset + segment_len > data.len() {
                    return Err(EncoderError::message(
                        "mjpeg2jpeg input has an invalid JPEG marker length",
                    ));
                }
                offset += segment_len;
            }
        }
    }

    Err(EncoderError::message(
        "mjpeg2jpeg input ended before SOS or EOI",
    ))
}

impl Drop for Mjpeg2JpegBsf {
    fn drop(&mut self) {
        if !self.ctx.is_null() {
            unsafe { av_bsf_free(&mut self.ctx as *mut _) };
        }
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    /// Build a small valid JPEG bytestream via turbojpeg so the BSF
    /// has something codec-sane to chew on. Output includes JFIF
    /// APP0 + DHT + DQT + SOF + SOS + EOI.
    fn synthetic_jpeg(width: u32, height: u32) -> Vec<u8> {
        let pixel_count = (width as usize) * (height as usize) * 3;
        let pixels: Vec<u8> = (0..pixel_count).map(|i| (i & 0xff) as u8).collect();
        let mut compressor = turbojpeg::Compressor::new().expect("turbojpeg init");
        compressor.set_quality(80).expect("set quality");
        compressor
            .set_subsamp(turbojpeg::Subsamp::Sub2x2)
            .expect("set subsamp");
        let image = turbojpeg::Image {
            pixels: pixels.as_slice(),
            width: width as usize,
            pitch: (width as usize) * 3,
            height: height as usize,
            format: turbojpeg::PixelFormat::RGB,
        };
        compressor.compress_to_vec(image).expect("compress")
    }

    #[test]
    fn new_succeeds_after_ffmpeg_init() {
        crate::media::ensure_ffmpeg_initialized().expect("ffmpeg init");
        let _bsf = Mjpeg2JpegBsf::new().expect("Mjpeg2JpegBsf::new");
        // Dropping at scope exit must not crash (validates the
        // av_bsf_free path).
    }

    #[test]
    fn filter_processes_a_jpeg_packet_without_error() {
        crate::media::ensure_ffmpeg_initialized().expect("ffmpeg init");
        let mut bsf = Mjpeg2JpegBsf::new().expect("Mjpeg2JpegBsf::new");
        let jpeg = synthetic_jpeg(16, 16);
        let mut packet = ffmpeg_next::Packet::copy(&jpeg);
        bsf.filter(&mut packet).expect("filter");
        // Output size is allowed to differ (mjpeg2jpeg may inject or
        // not depending on what's already in the bitstream); main
        // thing is it didn't error and produced a non-empty packet.
        assert!(packet.size() > 0, "BSF output packet is empty");
    }

    #[test]
    fn filter_reusable_across_many_packets() {
        crate::media::ensure_ffmpeg_initialized().expect("ffmpeg init");
        let mut bsf = Mjpeg2JpegBsf::new().expect("Mjpeg2JpegBsf::new");
        for i in 0..5 {
            let jpeg = synthetic_jpeg(16 + i as u32, 16);
            let mut packet = ffmpeg_next::Packet::copy(&jpeg);
            bsf.filter(&mut packet)
                .unwrap_or_else(|e| panic!("filter on packet {i}: {e}"));
            assert!(packet.size() > 0);
        }
    }

    #[test]
    fn turbojpeg_baseline_already_jfif_so_mjpeg2jpeg_is_idempotent() {
        // mjpeg2jpeg is documented to be a no-op for already-JFIF
        // streams. Verify by comparing input/output payload bytes.
        crate::media::ensure_ffmpeg_initialized().expect("ffmpeg init");
        let mut bsf = Mjpeg2JpegBsf::new().expect("Mjpeg2JpegBsf::new");
        let jpeg = synthetic_jpeg(16, 16);
        assert!(jpeg_has_dht(&jpeg).expect("parse JPEG"));
        let mut packet = ffmpeg_next::Packet::copy(&jpeg);
        bsf.filter(&mut packet).expect("filter");
        let out = packet.data().expect("packet data");
        assert_eq!(out, jpeg, "complete JPEG should not be rewritten");
    }

    #[test]
    fn filter_injects_dht_into_uvc_style_jpeg() {
        crate::media::ensure_ffmpeg_initialized().expect("ffmpeg init");
        let mut bsf = Mjpeg2JpegBsf::new().expect("Mjpeg2JpegBsf::new");
        let jpeg = synthetic_jpeg(16, 16);
        let mut dht_less = jpeg.clone();
        while jpeg_has_dht(&dht_less).expect("parse JPEG while removing DHT") {
            let dht_start = dht_less
                .windows(2)
                .position(|window| window == [0xff, 0xc4])
                .expect("parser found a DHT marker");
            let segment_len =
                u16::from_be_bytes([dht_less[dht_start + 2], dht_less[dht_start + 3]]) as usize;
            dht_less.drain(dht_start..dht_start + 2 + segment_len);
        }
        assert!(!jpeg_has_dht(&dht_less).expect("parse DHT-less JPEG"));

        let mut packet = ffmpeg_next::Packet::copy(&dht_less);
        bsf.filter(&mut packet).expect("normalize DHT-less JPEG");
        assert!(jpeg_has_dht(packet.data().expect("packet data")).expect("parse output"));
    }
}
