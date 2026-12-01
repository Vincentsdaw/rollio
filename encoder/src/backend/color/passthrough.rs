//! Annex B H.264 passthrough.
//!
//! For cameras that publish pre-encoded H.264 directly, decoding and
//! re-encoding wastes CPU/GPU. This backend forwards the camera's NAL
//! units verbatim to the sink, rewriting only the per-packet envelope
//! fields (PTS, sequence number, source timestamp) that the encoder
//! protocol expects to be stable across the wire.
//!
//! Constraints:
//! - Output codec must be H.264 (`ColorCodec::H264`). Codec mismatch
//!   (camera publishes H.264 but config requests H.265) is *not* this
//!   backend's job; it returns false from `supports()` so the
//!   registry's `Auto` walk falls through to NVIDIA / CPU for the
//!   transcode.
//! - **No scaling.** The session's output dims must equal the
//!   first-frame source dims; mismatch is a hard error at session
//!   open. This is the architectural promise that propagates through
//!   the visualizer's `scaling_locked` flag in phase 5.
//!
//! Wire shape of one Annex B AU from a typical camera encoder
//! configured without `GLOBAL_HEADER`:
//!
//! ```text
//! Keyframe AU: [start][SPS][start][PPS][start][SEI…][start][IDR slice]
//! Delta AU:    [start][slice]                       (+ optional SEI)
//! ```
//!
//! The first keyframe carries SPS (NAL type 7) and PPS (NAL type 8)
//! in-band, so downstream muxers can synthesize global codec metadata
//! from the packet payload. Subsequent keyframes also carry in-band
//! SPS/PPS in their AU; we leave them in place since a truly minimal-touch
//! passthrough is easier to reason about than per-frame NAL surgery.

use rollio_types::config::EncoderCodec;
use rollio_types::messages::{EncodedCodecId, EncodedPacketHeader, EncodedPacketKind, PixelFormat};

use super::{ColorBackendId, ColorCodec, ColorEncoderBackend};
use crate::codec::{CodecSession, CodecSessionParams, EncodedPacketSink, OwnedFrame};
use crate::error::{EncoderError, Result};
use crate::media::EncodeMetrics;

pub struct PassthroughBackend;

impl ColorEncoderBackend for PassthroughBackend {
    fn id(&self) -> ColorBackendId {
        ColorBackendId::Passthrough
    }

    fn priority(&self) -> u32 {
        // Highest priority under `Auto`. The `supports()` gate is
        // strict (only `H264 + H264AnnexB`), so this only "wins" when
        // the camera is already producing what the config requested.
        // Anything else falls through to the libav backends.
        1000
    }

    fn available(&self) -> bool {
        // Pure-Rust byte relay; nothing to probe.
        true
    }

    fn supports(&self, codec: ColorCodec, input: PixelFormat) -> bool {
        codec == ColorCodec::H264 && input == PixelFormat::H264AnnexB
    }

    fn open_session(
        &self,
        params: &CodecSessionParams<'_>,
        first_frame: &OwnedFrame,
    ) -> Result<Box<dyn CodecSession>> {
        if params.codec != EncoderCodec::H264 {
            return Err(EncoderError::message(format!(
                "passthrough backend requires codec=h264, got {}",
                params.codec.as_str()
            )));
        }
        if first_frame.header.pixel_format != PixelFormat::H264AnnexB {
            return Err(EncoderError::message(format!(
                "passthrough backend requires input pixel_format=h264-annex-b, got {:?}",
                first_frame.header.pixel_format
            )));
        }
        // Architectural promise: passthrough cannot rescale. The
        // upstream runtimes (recording_runtime / preview_runtime) must
        // pass the source dims as the configured output dims.
        if params.output_width != first_frame.header.width
            || params.output_height != first_frame.header.height
        {
            return Err(EncoderError::message(format!(
                "passthrough backend cannot rescale: source dims {}x{} != configured output dims {}x{}. \
                 Set the preview/recording dims equal to the camera's native dims when using a \
                 pre-encoded source, or pick a libav backend to transcode.",
                first_frame.header.width,
                first_frame.header.height,
                params.output_width,
                params.output_height,
            )));
        }

        Ok(Box::new(PassthroughCodecSession {
            width: params.output_width,
            height: params.output_height,
            episode_index: params.episode_index,
            recording_start_us: params.recording_start_us,
            next_sequence: 0,
            metrics: EncodeMetrics::default(),
            idr_synthesis: params.idr_synthesis,
            pending_idr_request: false,
            cached_parameter_sets: None,
        }))
    }
}

/// Bytes-verbatim H.264 codec session. Forwards every AU as a `Packet`.
struct PassthroughCodecSession {
    width: u32,
    height: u32,
    episode_index: u32,
    recording_start_us: u64,
    next_sequence: u64,
    metrics: EncodeMetrics,
    /// When set, the upstream camera is assumed to emit an all-intra
    /// stream; a keyframe request is satisfied by rewriting the next
    /// intra frame into a true IDR instead of waiting for the camera's
    /// next natural IDR. See [`crate::h264_idr`].
    idr_synthesis: bool,
    /// A keyframe was requested and we are waiting for the next frame to
    /// rewrite into an IDR. Only meaningful when `idr_synthesis` is set.
    pending_idr_request: bool,
    /// SPS/PPS captured from the last real IDR seen on this stream, used
    /// to synthesize an IDR from a non-IDR intra frame.
    cached_parameter_sets: Option<crate::h264_idr::ParameterSets>,
}

impl PassthroughCodecSession {
    fn build_header(
        &self,
        kind: EncodedPacketKind,
        frame: &OwnedFrame,
        pts_us: i64,
        sequence: u64,
        payload_len: u32,
        keyframe: bool,
    ) -> EncodedPacketHeader {
        let mut header = EncodedPacketHeader {
            kind,
            codec: EncodedCodecId::H264,
            flags: 0,
            width: self.width,
            height: self.height,
            pixel_format: PixelFormat::H264AnnexB,
            _reserved0: 0,
            time_base_num: 1,
            time_base_den: 1_000_000,
            pts_us,
            dts_us: pts_us,
            duration_us: 0,
            sequence_number: sequence,
            source_timestamp_us: frame.header.timestamp_us,
            source_frame_index: frame.header.frame_index,
            episode_index: self.episode_index,
            payload_len,
        };
        header.set_keyframe(keyframe);
        // Passthrough never rescales — the session-open code rejects
        // any dim mismatch outright. Surface this on the wire so the
        // UI can suppress `set_preview_size` requests instead of
        // letting them bounce off the encoder repeatedly.
        header.set_scaling_locked(true);
        header
    }

    /// Encode path for an all-intra camera with on-demand IDR synthesis.
    ///
    /// - A real IDR AU refreshes the cached SPS/PPS, clears any pending
    ///   request, and is forwarded verbatim (keyframe = true).
    /// - A pending request on a non-IDR frame triggers a rewrite into a
    ///   true IDR using the cached parameter sets; on failure (no cache
    ///   yet, or an unconvertible slice) we ask the camera for an IDR and
    ///   forward the frame verbatim, keeping the request pending.
    /// - Otherwise the frame is forwarded verbatim (keyframe = whether it
    ///   carries a real IDR).
    fn encode_with_idr_synthesis(
        &mut self,
        frame: &OwnedFrame,
        pts_us: i64,
        sink: &mut dyn EncodedPacketSink,
    ) -> Result<()> {
        if crate::annexb::h264_au_has_idr(&frame.payload) {
            if let Some(params) = crate::h264_idr::parse_parameter_sets(&frame.payload) {
                self.cached_parameter_sets = Some(params);
            }
            self.pending_idr_request = false;
            return self.write_passthrough(frame, pts_us, &frame.payload, true, sink);
        }

        if self.pending_idr_request {
            if let Some(idr_au) = self
                .cached_parameter_sets
                .as_ref()
                .and_then(|params| crate::h264_idr::synthesize_idr_au(&frame.payload, params))
            {
                self.pending_idr_request = false;
                let payload = idr_au;
                let header = self.build_header(
                    EncodedPacketKind::Packet,
                    frame,
                    pts_us,
                    self.next_sequence,
                    payload.len() as u32,
                    true,
                );
                self.next_sequence += 1;
                self.metrics.encoded_bytes += payload.len();
                sink.write_packet(header, &payload)?;
                return Ok(());
            }
            // No usable cache yet (or the slice could not be converted).
            // Fall back to nudging the camera and keep waiting.
            let _ = sink.request_upstream_keyframe();
        }

        self.write_passthrough(frame, pts_us, &frame.payload, false, sink)
    }

    fn write_passthrough(
        &mut self,
        frame: &OwnedFrame,
        pts_us: i64,
        payload: &[u8],
        keyframe: bool,
        sink: &mut dyn EncodedPacketSink,
    ) -> Result<()> {
        let header = self.build_header(
            EncodedPacketKind::Packet,
            frame,
            pts_us,
            self.next_sequence,
            payload.len() as u32,
            keyframe,
        );
        self.next_sequence += 1;
        self.metrics.encoded_bytes += payload.len();
        sink.write_packet(header, payload)?;
        Ok(())
    }
}

impl CodecSession for PassthroughCodecSession {
    fn encode(&mut self, frame: &OwnedFrame, sink: &mut dyn EncodedPacketSink) -> Result<()> {
        if frame.header.pixel_format != PixelFormat::H264AnnexB {
            return Err(EncoderError::message(format!(
                "passthrough session received non-H264AnnexB frame: {:?}",
                frame.header.pixel_format
            )));
        }
        if frame.header.width != self.width || frame.header.height != self.height {
            return Err(EncoderError::message(format!(
                "passthrough session: source dim drift {}x{} -> {}x{} (passthrough cannot rescale)",
                self.width, self.height, frame.header.width, frame.header.height
            )));
        }

        // Pass-through packet. Reuse the camera-side wall-clock
        // timestamp (now relative to `recording_start_us`, so PTS
        // monotonically increases from session start) for the codec
        // PTS; sequence numbers come from this session.
        let pts_us = frame
            .header
            .timestamp_us
            .saturating_sub(self.recording_start_us) as i64;

        if self.idr_synthesis {
            return self.encode_with_idr_synthesis(frame, pts_us, sink);
        }

        let keyframe = crate::annexb::is_h264_keyframe(&frame.payload);
        let header = self.build_header(
            EncodedPacketKind::Packet,
            frame,
            pts_us,
            self.next_sequence,
            frame.payload.len() as u32,
            keyframe,
        );
        self.next_sequence += 1;
        self.metrics.encoded_bytes += frame.payload.len();
        sink.write_packet(header, &frame.payload)?;
        Ok(())
    }

    fn request_keyframe(&mut self) -> Result<()> {
        // For an all-intra camera we cannot make the upstream re-send an
        // IDR promptly, so we instead synthesize one locally from the
        // next frame. Arm that here; the actual rewrite happens in
        // `encode`. With synthesis off we keep the historical no-op.
        if self.idr_synthesis {
            self.pending_idr_request = true;
        }
        Ok(())
    }

    fn finish(self: Box<Self>, sink: &mut dyn EncodedPacketSink) -> Result<()> {
        let mut header = EncodedPacketHeader {
            kind: EncodedPacketKind::EndOfStream,
            codec: EncodedCodecId::H264,
            flags: 0,
            width: self.width,
            height: self.height,
            pixel_format: PixelFormat::H264AnnexB,
            _reserved0: 0,
            time_base_num: 1,
            time_base_den: 1_000_000,
            pts_us: 0,
            dts_us: 0,
            duration_us: 0,
            sequence_number: self.next_sequence,
            source_timestamp_us: self.recording_start_us,
            source_frame_index: 0,
            episode_index: self.episode_index,
            payload_len: 0,
        };
        header.set_scaling_locked(true);
        sink.write_eos(header)
    }

    fn metrics(&self) -> &EncodeMetrics {
        &self.metrics
    }

    fn record_dropped(&mut self) {
        self.metrics.dropped_frames = self.metrics.dropped_frames.saturating_add(1);
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use rollio_types::config::{ChromaSubsampling, EncoderBackend, EncoderColorSpace};
    use rollio_types::messages::CameraFrameHeader;

    fn frame(width: u32, height: u32, payload: Vec<u8>, ts_us: u64) -> OwnedFrame {
        OwnedFrame {
            header: CameraFrameHeader {
                timestamp_us: ts_us,
                width,
                height,
                pixel_format: PixelFormat::H264AnnexB,
                frame_index: 0,
            },
            payload,
        }
    }

    fn params<'a>(process_id: &'a str, width: u32, height: u32) -> CodecSessionParams<'a> {
        CodecSessionParams {
            codec: EncoderCodec::H264,
            backend: EncoderBackend::Passthrough,
            fps: 30,
            crf: None,
            preset: None,
            tune: None,
            bit_depth: 8,
            chroma_subsampling: ChromaSubsampling::S420,
            color_space: EncoderColorSpace::Auto,
            process_id,
            episode_index: 0,
            recording_start_us: 0,
            output_width: width,
            output_height: height,
            allow_rescale: false,
            idr_synthesis: false,
        }
    }

    /// Capture every sink call so tests can assert the order and
    /// contents (config bytes, packet bytes, keyframe flag).
    #[derive(Default)]
    struct CaptureSink {
        calls: Vec<SinkCall>,
        upstream_keyframe_requests: u32,
    }

    #[derive(Debug)]
    enum SinkCall {
        Packet {
            header: EncodedPacketHeader,
            payload: Vec<u8>,
        },
        Eos {
            header: EncodedPacketHeader,
        },
    }

    impl EncodedPacketSink for CaptureSink {
        fn write_packet(&mut self, header: EncodedPacketHeader, payload: &[u8]) -> Result<()> {
            self.calls.push(SinkCall::Packet {
                header,
                payload: payload.to_vec(),
            });
            Ok(())
        }
        fn write_eos(&mut self, header: EncodedPacketHeader) -> Result<()> {
            self.calls.push(SinkCall::Eos { header });
            Ok(())
        }
        fn request_upstream_keyframe(&mut self) -> Result<()> {
            self.upstream_keyframe_requests += 1;
            Ok(())
        }
    }

    fn synthetic_keyframe_au() -> Vec<u8> {
        let mut au = Vec::new();
        // SPS NAL (type 7): nal_ref_idc=3, nal_type=7 → 0x67
        au.extend_from_slice(&[0x00, 0x00, 0x00, 0x01]);
        au.extend_from_slice(&[0x67, 0x42, 0xC0, 0x1E, 0xAA, 0xBB]);
        // PPS NAL (type 8): 0x68
        au.extend_from_slice(&[0x00, 0x00, 0x00, 0x01]);
        au.extend_from_slice(&[0x68, 0xCE, 0x3C, 0x80]);
        // IDR slice (type 5): 0x65
        au.extend_from_slice(&[0x00, 0x00, 0x00, 0x01]);
        au.extend_from_slice(&[0x65, 0x88, 0x88, 0x80, 0x00, 0x10]);
        au
    }

    fn synthetic_delta_au() -> Vec<u8> {
        let mut au = Vec::new();
        // P slice (type 1): 0x41
        au.extend_from_slice(&[0x00, 0x00, 0x00, 0x01]);
        au.extend_from_slice(&[0x41, 0x9A, 0x00, 0x42]);
        au
    }

    #[test]
    fn open_session_rejects_codec_mismatch() {
        let backend = PassthroughBackend;
        let mut p = params("test", 1920, 1080);
        p.codec = EncoderCodec::H265;
        let f = frame(1920, 1080, synthetic_keyframe_au(), 1_000_000);
        let err = match backend.open_session(&p, &f) {
            Ok(_) => panic!("h265 must not pass passthrough"),
            Err(e) => e,
        };
        assert!(err.to_string().contains("codec=h264"));
    }

    #[test]
    fn open_session_rejects_scaling() {
        let backend = PassthroughBackend;
        let p = params("test", 1280, 720); // != 1920x1080
        let f = frame(1920, 1080, synthetic_keyframe_au(), 1_000_000);
        let err = match backend.open_session(&p, &f) {
            Ok(_) => panic!("dim mismatch must not pass passthrough"),
            Err(e) => e,
        };
        assert!(err.to_string().contains("cannot rescale"));
    }

    #[test]
    fn config_then_packet_then_eos_forwards_bytes_verbatim() {
        let backend = PassthroughBackend;
        let p = params("test", 1920, 1080);
        let f = frame(1920, 1080, synthetic_keyframe_au(), 1_000_000);
        let mut session = backend.open_session(&p, &f).expect("open");
        let mut sink = CaptureSink::default();

        session.encode(&f, &mut sink).expect("encode keyframe");
        let delta = frame(1920, 1080, synthetic_delta_au(), 1_033_000);
        session.encode(&delta, &mut sink).expect("encode delta");
        session.finish(&mut sink).expect("finish");

        // Order: Packet (keyframe), Packet (delta), EOS.
        assert_eq!(sink.calls.len(), 3);
        match &sink.calls[0] {
            SinkCall::Packet { header, payload } => {
                assert!(header.is_keyframe(), "first packet must be keyframe");
                assert_eq!(header.codec, EncodedCodecId::H264);
                assert_eq!(header.width, 1920);
                assert_eq!(header.height, 1080);
                assert_eq!(
                    payload,
                    &synthetic_keyframe_au(),
                    "passthrough must forward the AU bytes verbatim"
                );
            }
            other => panic!("expected keyframe packet, got {other:?}"),
        }
        match &sink.calls[1] {
            SinkCall::Packet { header, payload } => {
                assert!(!header.is_keyframe(), "second packet must not be keyframe");
                assert_eq!(payload, &synthetic_delta_au());
            }
            other => panic!("expected delta packet, got {other:?}"),
        }
        assert!(matches!(sink.calls[2], SinkCall::Eos { .. }));
    }

    #[test]
    fn passthrough_sets_scaling_locked_on_every_emitted_header() {
        let backend = PassthroughBackend;
        let p = params("test", 1920, 1080);
        let f = frame(1920, 1080, synthetic_keyframe_au(), 1_000_000);
        let mut session = backend.open_session(&p, &f).expect("open");
        let mut sink = CaptureSink::default();

        session.encode(&f, &mut sink).expect("encode keyframe");
        let delta = frame(1920, 1080, synthetic_delta_au(), 1_033_000);
        session.encode(&delta, &mut sink).expect("encode delta");
        session.finish(&mut sink).expect("finish");

        for call in &sink.calls {
            let header = match call {
                SinkCall::Packet { header, .. } => header,
                SinkCall::Eos { header } => header,
            };
            assert!(
                header.is_scaling_locked(),
                "passthrough must set SCALING_LOCKED on every header, missing on {call:?}",
            );
        }
    }

    #[test]
    fn delta_before_first_keyframe_is_forwarded_as_non_keyframe() {
        let backend = PassthroughBackend;
        let p = params("test", 1920, 1080);
        let first_delta = frame(1920, 1080, synthetic_delta_au(), 1_000_000);
        let mut session = backend.open_session(&p, &first_delta).expect("open");
        let mut sink = CaptureSink::default();

        // Passthrough forwards all packets; the consumer's wait-for-IDR
        // filter is responsible for dropping leading deltas.
        session.encode(&first_delta, &mut sink).expect("encode");
        assert_eq!(sink.calls.len(), 1);
        match &sink.calls[0] {
            SinkCall::Packet { header, .. } => {
                assert!(!header.is_keyframe());
            }
            other => panic!("expected packet, got {other:?}"),
        }

        let key = frame(1920, 1080, synthetic_keyframe_au(), 1_033_000);
        session.encode(&key, &mut sink).expect("encode keyframe");
        assert_eq!(sink.calls.len(), 2);
        match &sink.calls[1] {
            SinkCall::Packet { header, .. } => {
                assert!(header.is_keyframe());
            }
            other => panic!("expected keyframe packet, got {other:?}"),
        }
    }

    #[test]
    fn mid_stream_dim_drift_errors() {
        let backend = PassthroughBackend;
        let p = params("test", 1920, 1080);
        let key = frame(1920, 1080, synthetic_keyframe_au(), 1_000_000);
        let mut session = backend.open_session(&p, &key).expect("open");
        let mut sink = CaptureSink::default();
        session.encode(&key, &mut sink).expect("encode keyframe");

        // Camera changes resolution mid-stream — passthrough cannot
        // adapt.
        let resized = frame(1280, 720, synthetic_keyframe_au(), 1_033_000);
        let err = session
            .encode(&resized, &mut sink)
            .err()
            .expect("dim drift must error");
        assert!(err.to_string().contains("cannot rescale"));
    }

    // --- IDR-synthesis param ---

    use crate::h264_idr::test_support::{
        assemble_au, build_islice_nal, build_pps_nal, build_sps_nal,
    };

    fn params_idr<'a>(process_id: &'a str, width: u32, height: u32) -> CodecSessionParams<'a> {
        let mut p = params(process_id, width, height);
        p.idr_synthesis = true;
        p
    }

    /// Real IDR AU: `[SPS][PPS][IDR slice]`. The IDR slice is a type-1
    /// I-slice with its NAL type flipped to 5 (only the parameter-set
    /// caching path inspects this AU).
    fn real_idr_au(sps_nal: &[u8], pps_nal: &[u8]) -> Vec<u8> {
        let sps = crate::h264_idr::parse_sps(sps_nal).unwrap();
        let mut idr = build_islice_nal(&sps, false, false, 3, 0, &[0xAA, 0xBB]);
        idr[0] = (idr[0] & !0x1F) | 5;
        assemble_au(&[sps_nal, pps_nal, &idr])
    }

    fn payload_nal_types(payload: &[u8]) -> Vec<u8> {
        crate::annexb::split_annex_b_nalus(payload)
            .map(|n| n[0] & 0x1F)
            .collect()
    }

    #[test]
    fn idr_synthesis_off_request_keyframe_is_noop() {
        let backend = PassthroughBackend;
        let p = params("test", 1920, 1080); // idr_synthesis = false
        let f = frame(1920, 1080, synthetic_delta_au(), 1_000_000);
        let mut session = backend.open_session(&p, &f).expect("open");
        let mut sink = CaptureSink::default();

        session.request_keyframe().expect("request");
        session.encode(&f, &mut sink).expect("encode");

        assert_eq!(sink.upstream_keyframe_requests, 0);
        assert_eq!(sink.calls.len(), 1);
        match &sink.calls[0] {
            SinkCall::Packet { header, payload } => {
                assert!(!header.is_keyframe());
                assert_eq!(payload, &synthetic_delta_au(), "forwarded verbatim");
            }
            other => panic!("expected packet, got {other:?}"),
        }
    }

    #[test]
    fn idr_synthesis_rewrites_next_frame_after_request() {
        let backend = PassthroughBackend;
        let sps_nal = build_sps_nal();
        let pps_nal = build_pps_nal(false, false);
        let sps = crate::h264_idr::parse_sps(&sps_nal).unwrap();

        // Seed the cache with a real IDR AU.
        let idr_au = real_idr_au(&sps_nal, &pps_nal);
        let p = params_idr("test", 1280, 720);
        let seed = frame(1280, 720, idr_au.clone(), 1_000_000);
        let mut session = backend.open_session(&p, &seed).expect("open");
        let mut sink = CaptureSink::default();

        session.encode(&seed, &mut sink).expect("encode idr");
        match &sink.calls[0] {
            SinkCall::Packet { header, payload } => {
                assert!(header.is_keyframe(), "real IDR forwarded as keyframe");
                assert_eq!(payload, &idr_au, "real IDR forwarded verbatim");
            }
            other => panic!("expected packet, got {other:?}"),
        }

        // A non-IDR intra frame without a request is forwarded verbatim.
        let delta_islice =
            assemble_au(&[&build_islice_nal(&sps, false, false, 2, 5, &[0x12, 0x34])]);
        let delta = frame(1280, 720, delta_islice.clone(), 1_033_000);
        session.encode(&delta, &mut sink).expect("encode non-idr");
        match &sink.calls[1] {
            SinkCall::Packet { header, payload } => {
                assert!(!header.is_keyframe());
                assert_eq!(payload, &delta_islice);
            }
            other => panic!("expected packet, got {other:?}"),
        }

        // After a request, the next non-IDR intra frame is rewritten into
        // a self-contained IDR AU: [SPS][PPS][IDR].
        session.request_keyframe().expect("request");
        let next_islice =
            assemble_au(&[&build_islice_nal(&sps, false, false, 2, 6, &[0x56, 0x78])]);
        let next = frame(1280, 720, next_islice, 1_066_000);
        session
            .encode(&next, &mut sink)
            .expect("encode synthesized");

        assert_eq!(
            sink.upstream_keyframe_requests, 0,
            "no upstream nudge needed"
        );
        assert_eq!(sink.calls.len(), 3);
        match &sink.calls[2] {
            SinkCall::Packet { header, payload } => {
                assert!(header.is_keyframe(), "synthesized frame is a keyframe");
                assert_eq!(
                    payload_nal_types(payload),
                    vec![7, 8, 5],
                    "synthesized AU must be [SPS][PPS][IDR]"
                );
            }
            other => panic!("expected packet, got {other:?}"),
        }
    }

    #[test]
    fn idr_synthesis_request_without_cache_asks_upstream() {
        let backend = PassthroughBackend;
        let sps_nal = build_sps_nal();
        let pps_nal = build_pps_nal(false, false);
        let sps = crate::h264_idr::parse_sps(&sps_nal).unwrap();
        let _ = &pps_nal; // pps not needed without a cached IDR

        let islice = assemble_au(&[&build_islice_nal(&sps, false, false, 2, 5, &[0x9A])]);
        let p = params_idr("test", 1280, 720);
        let f = frame(1280, 720, islice.clone(), 1_000_000);
        let mut session = backend.open_session(&p, &f).expect("open");
        let mut sink = CaptureSink::default();

        // No IDR has been seen yet, so the cache is empty: a request must
        // fall back to nudging the camera and forward the frame verbatim.
        session.request_keyframe().expect("request");
        session.encode(&f, &mut sink).expect("encode");

        assert_eq!(sink.upstream_keyframe_requests, 1, "must ask the camera");
        assert_eq!(sink.calls.len(), 1);
        match &sink.calls[0] {
            SinkCall::Packet { header, payload } => {
                assert!(!header.is_keyframe());
                assert_eq!(payload, &islice, "forwarded verbatim while waiting");
            }
            other => panic!("expected packet, got {other:?}"),
        }
    }
}
