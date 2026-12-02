//! Per-camera packet stream buffer used by the assembler.
//!
//! The assembler subscribes to each camera's `…/recording-packets`
//! topic. The packet service carries `kind = Packet` per encoded access
//! unit plus a terminating `kind = EndOfStream` per episode. Codec
//! metadata is synthesized from the first accepted keyframe because the
//! transport no longer has a separate `Config` packet kind.
//!
//! The assembler folds those into a `RecordingStreamBuffer` per
//! `(channel_id, episode_index)` pair, validates sequence numbers,
//! and feeds the result into the muxer when EOS arrives.

use rollio_encoder::annexb::{
    extract_av1_sequence_header, extract_h264_parameter_sets, extract_h265_parameter_sets,
};
use rollio_types::config::EncoderCodec;
#[allow(unused_imports)]
use rollio_types::messages::EncodedPacketKind;
use rollio_types::messages::{EncodedCodecId, EncodedPacketHeader, PixelFormat};
use std::error::Error;
use std::fmt;

/// Codec configuration synthesized from the first accepted packet. The
/// muxer uses `extradata` to populate AVCodecParameters / RVL preamble
/// bytes.
#[derive(Debug, Clone, PartialEq, Eq)]
pub struct EncodedStreamConfig {
    pub codec: EncoderCodec,
    pub width: u32,
    pub height: u32,
    pub pixel_format: PixelFormat,
    pub time_base_num: u32,
    pub time_base_den: u32,
    pub extradata: Vec<u8>,
}

impl EncodedStreamConfig {
    pub fn from_header(header: &EncodedPacketHeader, extradata: &[u8]) -> Self {
        Self {
            codec: codec_from_id(header.codec),
            width: header.width,
            height: header.height,
            pixel_format: header.pixel_format,
            time_base_num: header.time_base_num,
            time_base_den: header.time_base_den,
            extradata: extradata.to_vec(),
        }
    }
}

#[derive(Debug, Clone)]
pub struct EncodedPacketRecord {
    pub header: EncodedPacketHeader,
    pub payload: Vec<u8>,
}

/// Per-camera, per-episode packet accumulator. Sequence numbers are
/// validated as packets arrive; an out-of-order or missing seq tags
/// the buffer as failed and the assembler removes the in-flight
/// episode artifacts.
#[derive(Debug, Clone, Default)]
pub struct RecordingStreamBuffer {
    pub config: Option<EncodedStreamConfig>,
    pub packets: Vec<EncodedPacketRecord>,
    pub eos_received: bool,
    pub failed: Option<String>,
    pub seen_keyframe: bool,
    last_sequence: Option<u64>,
}

impl RecordingStreamBuffer {
    pub fn observe_config(&mut self, header: &EncodedPacketHeader, extradata: &[u8]) {
        if self.failed.is_some() {
            return;
        }
        if let Err(error) = self.update_sequence(header.sequence_number) {
            self.failed = Some(error.to_string());
            return;
        }
        let new_config = EncodedStreamConfig::from_header(header, extradata);
        if let Some(existing) = &self.config {
            if existing != &new_config {
                self.failed = Some(format!(
                    "config changed mid-recording: old codec={:?}, new codec={:?}",
                    existing.codec, new_config.codec
                ));
                return;
            }
        }
        self.config = Some(new_config);
    }

    pub fn observe_packet(&mut self, header: &EncodedPacketHeader, payload: &[u8]) {
        if self.failed.is_some() {
            return;
        }
        if !self.seen_keyframe {
            if !header.is_keyframe() {
                return;
            }
            self.seen_keyframe = true;
            match EncodedStreamConfig::from_first_packet(header, payload) {
                Ok(config) => self.config = Some(config),
                Err(error) => {
                    self.failed = Some(error);
                    return;
                }
            }
        } else if let Some(config) = &self.config {
            if let Err(error) = validate_packet_matches_config(config, header) {
                self.failed = Some(error);
                return;
            }
        }
        if let Err(error) = self.update_sequence(header.sequence_number) {
            self.failed = Some(error.to_string());
            return;
        }
        self.packets.push(EncodedPacketRecord {
            header: *header,
            payload: payload.to_vec(),
        });
    }

    pub fn observe_eos(&mut self, header: &EncodedPacketHeader) {
        if self.failed.is_some() {
            return;
        }
        if !self.seen_keyframe {
            self.failed = Some("end of stream before first keyframe".into());
            return;
        }
        if let Err(error) = self.update_sequence(header.sequence_number) {
            self.failed = Some(error.to_string());
            return;
        }
        self.eos_received = true;
    }

    pub fn is_complete(&self) -> bool {
        self.failed.is_none() && self.eos_received && self.seen_keyframe && self.config.is_some()
    }

    fn update_sequence(&mut self, sequence: u64) -> Result<(), SequenceError> {
        match self.last_sequence {
            None => {
                self.last_sequence = Some(sequence);
                Ok(())
            }
            Some(last) if sequence == last + 1 => {
                self.last_sequence = Some(sequence);
                Ok(())
            }
            Some(last) => Err(SequenceError {
                expected: last + 1,
                actual: sequence,
            }),
        }
    }
}

impl EncodedStreamConfig {
    fn from_first_packet(header: &EncodedPacketHeader, payload: &[u8]) -> Result<Self, String> {
        let extradata = extradata_from_first_packet(header, payload)?;
        Ok(Self::from_header(header, &extradata))
    }
}

fn extradata_from_first_packet(
    header: &EncodedPacketHeader,
    payload: &[u8],
) -> Result<Vec<u8>, String> {
    match codec_from_id(header.codec) {
        EncoderCodec::H264 => extract_h264_parameter_sets(payload)
            .ok_or_else(|| "h264 keyframe missing SPS/PPS parameter sets".into()),
        EncoderCodec::H265 => extract_h265_parameter_sets(payload)
            .ok_or_else(|| "h265 keyframe missing VPS/SPS/PPS parameter sets".into()),
        EncoderCodec::Av1 => extract_av1_sequence_header(payload)
            .ok_or_else(|| "av1 keyframe missing sequence header OBU".into()),
        EncoderCodec::Mjpg => Ok(Vec::new()),
        EncoderCodec::Rvl => Ok(rvl_preamble_from_header(header)),
    }
}

fn rvl_preamble_from_header(header: &EncodedPacketHeader) -> Vec<u8> {
    let fps = if header.duration_us > 0 {
        let rounded = (1_000_000u64 + header.duration_us as u64 / 2) / header.duration_us as u64;
        rounded.clamp(1, u32::MAX as u64) as u32
    } else {
        0
    };
    let mut preamble = Vec::with_capacity(16);
    preamble.extend_from_slice(b"RVL1");
    preamble.extend_from_slice(&header.width.to_le_bytes());
    preamble.extend_from_slice(&header.height.to_le_bytes());
    preamble.extend_from_slice(&fps.to_le_bytes());
    preamble
}

fn validate_packet_matches_config(
    config: &EncodedStreamConfig,
    header: &EncodedPacketHeader,
) -> Result<(), String> {
    let codec = codec_from_id(header.codec);
    if codec != config.codec {
        return Err(format!(
            "codec changed mid-recording: old={:?}, new={:?}",
            config.codec, codec
        ));
    }
    if header.width != config.width || header.height != config.height {
        return Err(format!(
            "dimensions changed mid-recording: old={}x{}, new={}x{}",
            config.width, config.height, header.width, header.height
        ));
    }
    Ok(())
}

#[derive(Debug, Clone, PartialEq, Eq)]
pub struct SequenceError {
    pub expected: u64,
    pub actual: u64,
}

impl fmt::Display for SequenceError {
    fn fmt(&self, f: &mut fmt::Formatter<'_>) -> fmt::Result {
        write!(
            f,
            "packet sequence gap: expected {}, got {}",
            self.expected, self.actual
        )
    }
}

impl Error for SequenceError {}

pub fn codec_from_id(id: EncodedCodecId) -> EncoderCodec {
    match id {
        EncodedCodecId::H264 => EncoderCodec::H264,
        EncodedCodecId::H265 => EncoderCodec::H265,
        EncodedCodecId::Av1 => EncoderCodec::Av1,
        EncodedCodecId::Rvl => EncoderCodec::Rvl,
        EncodedCodecId::Mjpg => EncoderCodec::Mjpg,
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use rollio_types::messages::EncodedCodecId;

    fn header(kind: EncodedPacketKind, seq: u64) -> EncodedPacketHeader {
        let mut header = EncodedPacketHeader {
            kind,
            codec: EncodedCodecId::Mjpg,
            flags: 0,
            width: 96,
            height: 64,
            pixel_format: PixelFormat::Mjpeg,
            _reserved0: 0,
            time_base_num: 1,
            time_base_den: 1_000_000,
            pts_us: 0,
            dts_us: 0,
            duration_us: 0,
            sequence_number: seq,
            source_timestamp_us: 0,
            source_frame_index: 0,
            episode_index: 1,
            payload_len: 0,
        };
        if matches!(kind, EncodedPacketKind::Packet) {
            header.set_keyframe(true);
        }
        header
    }

    fn h264_header(seq: u64) -> EncodedPacketHeader {
        let mut header = header(EncodedPacketKind::Packet, seq);
        header.codec = EncodedCodecId::H264;
        header.pixel_format = PixelFormat::Rgb24;
        header
    }

    fn h264_keyframe_payload() -> Vec<u8> {
        let mut payload = Vec::new();
        payload.extend_from_slice(&[0x00, 0x00, 0x00, 0x01, 0x67, b's', b'p', b's']);
        payload.extend_from_slice(&[0x00, 0x00, 0x00, 0x01, 0x68, b'p', b'p', b's']);
        payload.extend_from_slice(&[0x00, 0x00, 0x00, 0x01, 0x65, b'i', b'd', b'r']);
        payload
    }

    #[test]
    fn in_order_sequences_accepted() {
        let mut buf = RecordingStreamBuffer::default();
        buf.observe_packet(&header(EncodedPacketKind::Packet, 0), b"frame_a");
        buf.observe_packet(&header(EncodedPacketKind::Packet, 1), b"frame_b");
        buf.observe_eos(&header(EncodedPacketKind::EndOfStream, 2));
        assert!(buf.failed.is_none());
        assert!(buf.is_complete());
        assert_eq!(buf.packets.len(), 2);
    }

    #[test]
    fn sequence_gap_marks_buffer_failed() {
        let mut buf = RecordingStreamBuffer::default();
        buf.observe_packet(&header(EncodedPacketKind::Packet, 0), b"frame_a");
        buf.observe_packet(&header(EncodedPacketKind::Packet, 2), b"frame_skip");
        assert!(buf.failed.is_some(), "gap must mark the buffer as failed");
    }

    #[test]
    fn out_of_order_marks_buffer_failed() {
        let mut buf = RecordingStreamBuffer::default();
        buf.observe_packet(&header(EncodedPacketKind::Packet, 0), b"frame_a");
        buf.observe_packet(&header(EncodedPacketKind::Packet, 0), b"duplicate");
        assert!(buf.failed.is_some());
    }

    #[test]
    fn buffer_incomplete_until_eos_arrives() {
        let mut buf = RecordingStreamBuffer::default();
        buf.observe_packet(&header(EncodedPacketKind::Packet, 0), b"frame_a");
        assert!(!buf.is_complete());
        buf.observe_eos(&header(EncodedPacketKind::EndOfStream, 1));
        assert!(buf.is_complete());
    }

    #[test]
    fn first_keyframe_synthesizes_h264_config() {
        let mut buf = RecordingStreamBuffer::default();
        buf.observe_packet(&h264_header(0), &h264_keyframe_payload());

        let config = buf.config.expect("config should be synthesized");
        assert_eq!(config.codec, EncoderCodec::H264);
        assert_eq!(config.width, 96);
        assert_eq!(config.height, 64);
        assert!(
            config
                .extradata
                .starts_with(&[0x00, 0x00, 0x00, 0x01, 0x67]),
            "extradata should carry Annex B SPS/PPS"
        );
    }

    #[test]
    fn h264_keyframe_without_parameter_sets_fails_stream() {
        let mut buf = RecordingStreamBuffer::default();
        buf.observe_packet(&h264_header(0), b"not-annex-b");

        assert!(
            buf.failed
                .as_deref()
                .is_some_and(|message| message.contains("missing SPS/PPS")),
            "missing parameter sets should be recorded as a stream failure"
        );
    }
}
