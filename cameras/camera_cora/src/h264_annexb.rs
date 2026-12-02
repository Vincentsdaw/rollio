//! Pure-Rust port of `cameras/camera_cora/src/h264_annexb.{hpp,cpp}`.
//!
//! Annex-B NAL utilities used by the camera-cora h264 channel worker:
//! start-code scanning, SPS/PPS/IDR detection, a best-effort slice-type
//! summary, and [`EagerCoraSdkNalAssembler`] — the state machine that
//! reassembles the cora SDK's one-NAL-per-sample H.264 stream into whole
//! Annex-B access units before they are republished downstream.
//!
//! Consumed by `run.rs` (Task 9); `#![allow(dead_code)]` until then.
#![allow(dead_code)]

/// NAL unit types (low 5 bits of the byte after the start code).
pub const NAL_TYPE_NON_IDR: u8 = 1;
pub const NAL_TYPE_IDR: u8 = 5;
pub const NAL_TYPE_SPS: u8 = 7;
pub const NAL_TYPE_PPS: u8 = 8;
pub const NAL_TYPE_AUD: u8 = 9;

/// `(ref_idc << 5) | nal_type`.
const fn nal_header(ref_idc: u8, nal_type: u8) -> u8 {
    ((ref_idc & 0x3) << 5) | (nal_type & 0x1F)
}

const NAL_HEADER_SPS: u8 = nal_header(3, NAL_TYPE_SPS); // 0x67
const NAL_HEADER_PPS: u8 = nal_header(3, NAL_TYPE_PPS); // 0x68
const NAL_HEADER_IDR: u8 = nal_header(3, NAL_TYPE_IDR); // 0x65
const NAL_HEADER_SLICE: u8 = nal_header(2, NAL_TYPE_NON_IDR); // 0x41

/// Best-effort VCL slice-type summary for one Annex-B access unit.
#[derive(Debug, Clone, Copy, PartialEq, Eq, Default)]
pub struct SliceTypeStats {
    pub vcl_nalus: u32,
    pub idr_nalus: u32,
    pub p_slices: u32,
    pub b_slices: u32,
    pub i_slices: u32,
    pub sp_slices: u32,
    pub si_slices: u32,
    pub unknown_slices: u32,
}

/// True if `data` begins with a 3- or 4-byte Annex-B start code.
pub fn has_annexb_start_code(data: &[u8]) -> bool {
    if data.len() < 3 {
        return false;
    }
    if data[0] == 0x00 && data[1] == 0x00 && data[2] == 0x01 {
        return true;
    }
    data.len() >= 4 && data[0] == 0x00 && data[1] == 0x00 && data[2] == 0x00 && data[3] == 0x01
}

/// Offset of the NAL header byte (right after each start code) for every NAL
/// unit. Empty if `data` does not start with a valid start code.
pub fn find_nal_offsets(data: &[u8]) -> Vec<usize> {
    let mut out = Vec::new();
    if !has_annexb_start_code(data) {
        return out;
    }
    let size = data.len();
    let mut i = 0usize;
    while i + 4 <= size {
        let is_start3 = data[i] == 0x00 && data[i + 1] == 0x00 && data[i + 2] == 0x01;
        let is_start4 = i + 5 <= size
            && data[i] == 0x00
            && data[i + 1] == 0x00
            && data[i + 2] == 0x00
            && data[i + 3] == 0x01;
        if is_start4 {
            out.push(i + 4);
            i += 4; // 3 + loop's +1
        } else if is_start3 {
            out.push(i + 3);
            i += 3; // 2 + loop's +1
        } else {
            i += 1;
        }
    }
    out
}

/// Find the next start code at or after `offset`, returning `data.len()` if
/// none is found.
fn find_next_start_code(data: &[u8], offset: usize) -> usize {
    let size = data.len();
    if offset >= size {
        return size;
    }
    let mut i = offset;
    while i + 3 <= size {
        if data[i] == 0x00 && data[i + 1] == 0x00 && data[i + 2] == 0x01 {
            return i;
        }
        if i + 4 <= size
            && data[i] == 0x00
            && data[i + 1] == 0x00
            && data[i + 2] == 0x00
            && data[i + 3] == 0x01
        {
            return i;
        }
        i += 1;
    }
    size
}

/// Strip H.264 emulation-prevention bytes (`00 00 03` → `00 00`).
fn rbsp_from_ebsp(data: &[u8]) -> Vec<u8> {
    let mut rbsp = Vec::with_capacity(data.len());
    let mut zero_run: u32 = 0;
    for &byte in data {
        if zero_run >= 2 && byte == 0x03 {
            zero_run = 0;
            continue;
        }
        rbsp.push(byte);
        if byte == 0x00 {
            zero_run += 1;
        } else {
            zero_run = 0;
        }
    }
    rbsp
}

/// Big-endian bit reader over an RBSP byte slice, with Exp-Golomb `ue(v)`.
struct BitReader<'a> {
    bytes: &'a [u8],
    bit_pos: usize,
}

impl<'a> BitReader<'a> {
    fn new(bytes: &'a [u8]) -> Self {
        Self { bytes, bit_pos: 0 }
    }

    fn read_bit(&mut self) -> Option<u32> {
        if self.bit_pos >= self.bytes.len() * 8 {
            return None;
        }
        let byte_index = self.bit_pos / 8;
        let bit_index = 7 - (self.bit_pos % 8);
        let bit = (u32::from(self.bytes[byte_index]) >> bit_index) & 0x01;
        self.bit_pos += 1;
        Some(bit)
    }

    fn read_ue(&mut self) -> Option<u32> {
        let mut leading_zero_bits: u32 = 0;
        loop {
            let bit = self.read_bit()?;
            if bit == 1 {
                break;
            }
            leading_zero_bits += 1;
            if leading_zero_bits > 31 {
                return None;
            }
        }
        let mut suffix: u32 = 0;
        for _ in 0..leading_zero_bits {
            let bit = self.read_bit()?;
            suffix = (suffix << 1) | bit;
        }
        Some(((1u32 << leading_zero_bits) - 1) + suffix)
    }
}

/// Parse `slice_type` (the second `ue(v)` after `first_mb_in_slice`) from a
/// VCL slice EBSP payload.
fn parse_slice_type(ebsp: &[u8]) -> Option<u32> {
    if ebsp.is_empty() {
        return None;
    }
    let rbsp = rbsp_from_ebsp(ebsp);
    let mut reader = BitReader::new(&rbsp);
    let _first_mb_in_slice = reader.read_ue()?;
    reader.read_ue()
}

/// Normalize `slice_type` to 0..=4 (mod 5), or -1 if out of range.
fn normalized_slice_type(slice_type: u32) -> i32 {
    if slice_type > 9 {
        return -1;
    }
    (slice_type % 5) as i32
}

/// Scan all NAL units; returns `(has_sps, has_pps, has_idr)`. The bool is
/// false-by-default when `data` lacks a leading start code (matches the C++
/// which returns early but leaves the flags cleared).
pub fn scan_sps_pps(data: &[u8]) -> (bool, bool, bool) {
    let (mut has_sps, mut has_pps, mut has_idr) = (false, false, false);
    if !has_annexb_start_code(data) {
        return (has_sps, has_pps, has_idr);
    }
    for nal_offset in find_nal_offsets(data) {
        let nal_type = data[nal_offset] & 0x1F;
        match nal_type {
            NAL_TYPE_SPS => has_sps = true,
            NAL_TYPE_PPS => has_pps = true,
            NAL_TYPE_IDR => has_idr = true,
            _ => {}
        }
    }
    (has_sps, has_pps, has_idr)
}

/// Best-effort slice-type summary for one access unit.
pub fn scan_h264_slice_types(data: &[u8]) -> SliceTypeStats {
    let mut stats = SliceTypeStats::default();
    if !has_annexb_start_code(data) {
        return stats;
    }
    let size = data.len();
    for nal_offset in find_nal_offsets(data) {
        if nal_offset >= size {
            continue;
        }
        let nal_type = data[nal_offset] & 0x1F;
        if nal_type != NAL_TYPE_NON_IDR && nal_type != NAL_TYPE_IDR {
            continue;
        }
        stats.vcl_nalus += 1;
        if nal_type == NAL_TYPE_IDR {
            stats.idr_nalus += 1;
        }
        let payload_start = nal_offset + 1;
        let payload_end = find_next_start_code(data, payload_start);
        if payload_start >= payload_end || payload_end > size {
            stats.unknown_slices += 1;
            continue;
        }
        match parse_slice_type(&data[payload_start..payload_end]) {
            Some(slice_type) => match normalized_slice_type(slice_type) {
                0 => stats.p_slices += 1,
                1 => stats.b_slices += 1,
                2 => stats.i_slices += 1,
                3 => stats.sp_slices += 1,
                4 => stats.si_slices += 1,
                _ => stats.unknown_slices += 1,
            },
            None => stats.unknown_slices += 1,
        }
    }
    stats
}

/// Compact picture label: `I/P/B/S/T`, `M` for mixed, `?` for unknown.
pub fn picture_type_label(stats: &SliceTypeStats) -> char {
    let categories = u32::from(stats.p_slices > 0)
        + u32::from(stats.b_slices > 0)
        + u32::from(stats.i_slices > 0)
        + u32::from(stats.sp_slices > 0)
        + u32::from(stats.si_slices > 0);
    if categories > 1 {
        return 'M';
    }
    if stats.b_slices > 0 {
        return 'B';
    }
    if stats.p_slices > 0 {
        return 'P';
    }
    if stats.i_slices > 0 || stats.idr_nalus > 0 {
        return 'I';
    }
    if stats.sp_slices > 0 {
        return 'S';
    }
    if stats.si_slices > 0 {
        return 'T';
    }
    '?'
}

/// Counters for parameter-set / boundary anomalies seen by the eager
/// assembler.
#[derive(Debug, Clone, Copy, PartialEq, Eq, Default)]
pub struct EagerCounters {
    pub orphan_pps: u64,
    pub orphan_idr: u64,
    pub slice_breaks_param_set: u64,
    pub param_set_resets: u64,
    pub unknown_nal: u64,
}

#[derive(Debug, Clone, Copy, PartialEq, Eq)]
enum EagerState {
    Idle,
    GotSps,
    GotSpsPps,
}

/// Reassembles the cora SDK's one-NAL-per-sample H.264 stream into whole
/// Annex-B access units. Port of `EagerCoraSdkNalAssembler`.
///
/// Strategy: `[SPS][PPS][IDR]` is emitted when the IDR arrives after an
/// SPS+PPS pair; a lone non-IDR slice is emitted immediately. Parameter-set
/// orphans are dropped and counted. The assembler holds at most one ready AU;
/// the caller must [`take`](Self::take) before the next [`feed`](Self::feed).
#[derive(Debug, Default)]
pub struct EagerCoraSdkNalAssembler {
    state: Option<EagerState>,
    pending: Vec<u8>,
    pending_ts_us: u64,
    pps_offset: usize,
    ready_buf: Vec<u8>,
    ready_ts_us: u64,
    ready: bool,
    counters: EagerCounters,
}

impl EagerCoraSdkNalAssembler {
    pub fn new() -> Self {
        Self {
            state: Some(EagerState::Idle),
            ..Default::default()
        }
    }

    pub fn is_ready(&self) -> bool {
        self.ready
    }

    pub fn pending_bytes(&self) -> usize {
        self.pending.len()
    }

    pub fn counters(&self) -> EagerCounters {
        self.counters
    }

    fn state(&self) -> EagerState {
        self.state.unwrap_or(EagerState::Idle)
    }

    fn emit_pending(&mut self) {
        if self.pending.is_empty() {
            return;
        }
        self.ready_buf = std::mem::take(&mut self.pending);
        self.ready_ts_us = self.pending_ts_us;
        self.pending_ts_us = 0;
        self.pps_offset = 0;
        self.state = Some(EagerState::Idle);
        self.ready = true;
    }

    fn emit_single(&mut self, data: &[u8], timestamp_us: u64) {
        self.ready_buf.clear();
        self.ready_buf.extend_from_slice(data);
        self.ready_ts_us = timestamp_us;
        self.ready = true;
    }

    /// Feed one NAL-only sample (must start with a start code) plus its µs
    /// timestamp. Returns true when an AU has just become ready.
    pub fn feed(&mut self, data: &[u8], timestamp_us: u64) -> bool {
        if !has_annexb_start_code(data) || data.len() < 4 {
            return false;
        }
        let offsets = find_nal_offsets(data);
        if offsets.is_empty() {
            return false;
        }
        // Multi-NAL sample → assume a complete AU; drop any param-set buffer.
        if offsets.len() > 1 {
            if !self.pending.is_empty() {
                self.pending.clear();
                self.pending_ts_us = 0;
                self.pps_offset = 0;
                self.state = Some(EagerState::Idle);
            }
            self.emit_single(data, timestamp_us);
            return true;
        }

        let nal_type = data[offsets[0]] & 0x1F;

        match self.state() {
            EagerState::Idle => {
                match nal_type {
                    NAL_TYPE_SPS => {
                        self.pending.clear();
                        self.append(data, timestamp_us);
                        self.state = Some(EagerState::GotSps);
                    }
                    NAL_TYPE_PPS => self.counters.orphan_pps += 1,
                    NAL_TYPE_IDR => self.counters.orphan_idr += 1,
                    NAL_TYPE_NON_IDR => {
                        self.emit_single(data, timestamp_us);
                        return true;
                    }
                    _ => self.counters.unknown_nal += 1,
                }
                false
            }
            EagerState::GotSps => {
                match nal_type {
                    NAL_TYPE_SPS => {
                        self.counters.param_set_resets += 1;
                        self.pending.clear();
                        self.append(data, timestamp_us);
                        // state stays GotSps
                    }
                    NAL_TYPE_PPS => {
                        self.pps_offset = self.pending.len();
                        self.append(data, timestamp_us);
                        self.state = Some(EagerState::GotSpsPps);
                    }
                    NAL_TYPE_IDR => {
                        self.counters.orphan_idr += 1;
                        self.pending.clear();
                        self.pending_ts_us = 0;
                        self.state = Some(EagerState::Idle);
                    }
                    NAL_TYPE_NON_IDR => {
                        self.counters.slice_breaks_param_set += 1;
                        self.pending.clear();
                        self.pending_ts_us = 0;
                        self.state = Some(EagerState::Idle);
                        self.emit_single(data, timestamp_us);
                        return true;
                    }
                    _ => self.counters.unknown_nal += 1,
                }
                false
            }
            EagerState::GotSpsPps => {
                match nal_type {
                    NAL_TYPE_SPS => {
                        self.counters.param_set_resets += 1;
                        self.pending.clear();
                        self.pps_offset = 0;
                        self.append(data, timestamp_us);
                        self.state = Some(EagerState::GotSps);
                    }
                    NAL_TYPE_PPS => {
                        // Replace previous PPS with this one (keep SPS prefix).
                        self.pending.truncate(self.pps_offset);
                        self.append(data, timestamp_us);
                        // state stays GotSpsPps
                    }
                    NAL_TYPE_IDR => {
                        self.append(data, timestamp_us);
                        self.emit_pending();
                        return true;
                    }
                    NAL_TYPE_NON_IDR => {
                        self.counters.slice_breaks_param_set += 1;
                        self.pending.clear();
                        self.pending_ts_us = 0;
                        self.pps_offset = 0;
                        self.state = Some(EagerState::Idle);
                        self.emit_single(data, timestamp_us);
                        return true;
                    }
                    _ => self.counters.unknown_nal += 1,
                }
                false
            }
        }
    }

    fn append(&mut self, data: &[u8], timestamp_us: u64) {
        if self.pending.is_empty() {
            self.pending.extend_from_slice(data);
            self.pending_ts_us = timestamp_us;
        } else {
            self.pending.extend_from_slice(data);
        }
    }

    /// Force the in-flight buffer out as an AU (shutdown only).
    pub fn flush(&mut self) -> bool {
        if self.pending.is_empty() {
            return self.ready;
        }
        if self.ready {
            return true;
        }
        self.emit_pending();
        self.ready
    }

    /// Consume the ready AU; after this `is_ready()` is false. Returns the AU
    /// bytes and its µs timestamp. Returns `None` if no AU is ready.
    pub fn take(&mut self) -> Option<(Vec<u8>, u64)> {
        if !self.ready {
            return None;
        }
        let buf = std::mem::take(&mut self.ready_buf);
        self.ready = false;
        Some((buf, self.ready_ts_us))
    }
}

// --- test-only mock AU builder, ported from make_mock_annexb_au ---

#[cfg(test)]
fn append_start(out: &mut Vec<u8>) {
    out.extend_from_slice(&[0x00, 0x00, 0x00, 0x01]);
}

#[cfg(test)]
fn append_slice_nal(out: &mut Vec<u8>, header: u8, slice_header: u8, seed: u64, extra_len: u8) {
    append_start(out);
    out.push(header);
    out.push(slice_header);
    for i in 0..extra_len {
        let b = ((seed >> (i * 8)) & 0xFF) as u8;
        out.push(if b != 0 { b } else { 0x01 });
    }
}

#[cfg(test)]
pub fn make_mock_annexb_au(keyframe: bool, frame_index: u64) -> Vec<u8> {
    let mut au = Vec::new();
    if keyframe {
        append_start(&mut au);
        au.push(NAL_HEADER_SPS);
        au.extend_from_slice(&[0x42, 0xC0, 0x28, 0x01, 0x0F]);
        append_start(&mut au);
        au.push(NAL_HEADER_PPS);
        au.extend_from_slice(&[0xEE, 0x01, 0x60]);
        // first_mb_in_slice=0, slice_type=2 (I): bit pattern "1 011".
        append_slice_nal(&mut au, NAL_HEADER_IDR, 0xB0, frame_index, 8);
    } else {
        // first_mb_in_slice=0, slice_type=0 (P): bit pattern "1 1".
        append_slice_nal(&mut au, NAL_HEADER_SLICE, 0xC0, frame_index, 6);
    }
    au
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn keyframe_has_sps_pps_idr_and_start_code() {
        let kf = make_mock_annexb_au(true, 0);
        let (has_sps, has_pps, has_idr) = scan_sps_pps(&kf);
        assert!(
            has_sps && has_pps && has_idr,
            "keyframe must carry SPS+PPS+IDR"
        );
        assert!(has_annexb_start_code(&kf));
        let stats = scan_h264_slice_types(&kf);
        assert_eq!(picture_type_label(&stats), 'I');
        assert!(stats.i_slices > 0);
        assert_eq!(stats.idr_nalus, 1);
    }

    #[test]
    fn delta_frame_is_p_without_idr() {
        let df = make_mock_annexb_au(false, 1);
        let (_, _, has_idr) = scan_sps_pps(&df);
        assert!(!has_idr, "delta frame must not be IDR");
        let stats = scan_h264_slice_types(&df);
        assert_eq!(picture_type_label(&stats), 'P');
    }

    #[test]
    fn empty_has_no_start_code() {
        assert!(!has_annexb_start_code(&[]));
        assert!(!has_annexb_start_code(&[0x00, 0x00]));
        assert!(scan_sps_pps(&[0x00, 0x00]) == (false, false, false));
    }

    #[test]
    fn nal_offsets_three_for_keyframe() {
        let kf = make_mock_annexb_au(true, 0);
        assert_eq!(find_nal_offsets(&kf).len(), 3);
    }

    // Eager assembler: SPS, PPS, IDR (separate samples) reassemble into one AU.
    #[test]
    fn eager_assembles_keyframe_au() {
        let mut a = EagerCoraSdkNalAssembler::new();
        let sps = {
            let mut v = Vec::new();
            append_start(&mut v);
            v.push(NAL_HEADER_SPS);
            v.extend_from_slice(&[0x42, 0xC0, 0x28]);
            v
        };
        let pps = {
            let mut v = Vec::new();
            append_start(&mut v);
            v.push(NAL_HEADER_PPS);
            v.extend_from_slice(&[0xEE, 0x01]);
            v
        };
        let idr = {
            let mut v = Vec::new();
            append_slice_nal(&mut v, NAL_HEADER_IDR, 0xB0, 7, 8);
            v
        };
        assert!(!a.feed(&sps, 100));
        assert!(!a.feed(&pps, 100));
        assert!(a.feed(&idr, 100), "IDR after SPS+PPS completes the AU");
        let (au, ts) = a.take().expect("AU ready");
        assert_eq!(ts, 100);
        let (s, p, i) = scan_sps_pps(&au);
        assert!(s && p && i, "assembled AU carries SPS+PPS+IDR");
        assert!(a.take().is_none());
    }

    // A lone non-IDR slice is emitted immediately.
    #[test]
    fn eager_emits_delta_slice_immediately() {
        let mut a = EagerCoraSdkNalAssembler::new();
        let slice = {
            let mut v = Vec::new();
            append_slice_nal(&mut v, NAL_HEADER_SLICE, 0xC0, 3, 6);
            v
        };
        assert!(a.feed(&slice, 200));
        let (au, ts) = a.take().expect("delta ready");
        assert_eq!(ts, 200);
        assert!(has_annexb_start_code(&au));
    }

    // PPS without a preceding SPS is an orphan, dropped + counted.
    #[test]
    fn eager_counts_orphan_pps() {
        let mut a = EagerCoraSdkNalAssembler::new();
        let pps = {
            let mut v = Vec::new();
            append_start(&mut v);
            v.push(NAL_HEADER_PPS);
            v.extend_from_slice(&[0xEE, 0x01]);
            v
        };
        assert!(!a.feed(&pps, 50));
        assert!(!a.is_ready());
        assert_eq!(a.counters().orphan_pps, 1);
    }
}
