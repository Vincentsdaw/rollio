//! On-demand H.264 IDR synthesis for the passthrough encoder.
//!
//! Some cameras emit an **all-intra** H.264 stream: every frame is an
//! I-slice, but only an occasional one is a true IDR (NAL type 5) with
//! in-band SPS/PPS. The rest are non-IDR coded slices (NAL type 1) and
//! carry no parameter sets, so a decoder that joins mid-stream cannot
//! start until the next natural IDR.
//!
//! When the passthrough param `idr_synthesis` is on, the session caches
//! the SPS/PPS from the last real IDR and, on a keyframe request,
//! rewrites the next intra frame into a genuine IDR access unit
//! (`[SPS][PPS][IDR slice]`). The rewrite is a true bitstream surgery:
//! the slice NAL type goes 1 -> 5, the slice header is re-emitted in the
//! IDR form (`frame_num = 0`, `idr_pic_id` inserted, POC reset, IDR-form
//! `dec_ref_pic_marking`), the slice payload is bit-shifted to follow the
//! new header, and emulation-prevention bytes are recomputed.
//!
//! Only single-slice-group (no FMO) streams are supported; anything the
//! parser cannot handle returns `None` so the caller can fall back to an
//! upstream keyframe request.

use crate::annexb::split_annex_b_nalus;

const START_CODE: [u8; 4] = [0x00, 0x00, 0x00, 0x01];

// ---------------------------------------------------------------------------
// Bit IO over RBSP (emulation-prevention bytes already removed / re-added
// by the callers below).
// ---------------------------------------------------------------------------

struct BitReader<'a> {
    data: &'a [u8],
    bit_pos: usize,
}

impl<'a> BitReader<'a> {
    fn new(data: &'a [u8]) -> Self {
        Self { data, bit_pos: 0 }
    }

    fn total_bits(&self) -> usize {
        self.data.len() * 8
    }

    fn read_bit(&mut self) -> Option<u32> {
        if self.bit_pos >= self.total_bits() {
            return None;
        }
        let byte = self.data[self.bit_pos / 8];
        let shift = 7 - (self.bit_pos % 8);
        self.bit_pos += 1;
        Some(((byte >> shift) & 1) as u32)
    }

    fn read_bits(&mut self, n: u32) -> Option<u32> {
        let mut value = 0u32;
        for _ in 0..n {
            value = (value << 1) | self.read_bit()?;
        }
        Some(value)
    }

    fn read_flag(&mut self) -> Option<bool> {
        Some(self.read_bit()? == 1)
    }

    fn read_ue(&mut self) -> Option<u32> {
        let mut zeros = 0u32;
        while self.read_bit()? == 0 {
            zeros += 1;
            if zeros > 31 {
                return None;
            }
        }
        let mut value: u64 = (1u64 << zeros) - 1;
        if zeros > 0 {
            value += self.read_bits(zeros)? as u64;
        }
        u32::try_from(value).ok()
    }

    fn read_se(&mut self) -> Option<i32> {
        let k = self.read_ue()? as i64;
        let val = if k % 2 == 1 { (k + 1) / 2 } else { -(k / 2) };
        i32::try_from(val).ok()
    }
}

struct BitWriter {
    bytes: Vec<u8>,
    cur: u8,
    nbits: u8,
}

impl BitWriter {
    fn new() -> Self {
        Self {
            bytes: Vec::new(),
            cur: 0,
            nbits: 0,
        }
    }

    fn bit_position(&self) -> usize {
        self.bytes.len() * 8 + self.nbits as usize
    }

    fn write_bit(&mut self, bit: u32) {
        self.cur = (self.cur << 1) | ((bit & 1) as u8);
        self.nbits += 1;
        if self.nbits == 8 {
            self.bytes.push(self.cur);
            self.cur = 0;
            self.nbits = 0;
        }
    }

    fn write_bits(&mut self, value: u32, n: u32) {
        for i in (0..n).rev() {
            self.write_bit((value >> i) & 1);
        }
    }

    fn write_flag(&mut self, value: bool) {
        self.write_bit(u32::from(value));
    }

    fn write_ue(&mut self, value: u32) {
        let v = value as u64 + 1;
        let len = 64 - v.leading_zeros();
        for _ in 0..len - 1 {
            self.write_bit(0);
        }
        for i in (0..len).rev() {
            self.write_bit(((v >> i) & 1) as u32);
        }
    }

    fn write_se(&mut self, value: i32) {
        let v = value as i64;
        let k = if v > 0 { 2 * v - 1 } else { -2 * v };
        self.write_ue(k as u32);
    }

    /// Finish the bit buffer into RBSP bytes, zero-padding the final
    /// partial byte (harmless trailing bits below the rbsp_stop_one_bit).
    fn into_rbsp(mut self) -> Vec<u8> {
        if self.nbits > 0 {
            self.cur <<= 8 - self.nbits;
            self.bytes.push(self.cur);
            self.cur = 0;
            self.nbits = 0;
        }
        self.bytes
    }
}

// ---------------------------------------------------------------------------
// Emulation-prevention byte handling.
// ---------------------------------------------------------------------------

/// Strip emulation-prevention bytes: a `0x03` that follows two `0x00`
/// bytes is removed (RBSP recovery from the encapsulated NAL payload).
fn ebsp_to_rbsp(ebsp: &[u8]) -> Vec<u8> {
    let mut out = Vec::with_capacity(ebsp.len());
    let mut zeros = 0u32;
    for &b in ebsp {
        if zeros >= 2 && b == 0x03 {
            zeros = 0;
            continue;
        }
        out.push(b);
        if b == 0 {
            zeros += 1;
        } else {
            zeros = 0;
        }
    }
    out
}

/// Insert emulation-prevention bytes so no `00 00 00/01/02/03` appears
/// in the encapsulated NAL payload.
fn rbsp_to_ebsp(rbsp: &[u8]) -> Vec<u8> {
    let mut out = Vec::with_capacity(rbsp.len() + rbsp.len() / 3 + 2);
    let mut zeros = 0u32;
    for &b in rbsp {
        if zeros >= 2 && b <= 0x03 {
            out.push(0x03);
            zeros = 0;
        }
        out.push(b);
        if b == 0 {
            zeros += 1;
        } else {
            zeros = 0;
        }
    }
    out
}

// ---------------------------------------------------------------------------
// Minimal SPS / PPS parsing (only the fields the slice-header rewrite needs).
// ---------------------------------------------------------------------------

#[derive(Debug, Clone, Copy)]
pub struct Sps {
    separate_colour_plane_flag: bool,
    log2_max_frame_num: u32,
    pic_order_cnt_type: u32,
    log2_max_pic_order_cnt_lsb: u32,
    delta_pic_order_always_zero_flag: bool,
    frame_mbs_only_flag: bool,
}

#[derive(Debug, Clone, Copy)]
pub struct Pps {
    entropy_coding_mode_flag: bool,
    bottom_field_pic_order_in_frame_present_flag: bool,
    deblocking_filter_control_present_flag: bool,
    redundant_pic_cnt_present_flag: bool,
}

fn skip_scaling_list(r: &mut BitReader, size: u32) -> Option<()> {
    let mut last_scale: i32 = 8;
    let mut next_scale: i32 = 8;
    for _ in 0..size {
        if next_scale != 0 {
            let delta = r.read_se()?;
            next_scale = (last_scale + delta + 256) % 256;
        }
        if next_scale != 0 {
            last_scale = next_scale;
        }
    }
    Some(())
}

/// Parse an SPS NAL (including its 1-byte NAL header) into the subset of
/// fields needed for slice-header rewriting.
pub fn parse_sps(nal: &[u8]) -> Option<Sps> {
    if nal.is_empty() || (nal[0] & 0x1F) != 7 {
        return None;
    }
    let rbsp = ebsp_to_rbsp(&nal[1..]);
    let mut r = BitReader::new(&rbsp);

    let profile_idc = r.read_bits(8)?;
    let _constraints = r.read_bits(8)?;
    let _level_idc = r.read_bits(8)?;
    let _sps_id = r.read_ue()?;

    let mut separate_colour_plane_flag = false;
    if matches!(
        profile_idc,
        100 | 110 | 122 | 244 | 44 | 83 | 86 | 118 | 128 | 138 | 139 | 134 | 135
    ) {
        let chroma_format_idc = r.read_ue()?;
        if chroma_format_idc == 3 {
            separate_colour_plane_flag = r.read_flag()?;
        }
        let _bit_depth_luma_minus8 = r.read_ue()?;
        let _bit_depth_chroma_minus8 = r.read_ue()?;
        let _qpprime_y_zero_transform_bypass_flag = r.read_flag()?;
        let seq_scaling_matrix_present_flag = r.read_flag()?;
        if seq_scaling_matrix_present_flag {
            let count = if chroma_format_idc != 3 { 8 } else { 12 };
            for i in 0..count {
                let present = r.read_flag()?;
                if present {
                    let size = if i < 6 { 16 } else { 64 };
                    skip_scaling_list(&mut r, size)?;
                }
            }
        }
    }

    let log2_max_frame_num = r.read_ue()? + 4;
    let pic_order_cnt_type = r.read_ue()?;
    let mut log2_max_pic_order_cnt_lsb = 0;
    let mut delta_pic_order_always_zero_flag = false;
    if pic_order_cnt_type == 0 {
        log2_max_pic_order_cnt_lsb = r.read_ue()? + 4;
    } else if pic_order_cnt_type == 1 {
        delta_pic_order_always_zero_flag = r.read_flag()?;
        let _offset_for_non_ref_pic = r.read_se()?;
        let _offset_for_top_to_bottom_field = r.read_se()?;
        let num_ref_frames_in_pic_order_cnt_cycle = r.read_ue()?;
        for _ in 0..num_ref_frames_in_pic_order_cnt_cycle {
            let _offset = r.read_se()?;
        }
    }

    let _max_num_ref_frames = r.read_ue()?;
    let _gaps_in_frame_num_value_allowed_flag = r.read_flag()?;
    let _pic_width_in_mbs_minus1 = r.read_ue()?;
    let _pic_height_in_map_units_minus1 = r.read_ue()?;
    let frame_mbs_only_flag = r.read_flag()?;

    Some(Sps {
        separate_colour_plane_flag,
        log2_max_frame_num,
        pic_order_cnt_type,
        log2_max_pic_order_cnt_lsb,
        delta_pic_order_always_zero_flag,
        frame_mbs_only_flag,
    })
}

/// Parse a PPS NAL (including its 1-byte NAL header). Returns `None` for
/// multi-slice-group (FMO) streams, which the rewrite does not support.
pub fn parse_pps(nal: &[u8]) -> Option<Pps> {
    if nal.is_empty() || (nal[0] & 0x1F) != 8 {
        return None;
    }
    let rbsp = ebsp_to_rbsp(&nal[1..]);
    let mut r = BitReader::new(&rbsp);

    let _pps_id = r.read_ue()?;
    let _sps_id = r.read_ue()?;
    let entropy_coding_mode_flag = r.read_flag()?;
    let bottom_field_pic_order_in_frame_present_flag = r.read_flag()?;
    let num_slice_groups_minus1 = r.read_ue()?;
    if num_slice_groups_minus1 > 0 {
        // FMO: slice_group_change_cycle would appear in the slice header
        // tail; unsupported, fall back to an upstream keyframe request.
        return None;
    }
    let _num_ref_idx_l0_default_active_minus1 = r.read_ue()?;
    let _num_ref_idx_l1_default_active_minus1 = r.read_ue()?;
    let _weighted_pred_flag = r.read_flag()?;
    let _weighted_bipred_idc = r.read_bits(2)?;
    let _pic_init_qp_minus26 = r.read_se()?;
    let _pic_init_qs_minus26 = r.read_se()?;
    let _chroma_qp_index_offset = r.read_se()?;
    let deblocking_filter_control_present_flag = r.read_flag()?;
    let _constrained_intra_pred_flag = r.read_flag()?;
    let redundant_pic_cnt_present_flag = r.read_flag()?;

    Some(Pps {
        entropy_coding_mode_flag,
        bottom_field_pic_order_in_frame_present_flag,
        deblocking_filter_control_present_flag,
        redundant_pic_cnt_present_flag,
    })
}

// ---------------------------------------------------------------------------
// Cached parameter sets.
// ---------------------------------------------------------------------------

/// SPS/PPS captured from the last real IDR: both the raw NAL bytes (for
/// prepending) and their parsed subsets (for slice rewriting).
#[derive(Debug, Clone)]
pub struct ParameterSets {
    pub sps_nal: Vec<u8>,
    pub pps_nal: Vec<u8>,
    sps: Sps,
    pps: Pps,
}

/// Extract and parse the SPS+PPS from an Annex B AU (typically a real
/// IDR keyframe AU). Returns `None` if either is missing or unparseable.
pub fn parse_parameter_sets(au: &[u8]) -> Option<ParameterSets> {
    let mut sps_nal: Option<Vec<u8>> = None;
    let mut pps_nal: Option<Vec<u8>> = None;
    for nal in split_annex_b_nalus(au) {
        if nal.is_empty() {
            continue;
        }
        match nal[0] & 0x1F {
            7 => {
                sps_nal.get_or_insert_with(|| nal.to_vec());
            }
            8 => {
                pps_nal.get_or_insert_with(|| nal.to_vec());
            }
            _ => {}
        }
    }
    let sps_nal = sps_nal?;
    let pps_nal = pps_nal?;
    let sps = parse_sps(&sps_nal)?;
    let pps = parse_pps(&pps_nal)?;
    Some(ParameterSets {
        sps_nal,
        pps_nal,
        sps,
        pps,
    })
}

// ---------------------------------------------------------------------------
// Slice rewrite + AU synthesis.
// ---------------------------------------------------------------------------

/// Rewrite a single coded-slice NAL into a genuine IDR slice NAL.
///
/// Returns the converted NAL (with its 1-byte header, without a start
/// code). Returns `None` for anything that isn't a convertible non-IDR
/// I-slice; if the NAL is already an IDR it is returned unchanged.
fn convert_islice_to_idr(slice_nal: &[u8], sps: &Sps, pps: &Pps) -> Option<Vec<u8>> {
    if slice_nal.is_empty() {
        return None;
    }
    let header = slice_nal[0];
    let nal_ref_idc = (header >> 5) & 0x03;
    let nal_type = header & 0x1F;
    if nal_type == 5 {
        return Some(slice_nal.to_vec());
    }
    if nal_type != 1 {
        return None;
    }

    let rbsp = ebsp_to_rbsp(&slice_nal[1..]);
    let mut r = BitReader::new(&rbsp);

    let first_mb_in_slice = r.read_ue()?;
    let slice_type = r.read_ue()?;
    // I-slice only (slice_type 2 or 7). Everything else references other
    // pictures and cannot be promoted to a clean IDR.
    if slice_type % 5 != 2 {
        return None;
    }
    let pic_parameter_set_id = r.read_ue()?;
    let colour_plane_id = if sps.separate_colour_plane_flag {
        Some(r.read_bits(2)?)
    } else {
        None
    };
    let _frame_num = r.read_bits(sps.log2_max_frame_num)?;

    let mut field_pic_flag = false;
    let mut bottom_field_flag = false;
    if !sps.frame_mbs_only_flag {
        field_pic_flag = r.read_flag()?;
        if field_pic_flag {
            bottom_field_flag = r.read_flag()?;
        }
    }

    // Non-IDR source carries no idr_pic_id.
    if sps.pic_order_cnt_type == 0 {
        let _pic_order_cnt_lsb = r.read_bits(sps.log2_max_pic_order_cnt_lsb)?;
        if pps.bottom_field_pic_order_in_frame_present_flag && !field_pic_flag {
            let _delta_pic_order_cnt_bottom = r.read_se()?;
        }
    } else if sps.pic_order_cnt_type == 1 && !sps.delta_pic_order_always_zero_flag {
        let _delta0 = r.read_se()?;
        if pps.bottom_field_pic_order_in_frame_present_flag && !field_pic_flag {
            let _delta1 = r.read_se()?;
        }
    }

    let redundant_pic_cnt = if pps.redundant_pic_cnt_present_flag {
        Some(r.read_ue()?)
    } else {
        None
    };

    // I-slice: no ref_pic_list_modification, no pred_weight_table.
    // Consume the source dec_ref_pic_marking (non-IDR form) when present.
    if nal_ref_idc != 0 {
        let adaptive = r.read_flag()?;
        if adaptive {
            loop {
                let mmco = r.read_ue()?;
                match mmco {
                    0 => break,
                    1 | 2 | 4 | 6 => {
                        let _ = r.read_ue()?;
                    }
                    3 => {
                        let _ = r.read_ue()?;
                        let _ = r.read_ue()?;
                    }
                    5 => {}
                    _ => return None,
                }
            }
        }
    }

    // Tail fields that we must re-emit explicitly so we can re-align the
    // CABAC slice data to a byte boundary after the new header.
    let slice_qp_delta = r.read_se()?;
    let deblocking = if pps.deblocking_filter_control_present_flag {
        let disable_idc = r.read_ue()?;
        if disable_idc != 1 {
            Some((disable_idc, Some((r.read_se()?, r.read_se()?))))
        } else {
            Some((disable_idc, None))
        }
    } else {
        None
    };

    // --- Build the IDR slice header. ---
    let mut w = BitWriter::new();
    w.write_ue(first_mb_in_slice);
    w.write_ue(slice_type);
    w.write_ue(pic_parameter_set_id);
    if let Some(cp) = colour_plane_id {
        w.write_bits(cp, 2);
    }
    // IDR frame_num must be 0.
    w.write_bits(0, sps.log2_max_frame_num);
    if !sps.frame_mbs_only_flag {
        w.write_flag(field_pic_flag);
        if field_pic_flag {
            w.write_flag(bottom_field_flag);
        }
    }
    // idr_pic_id (new for IDR).
    w.write_ue(0);
    if sps.pic_order_cnt_type == 0 {
        // Reset POC for the IDR.
        w.write_bits(0, sps.log2_max_pic_order_cnt_lsb);
        if pps.bottom_field_pic_order_in_frame_present_flag && !field_pic_flag {
            w.write_se(0);
        }
    } else if sps.pic_order_cnt_type == 1 && !sps.delta_pic_order_always_zero_flag {
        w.write_se(0);
        if pps.bottom_field_pic_order_in_frame_present_flag && !field_pic_flag {
            w.write_se(0);
        }
    }
    if let Some(rp) = redundant_pic_cnt {
        w.write_ue(rp);
    }
    // dec_ref_pic_marking, IDR form (IDR is always a reference picture).
    w.write_flag(false); // no_output_of_prior_pics_flag
    w.write_flag(false); // long_term_reference_flag

    // Tail.
    w.write_se(slice_qp_delta);
    if let Some((disable_idc, offsets)) = deblocking {
        w.write_ue(disable_idc);
        if let Some((alpha, beta)) = offsets {
            w.write_se(alpha);
            w.write_se(beta);
        }
    }

    let out_rbsp = if pps.entropy_coding_mode_flag {
        // CABAC: slice_data is byte-aligned. Consume the source
        // cabac_alignment_one_bit run, then byte-copy the slice data.
        while !r.bit_pos.is_multiple_of(8) {
            let _ = r.read_bit()?;
        }
        let slice_data_start = r.bit_pos / 8;
        if slice_data_start > rbsp.len() {
            return None;
        }
        while !w.bit_position().is_multiple_of(8) {
            w.write_bit(1);
        }
        let mut out = w.into_rbsp();
        out.extend_from_slice(&rbsp[slice_data_start..]);
        out
    } else {
        // CAVLC: slice_data is a continuous bitstream; bit-copy verbatim.
        let total_bits = rbsp.len() * 8;
        while r.bit_pos < total_bits {
            w.write_bit(r.read_bit()?);
        }
        w.into_rbsp()
    };

    let ebsp = rbsp_to_ebsp(&out_rbsp);
    // IDR must be a reference picture: keep the source nal_ref_idc when
    // non-zero, otherwise force a non-zero value.
    let out_ref_idc = if nal_ref_idc == 0 { 3 } else { nal_ref_idc };
    let out_header = (out_ref_idc << 5) | 5;
    let mut out = Vec::with_capacity(1 + ebsp.len());
    out.push(out_header);
    out.extend_from_slice(&ebsp);
    Some(out)
}

/// Synthesize a self-contained IDR access unit from an all-intra non-IDR
/// AU, prepending the cached SPS/PPS and converting every coded slice to
/// the IDR form. Returns `None` if any slice cannot be converted (caller
/// falls back to an upstream keyframe request).
pub fn synthesize_idr_au(au: &[u8], params: &ParameterSets) -> Option<Vec<u8>> {
    let mut out = Vec::with_capacity(au.len() + params.sps_nal.len() + params.pps_nal.len() + 12);
    out.extend_from_slice(&START_CODE);
    out.extend_from_slice(&params.sps_nal);
    out.extend_from_slice(&START_CODE);
    out.extend_from_slice(&params.pps_nal);

    let mut converted_any = false;
    for nal in split_annex_b_nalus(au) {
        if nal.is_empty() {
            continue;
        }
        match nal[0] & 0x1F {
            1 => {
                let idr = convert_islice_to_idr(nal, &params.sps, &params.pps)?;
                out.extend_from_slice(&START_CODE);
                out.extend_from_slice(&idr);
                converted_any = true;
            }
            5 => {
                out.extend_from_slice(&START_CODE);
                out.extend_from_slice(nal);
                converted_any = true;
            }
            // SPS/PPS already prepended from the cache; drop SEI/AUD/etc.
            _ => {}
        }
    }

    if converted_any {
        Some(out)
    } else {
        None
    }
}

// Deterministic H.264 NAL builders shared by this module's tests and the
// passthrough session tests, so both exercise real (parseable) bitstreams.
#[cfg(test)]
pub(crate) mod test_support {
    use super::{rbsp_to_ebsp, BitWriter, Sps};

    /// Baseline-style SPS NAL: profile 66, POC type 0, frame_mbs_only=1,
    /// log2_max_frame_num=4, log2_max_poc_lsb=6.
    pub(crate) fn build_sps_nal() -> Vec<u8> {
        let mut w = BitWriter::new();
        w.write_bits(66, 8); // profile_idc (not a high profile)
        w.write_bits(0xC0, 8); // constraint flags + reserved
        w.write_bits(30, 8); // level_idc
        w.write_ue(0); // seq_parameter_set_id
        w.write_ue(0); // log2_max_frame_num_minus4 -> 4
        w.write_ue(0); // pic_order_cnt_type
        w.write_ue(2); // log2_max_pic_order_cnt_lsb_minus4 -> 6
        w.write_ue(1); // max_num_ref_frames
        w.write_flag(false); // gaps_in_frame_num_value_allowed_flag
        w.write_ue(79); // pic_width_in_mbs_minus1 (1280)
        w.write_ue(44); // pic_height_in_map_units_minus1 (720)
        w.write_flag(true); // frame_mbs_only_flag
        w.write_flag(true); // direct_8x8_inference_flag
        w.write_flag(false); // frame_cropping_flag
        w.write_flag(false); // vui_parameters_present_flag
        w.write_bit(1); // rbsp_stop_one_bit
        let rbsp = w.into_rbsp();
        let mut nal = vec![0x67];
        nal.extend_from_slice(&rbsp_to_ebsp(&rbsp));
        nal
    }

    /// Single-slice-group PPS. `cabac` selects entropy mode; `deblocking`
    /// toggles deblocking_filter_control_present_flag.
    pub(crate) fn build_pps_nal(cabac: bool, deblocking: bool) -> Vec<u8> {
        let mut w = BitWriter::new();
        w.write_ue(0); // pic_parameter_set_id
        w.write_ue(0); // seq_parameter_set_id
        w.write_flag(cabac); // entropy_coding_mode_flag
        w.write_flag(false); // bottom_field_pic_order_in_frame_present_flag
        w.write_ue(0); // num_slice_groups_minus1
        w.write_ue(0); // num_ref_idx_l0_default_active_minus1
        w.write_ue(0); // num_ref_idx_l1_default_active_minus1
        w.write_flag(false); // weighted_pred_flag
        w.write_bits(0, 2); // weighted_bipred_idc
        w.write_se(0); // pic_init_qp_minus26
        w.write_se(0); // pic_init_qs_minus26
        w.write_se(0); // chroma_qp_index_offset
        w.write_flag(deblocking); // deblocking_filter_control_present_flag
        w.write_flag(false); // constrained_intra_pred_flag
        w.write_flag(false); // redundant_pic_cnt_present_flag
        w.write_bit(1); // rbsp_stop_one_bit
        let rbsp = w.into_rbsp();
        let mut nal = vec![0x68];
        nal.extend_from_slice(&rbsp_to_ebsp(&rbsp));
        nal
    }

    /// Non-IDR I-slice NAL whose header matches the SPS/PPS above.
    pub(crate) fn build_islice_nal(
        sps: &Sps,
        cabac: bool,
        deblocking: bool,
        nal_ref_idc: u8,
        frame_num: u32,
        slice_data: &[u8],
    ) -> Vec<u8> {
        let mut w = BitWriter::new();
        w.write_ue(0); // first_mb_in_slice
        w.write_ue(7); // slice_type (I, all slices)
        w.write_ue(0); // pps_id
        w.write_bits(frame_num, sps.log2_max_frame_num);
        w.write_bits(9, sps.log2_max_pic_order_cnt_lsb); // pic_order_cnt_lsb
        if nal_ref_idc != 0 {
            w.write_flag(false); // adaptive_ref_pic_marking_mode_flag
        }
        w.write_se(3); // slice_qp_delta
        if deblocking {
            w.write_ue(1); // disable_deblocking_filter_idc = 1 (no offsets)
        }
        if cabac {
            while !w.bit_position().is_multiple_of(8) {
                w.write_bit(1);
            }
            for &b in slice_data {
                w.write_bits(b as u32, 8);
            }
        } else {
            for &b in slice_data {
                w.write_bits(b as u32, 8);
            }
            w.write_bit(1); // rbsp_stop_one_bit
        }
        let rbsp = w.into_rbsp();
        let mut nal = vec![(nal_ref_idc << 5) | 1];
        nal.extend_from_slice(&rbsp_to_ebsp(&rbsp));
        nal
    }

    /// Assemble an Annex B AU from arbitrary NALs (4-byte start codes).
    pub(crate) fn assemble_au(nals: &[&[u8]]) -> Vec<u8> {
        const SC: [u8; 4] = [0, 0, 0, 1];
        let mut au = Vec::new();
        for nal in nals {
            au.extend_from_slice(&SC);
            au.extend_from_slice(nal);
        }
        au
    }
}

#[cfg(test)]
mod tests {
    use super::test_support::{build_islice_nal, build_pps_nal, build_sps_nal};
    use super::*;

    #[test]
    fn bit_reader_writer_ue_roundtrip() {
        let values = [0u32, 1, 2, 3, 4, 7, 8, 100, 255, 1023, 65535];
        let mut w = BitWriter::new();
        for &v in &values {
            w.write_ue(v);
        }
        let rbsp = w.into_rbsp();
        let mut r = BitReader::new(&rbsp);
        for &v in &values {
            assert_eq!(r.read_ue().unwrap(), v);
        }
    }

    #[test]
    fn bit_reader_writer_se_roundtrip() {
        let values = [0i32, 1, -1, 2, -2, 3, -3, 50, -50, 1000, -1000];
        let mut w = BitWriter::new();
        for &v in &values {
            w.write_se(v);
        }
        let rbsp = w.into_rbsp();
        let mut r = BitReader::new(&rbsp);
        for &v in &values {
            assert_eq!(r.read_se().unwrap(), v);
        }
    }

    #[test]
    fn bit_reader_writer_mixed_roundtrip() {
        let mut w = BitWriter::new();
        w.write_bits(0b101, 3);
        w.write_ue(42);
        w.write_flag(true);
        w.write_se(-7);
        w.write_bits(0xABCD, 16);
        let rbsp = w.into_rbsp();
        let mut r = BitReader::new(&rbsp);
        assert_eq!(r.read_bits(3).unwrap(), 0b101);
        assert_eq!(r.read_ue().unwrap(), 42);
        assert!(r.read_flag().unwrap());
        assert_eq!(r.read_se().unwrap(), -7);
        assert_eq!(r.read_bits(16).unwrap(), 0xABCD);
    }

    #[test]
    fn epb_roundtrip_inserts_and_strips() {
        let rbsp = vec![
            0x00, 0x00, 0x00, 0x01, 0x00, 0x00, 0x03, 0xFF, 0x00, 0x00, 0x02,
        ];
        let ebsp = rbsp_to_ebsp(&rbsp);
        // Every 00 00 followed by <=03 must have an inserted 03.
        assert!(ebsp.len() > rbsp.len());
        assert_eq!(ebsp_to_rbsp(&ebsp), rbsp);
    }

    #[test]
    fn epb_strip_handles_no_emulation() {
        let rbsp = vec![0x67, 0x42, 0xC0, 0x1E, 0xAB];
        assert_eq!(ebsp_to_rbsp(&rbsp), rbsp);
        assert_eq!(rbsp_to_ebsp(&rbsp), rbsp);
    }

    #[test]
    fn parse_sps_baseline() {
        let sps = parse_sps(&build_sps_nal()).expect("sps parses");
        assert!(sps.frame_mbs_only_flag);
        assert_eq!(sps.log2_max_frame_num, 4);
        assert_eq!(sps.pic_order_cnt_type, 0);
        assert_eq!(sps.log2_max_pic_order_cnt_lsb, 6);
        assert!(!sps.separate_colour_plane_flag);
    }

    #[test]
    fn parse_pps_cavlc_and_cabac() {
        let cavlc = parse_pps(&build_pps_nal(false, false)).expect("cavlc pps");
        assert!(!cavlc.entropy_coding_mode_flag);
        let cabac = parse_pps(&build_pps_nal(true, true)).expect("cabac pps");
        assert!(cabac.entropy_coding_mode_flag);
        assert!(cabac.deblocking_filter_control_present_flag);
    }

    #[test]
    fn parse_pps_rejects_fmo() {
        // num_slice_groups_minus1 > 0 -> unsupported.
        let mut w = BitWriter::new();
        w.write_ue(0); // pps_id
        w.write_ue(0); // sps_id
        w.write_flag(false); // entropy
        w.write_flag(false); // bottom_field...
        w.write_ue(1); // num_slice_groups_minus1 = 1 (FMO)
        w.write_bit(1);
        let rbsp = w.into_rbsp();
        let mut nal = vec![0x68];
        nal.extend_from_slice(&rbsp_to_ebsp(&rbsp));
        assert!(parse_pps(&nal).is_none());
    }

    #[test]
    fn convert_cavlc_islice_to_idr_preserves_slice_data() {
        let sps = parse_sps(&build_sps_nal()).unwrap();
        let pps = parse_pps(&build_pps_nal(false, false)).unwrap();
        let data = [0xA5u8, 0x3C, 0x91];
        let slice_nal = build_islice_nal(&sps, false, false, 2, 5, &data);

        let idr = convert_islice_to_idr(&slice_nal, &sps, &pps).expect("converts");
        assert_eq!(idr[0] & 0x1F, 5, "NAL type must be IDR");
        assert_ne!((idr[0] >> 5) & 0x03, 0, "IDR must be a reference picture");

        let rbsp = ebsp_to_rbsp(&idr[1..]);
        let mut r = BitReader::new(&rbsp);
        assert_eq!(r.read_ue().unwrap(), 0); // first_mb_in_slice
        assert_eq!(r.read_ue().unwrap(), 7); // slice_type
        assert_eq!(r.read_ue().unwrap(), 0); // pps_id
        assert_eq!(r.read_bits(sps.log2_max_frame_num).unwrap(), 0); // frame_num reset
        assert_eq!(r.read_ue().unwrap(), 0); // idr_pic_id inserted
        assert_eq!(r.read_bits(sps.log2_max_pic_order_cnt_lsb).unwrap(), 0); // poc reset
        assert!(!r.read_flag().unwrap()); // no_output_of_prior_pics_flag
        assert!(!r.read_flag().unwrap()); // long_term_reference_flag
        assert_eq!(r.read_se().unwrap(), 3); // slice_qp_delta preserved
        for &b in &data {
            assert_eq!(r.read_bits(8).unwrap(), b as u32, "slice data preserved");
        }
    }

    #[test]
    fn convert_cabac_islice_realigns_and_keeps_data_bytes() {
        let sps = parse_sps(&build_sps_nal()).unwrap();
        let pps = parse_pps(&build_pps_nal(true, true)).unwrap();
        let data = [0xDEu8, 0xAD, 0xBE, 0xEF];
        let slice_nal = build_islice_nal(&sps, true, true, 3, 7, &data);

        let idr = convert_islice_to_idr(&slice_nal, &sps, &pps).expect("converts");
        assert_eq!(idr[0] & 0x1F, 5);

        // The CABAC slice data must still be byte-aligned and unchanged.
        let rbsp = ebsp_to_rbsp(&idr[1..]);
        let mut r = BitReader::new(&rbsp);
        assert_eq!(r.read_ue().unwrap(), 0); // first_mb_in_slice
        assert_eq!(r.read_ue().unwrap(), 7); // slice_type
        assert_eq!(r.read_ue().unwrap(), 0); // pps_id
        assert_eq!(r.read_bits(sps.log2_max_frame_num).unwrap(), 0);
        assert_eq!(r.read_ue().unwrap(), 0); // idr_pic_id
        assert_eq!(r.read_bits(sps.log2_max_pic_order_cnt_lsb).unwrap(), 0);
        assert!(!r.read_flag().unwrap());
        assert!(!r.read_flag().unwrap());
        assert_eq!(r.read_se().unwrap(), 3); // slice_qp_delta
                                             // The rewrite re-aligns CABAC slice data to a byte boundary, so the
                                             // original byte-aligned slice data must reappear verbatim at the tail.
        let tail = &rbsp[rbsp.len() - data.len()..];
        assert_eq!(tail, &data, "byte-aligned CABAC slice data preserved");
    }

    #[test]
    fn convert_handles_nonreference_islice() {
        // nal_ref_idc == 0: source has no dec_ref_pic_marking, but the IDR
        // form must add one. The conversion must still succeed.
        let sps = parse_sps(&build_sps_nal()).unwrap();
        let pps = parse_pps(&build_pps_nal(false, false)).unwrap();
        let data = [0x11u8, 0x22];
        let slice_nal = build_islice_nal(&sps, false, false, 0, 4, &data);
        let idr = convert_islice_to_idr(&slice_nal, &sps, &pps).expect("converts");
        assert_eq!(idr[0] & 0x1F, 5);
        assert_ne!(
            (idr[0] >> 5) & 0x03,
            0,
            "synthesized IDR must be referenced"
        );
    }

    #[test]
    fn convert_rejects_p_slice() {
        let sps = parse_sps(&build_sps_nal()).unwrap();
        let pps = parse_pps(&build_pps_nal(false, false)).unwrap();
        let mut w = BitWriter::new();
        w.write_ue(0); // first_mb_in_slice
        w.write_ue(0); // slice_type 0 -> P
        w.write_ue(0); // pps_id
        w.write_bits(1, sps.log2_max_frame_num);
        w.write_bits(2, sps.log2_max_pic_order_cnt_lsb);
        w.write_bit(1);
        let rbsp = w.into_rbsp();
        let mut slice_nal = vec![(2u8 << 5) | 1];
        slice_nal.extend_from_slice(&rbsp_to_ebsp(&rbsp));
        assert!(convert_islice_to_idr(&slice_nal, &sps, &pps).is_none());
    }

    #[test]
    fn convert_passes_through_existing_idr() {
        let sps = parse_sps(&build_sps_nal()).unwrap();
        let pps = parse_pps(&build_pps_nal(false, false)).unwrap();
        let idr_nal = vec![0x65, 0x88, 0x84, 0x00, 0x10];
        let out = convert_islice_to_idr(&idr_nal, &sps, &pps).unwrap();
        assert_eq!(out, idr_nal);
    }

    #[test]
    fn synthesize_idr_au_prepends_param_sets() {
        let sps_nal = build_sps_nal();
        let pps_nal = build_pps_nal(false, false);
        let sps = parse_sps(&sps_nal).unwrap();
        let pps = parse_pps(&pps_nal).unwrap();
        let params = ParameterSets {
            sps_nal,
            pps_nal,
            sps,
            pps,
        };

        let data = [0x5Au8, 0x33];
        let mut au = Vec::new();
        au.extend_from_slice(&START_CODE);
        au.extend_from_slice(&build_islice_nal(&sps, false, false, 2, 3, &data));

        let out = synthesize_idr_au(&au, &params).expect("synthesizes");
        let nal_types: Vec<u8> = split_annex_b_nalus(&out).map(|n| n[0] & 0x1F).collect();
        assert_eq!(nal_types, vec![7, 8, 5], "AU must be [SPS][PPS][IDR]");
    }

    #[test]
    fn synthesize_idr_au_fails_without_islice() {
        let sps_nal = build_sps_nal();
        let pps_nal = build_pps_nal(false, false);
        let sps = parse_sps(&sps_nal).unwrap();
        let pps = parse_pps(&pps_nal).unwrap();
        let params = ParameterSets {
            sps_nal,
            pps_nal,
            sps,
            pps,
        };
        // AU with only an SEI NAL (type 6) -> nothing to convert.
        let mut au = Vec::new();
        au.extend_from_slice(&START_CODE);
        au.extend_from_slice(&[0x06, 0x00, 0x80]);
        assert!(synthesize_idr_au(&au, &params).is_none());
    }

    /// End-to-end: encode a real all-P stream with one forced non-IDR
    /// I-frame via libx264, synthesize an IDR from that frame, and assert
    /// the synthesized IDR decodes to the exact same pixels as the
    /// original frame decoded in context. Skips gracefully when libx264 /
    /// the H.264 decoder are unavailable or no non-IDR I-frame is produced.
    #[test]
    fn synthesized_idr_decodes_to_identical_pixels() {
        use ffmpeg_next as ffmpeg;

        crate::media::ensure_ffmpeg_initialized().expect("ffmpeg init");

        let Some(x264) = ffmpeg::encoder::find_by_name("libx264") else {
            eprintln!("skipping: libx264 unavailable");
            return;
        };
        let Some(h264dec) = ffmpeg::decoder::find(ffmpeg::codec::Id::H264) else {
            eprintln!("skipping: h264 decoder unavailable");
            return;
        };

        let width: u32 = 160;
        let height: u32 = 96;
        let fps = 30;

        fn fill_yuv420(frame: &mut ffmpeg::frame::Video, seed: usize) {
            let w = frame.width() as usize;
            let h = frame.height() as usize;
            let stride = frame.stride(0);
            let y = frame.data_mut(0);
            for row in 0..h {
                for col in 0..w {
                    y[row * stride + col] = ((col + row * 2 + seed * 3) % 256) as u8;
                }
            }
            for plane in 1..3 {
                let (cw, ch) = (w / 2, h / 2);
                let stride = frame.stride(plane);
                let data = frame.data_mut(plane);
                for row in 0..ch {
                    for col in 0..cw {
                        data[row * stride + col] = ((col * plane + row + seed) % 256) as u8;
                    }
                }
            }
        }

        let mut encoder = ffmpeg::codec::context::Context::new_with_codec(x264)
            .encoder()
            .video()
            .expect("encoder ctx");
        encoder.set_width(width);
        encoder.set_height(height);
        encoder.set_format(ffmpeg::format::Pixel::YUV420P);
        encoder.set_time_base(ffmpeg::Rational(1, fps));
        encoder.set_frame_rate(Some(ffmpeg::Rational(fps, 1)));
        encoder.set_max_b_frames(2);
        let mut opts = ffmpeg::Dictionary::new();
        opts.set("preset", "medium");
        // Open-GOP + B-frames makes the keyint-boundary keyframes non-IDR
        // I-frames (NAL type 1) rather than IDRs; small keyint forces one
        // mid-stream. scenecut off so the only keyframes are at boundaries.
        opts.set(
            "x264-params",
            "open-gop=1:keyint=4:min-keyint=4:scenecut=0:bframes=2:ref=2",
        );
        let mut encoder = encoder.open_as_with(x264, opts).expect("open x264");

        fn drain(encoder: &mut ffmpeg::encoder::Video, aus: &mut Vec<(i64, Vec<u8>)>) {
            let mut pkt = ffmpeg::Packet::empty();
            while encoder.receive_packet(&mut pkt).is_ok() {
                if let Some(data) = pkt.data() {
                    aus.push((pkt.pts().unwrap_or(0), data.to_vec()));
                }
            }
        }

        let frame_count = 16usize;
        let mut aus: Vec<(i64, Vec<u8>)> = Vec::new();
        for i in 0..frame_count {
            let mut frame =
                ffmpeg::frame::Video::new(ffmpeg::format::Pixel::YUV420P, width, height);
            fill_yuv420(&mut frame, i);
            frame.set_pts(Some(i as i64));
            encoder.send_frame(&frame).expect("send frame");
            drain(&mut encoder, &mut aus);
        }
        encoder.send_eof().expect("eof");
        drain(&mut encoder, &mut aus);

        let Some(params) = aus.iter().find_map(|(_, au)| parse_parameter_sets(au)) else {
            eprintln!("skipping: stream carries no SPS/PPS");
            return;
        };

        // First non-IDR frame whose slice(s) are intra (synthesis succeeds).
        let nonidr = aus.iter().find(|(_, au)| {
            !crate::annexb::h264_au_has_idr(au) && synthesize_idr_au(au, &params).is_some()
        });
        let Some((nonidr_pts, nonidr_au)) = nonidr else {
            eprintln!("skipping: encoder produced no convertible non-IDR I-frame");
            return;
        };

        let synthesized = synthesize_idr_au(nonidr_au, &params).expect("synthesize");

        // Decode a packet list into (display pts -> frame). `Packet::copy`
        // drops timestamps, so re-stamp each packet with its display pts
        // (and a monotonic dts) and key decoded frames by best_effort pts.
        // B-frames reorder output, so we match the reference frame by pts.
        fn decode_all(
            dec: ffmpeg::Codec,
            packets: &[(i64, &[u8])],
        ) -> Vec<(i64, ffmpeg::frame::Video)> {
            let mut out = Vec::new();
            let Ok(mut decoder) = ffmpeg::codec::context::Context::new_with_codec(dec)
                .decoder()
                .video()
            else {
                return out;
            };
            let pump = |decoder: &mut ffmpeg::decoder::Video,
                        out: &mut Vec<(i64, ffmpeg::frame::Video)>| {
                let mut f = ffmpeg::frame::Video::empty();
                while decoder.receive_frame(&mut f).is_ok() {
                    let ts = f.timestamp().or_else(|| f.pts()).unwrap_or(i64::MIN);
                    out.push((ts, f.clone()));
                    f = ffmpeg::frame::Video::empty();
                }
            };
            for (dts, (pts, bytes)) in packets.iter().enumerate() {
                let mut pkt = ffmpeg::codec::packet::Packet::copy(bytes);
                pkt.set_pts(Some(*pts));
                pkt.set_dts(Some(dts as i64));
                if decoder.send_packet(&pkt).is_err() {
                    return out;
                }
                pump(&mut decoder, &mut out);
            }
            let _ = decoder.send_eof();
            pump(&mut decoder, &mut out);
            out
        }

        let all_pkts: Vec<(i64, &[u8])> = aus.iter().map(|(pts, v)| (*pts, v.as_slice())).collect();
        let decoded = decode_all(h264dec, &all_pkts);
        let Some((_, reference)) = decoded.iter().find(|(pts, _)| pts == nonidr_pts) else {
            eprintln!("skipping: could not decode the reference frame");
            return;
        };

        let test_frames = decode_all(h264dec, &[(*nonidr_pts, synthesized.as_slice())]);
        let (_, test) = test_frames
            .first()
            .expect("synthesized IDR must decode to a frame");

        assert_eq!(reference.width(), test.width());
        assert_eq!(reference.height(), test.height());
        assert_eq!(reference.planes(), test.planes());
        for plane in 0..reference.planes() {
            let (pw, ph) = if plane == 0 {
                (width as usize, height as usize)
            } else {
                (width as usize / 2, height as usize / 2)
            };
            let (sa, sb) = (reference.stride(plane), test.stride(plane));
            let (da, db) = (reference.data(plane), test.data(plane));
            for row in 0..ph {
                assert_eq!(
                    da[row * sa..row * sa + pw],
                    db[row * sb..row * sb + pw],
                    "plane {plane} row {row} differs between reference and synthesized IDR"
                );
            }
        }
    }
}
