//! Standalone CameraInfo / TFMessage CDR decode over the local C++ shim.
//!
//! metadata-cora no longer creates a DDS participant. It receives raw CDR
//! bytes relayed by `rollio-cora-bridge` over iceoryx2 and decodes each frame
//! here via [`decode_camera_info`] / [`decode_tf_message`], which call the
//! generated `*PubSubType::deserialize` with no participant.

#![allow(dead_code)]

use std::ffi::{c_void, CStr};
use std::slice;

use thiserror::Error;

use crate::ffi;

/// Region-of-interest, mirrored from `sensor_msgs/RegionOfInterest`.
#[derive(Debug, Clone, Default)]
pub struct Roi {
    pub x_offset: u32,
    pub y_offset: u32,
    pub height: u32,
    pub width: u32,
    pub do_rectify: bool,
}

/// One `sensor_msgs/CameraInfo` sample. Fields are owned (no shim borrows).
#[derive(Debug, Clone)]
pub struct CameraInfoSample {
    /// Header stamp in microseconds (0 when unset — caller falls back to the
    /// relay-frame timestamp).
    pub ts_us: u64,
    pub frame_id: String,
    pub height: u32,
    pub width: u32,
    pub distortion_model: String,
    pub d: Vec<f64>,
    pub k: [f64; 9],
    pub r: [f64; 9],
    pub p: [f64; 12],
    pub binning_x: u32,
    pub binning_y: u32,
    pub roi: Roi,
}

/// One transform from a `tf2_msgs/TFMessage`.
#[derive(Debug, Clone)]
pub struct TfTransform {
    pub frame_id: String,
    pub child_frame_id: String,
    pub translation: [f64; 3],
    pub rotation: [f64; 4],
    pub stamp_us: u64,
}

/// A `tf2_msgs/TFMessage` batch.
#[derive(Debug, Clone)]
pub struct TfMessageSample {
    pub ts_us: u64,
    pub transforms: Vec<TfTransform>,
}

#[derive(Debug, Error)]
pub enum DecodeError {
    #[error("null pointer passed to cora_decode_* shim")]
    Null,
    #[error("CDR deserialize failed (malformed frame or type mismatch)")]
    Deserialize,
    #[error("decode shim threw a C++ exception")]
    Exception,
    #[error("decode returned unknown code {0}")]
    Unknown(i32),
}

/// Decode one raw CDR `sensor_msgs/CameraInfo` frame (including the 4-byte
/// encapsulation header).
pub fn decode_camera_info(cdr: &[u8]) -> Result<CameraInfoSample, DecodeError> {
    let mut out: Option<CameraInfoSample> = None;
    // SAFETY: `cdr` is a valid slice; the shim reads only `len` bytes and fires
    // `camera_info_trampoline` synchronously with `&mut out` as the user
    // pointer. Neither pointer is retained past the call.
    let rc = unsafe {
        ffi::cora_decode_camera_info(
            cdr.as_ptr(),
            cdr.len(),
            Some(camera_info_trampoline),
            &mut out as *mut _ as *mut c_void,
        )
    };
    match rc {
        rc if rc == ffi::CORA_DECODE_OK as i32 => out.ok_or(DecodeError::Deserialize),
        rc if rc == ffi::CORA_DECODE_ERR_NULL => Err(DecodeError::Null),
        rc if rc == ffi::CORA_DECODE_ERR_DESERIALIZE => Err(DecodeError::Deserialize),
        rc if rc == ffi::CORA_DECODE_ERR_EXCEPTION => Err(DecodeError::Exception),
        other => Err(DecodeError::Unknown(other)),
    }
}

/// Decode one raw CDR `tf2_msgs/TFMessage` frame (including the 4-byte
/// encapsulation header).
pub fn decode_tf_message(cdr: &[u8]) -> Result<TfMessageSample, DecodeError> {
    let mut out: Option<TfMessageSample> = None;
    let rc = unsafe {
        ffi::cora_decode_tf_message(
            cdr.as_ptr(),
            cdr.len(),
            Some(tf_message_trampoline),
            &mut out as *mut _ as *mut c_void,
        )
    };
    match rc {
        rc if rc == ffi::CORA_DECODE_OK as i32 => out.ok_or(DecodeError::Deserialize),
        rc if rc == ffi::CORA_DECODE_ERR_NULL => Err(DecodeError::Null),
        rc if rc == ffi::CORA_DECODE_ERR_DESERIALIZE => Err(DecodeError::Deserialize),
        rc if rc == ffi::CORA_DECODE_ERR_EXCEPTION => Err(DecodeError::Exception),
        other => Err(DecodeError::Unknown(other)),
    }
}

unsafe fn cstr_to_string(ptr: *const std::os::raw::c_char) -> String {
    if ptr.is_null() {
        return String::new();
    }
    CStr::from_ptr(ptr).to_string_lossy().into_owned()
}

#[allow(clippy::too_many_arguments)]
extern "C" fn camera_info_trampoline(
    ts_us: u64,
    frame_id: *const std::os::raw::c_char,
    height: u32,
    width: u32,
    distortion_model: *const std::os::raw::c_char,
    d: *const f64,
    n_d: usize,
    k: *const f64,
    r: *const f64,
    p: *const f64,
    binning_x: u32,
    binning_y: u32,
    roi: ffi::cora_roi_t,
    user: *mut c_void,
) {
    if user.is_null() {
        return;
    }
    let out = unsafe { &mut *(user as *mut Option<CameraInfoSample>) };

    let d_vec = if d.is_null() || n_d == 0 {
        Vec::new()
    } else {
        unsafe { slice::from_raw_parts(d, n_d) }.to_vec()
    };
    let mut k_arr = [0.0f64; 9];
    if !k.is_null() {
        k_arr.copy_from_slice(unsafe { slice::from_raw_parts(k, 9) });
    }
    let mut r_arr = [0.0f64; 9];
    if !r.is_null() {
        r_arr.copy_from_slice(unsafe { slice::from_raw_parts(r, 9) });
    }
    let mut p_arr = [0.0f64; 12];
    if !p.is_null() {
        p_arr.copy_from_slice(unsafe { slice::from_raw_parts(p, 12) });
    }

    *out = Some(CameraInfoSample {
        ts_us,
        frame_id: unsafe { cstr_to_string(frame_id) },
        height,
        width,
        distortion_model: unsafe { cstr_to_string(distortion_model) },
        d: d_vec,
        k: k_arr,
        r: r_arr,
        p: p_arr,
        binning_x,
        binning_y,
        roi: Roi {
            x_offset: roi.x_offset,
            y_offset: roi.y_offset,
            height: roi.height,
            width: roi.width,
            do_rectify: roi.do_rectify != 0,
        },
    });
}

extern "C" fn tf_message_trampoline(
    ts_us: u64,
    transforms: *const ffi::cora_transform_t,
    n_transforms: usize,
    user: *mut c_void,
) {
    if user.is_null() {
        return;
    }
    let out = unsafe { &mut *(user as *mut Option<TfMessageSample>) };

    let mut owned = Vec::with_capacity(n_transforms);
    if !transforms.is_null() && n_transforms > 0 {
        let raw = unsafe { slice::from_raw_parts(transforms, n_transforms) };
        for t in raw {
            owned.push(TfTransform {
                frame_id: unsafe { cstr_to_string(t.frame_id) },
                child_frame_id: unsafe { cstr_to_string(t.child_frame_id) },
                translation: t.translation,
                rotation: t.rotation,
                stamp_us: t.stamp_us,
            });
        }
    }

    *out = Some(TfMessageSample {
        ts_us,
        transforms: owned,
    });
}
