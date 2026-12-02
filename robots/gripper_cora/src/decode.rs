//! Standalone JointState CDR decode over the local C++ shim.
//!
//! The gripper-cora device no longer creates a DDS participant. It receives raw
//! CDR bytes relayed by `rollio-cora-bridge` over iceoryx2 and decodes each
//! frame here via [`decode_joint_state`], which calls the generated
//! `JointStatePubSubType::deserialize` with no participant.

#![allow(dead_code)]

use std::ffi::{c_char, c_void, CStr};
use std::slice;

use thiserror::Error;

use crate::ffi;

#[derive(Debug, Clone)]
pub struct JointStateSample {
    /// Message header stamp (µs since epoch), or 0 when unset — the caller then
    /// falls back to the relay header timestamp.
    pub ts_us: u64,
    pub names: Vec<String>,
    pub positions: Vec<f64>,
    pub velocities: Vec<f64>,
    pub efforts: Vec<f64>,
}

#[derive(Debug, Error)]
pub enum DecodeError {
    #[error("null pointer passed to cora_decode_joint_state")]
    Null,
    #[error("CDR deserialize failed (malformed frame or type mismatch)")]
    Deserialize,
    #[error("decode shim threw a C++ exception")]
    Exception,
    #[error("decode returned unknown code {0}")]
    Unknown(i32),
}

/// Decode one raw CDR JointState frame (including the 4-byte encapsulation
/// header).
pub fn decode_joint_state(cdr: &[u8]) -> Result<JointStateSample, DecodeError> {
    let mut out: Option<JointStateSample> = None;
    // SAFETY: `cdr` is a valid slice; the shim reads only `len` bytes and fires
    // `trampoline` synchronously with `&mut out` as the user pointer. Neither
    // pointer is retained past the call.
    let rc = unsafe {
        ffi::cora_decode_joint_state(
            cdr.as_ptr(),
            cdr.len(),
            Some(trampoline),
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

#[allow(clippy::too_many_arguments)]
extern "C" fn trampoline(
    ts_us: u64,
    names: *const *const c_char,
    n_names: usize,
    positions: *const f64,
    n_positions: usize,
    velocities: *const f64,
    n_velocities: usize,
    efforts: *const f64,
    n_efforts: usize,
    user: *mut c_void,
) {
    if user.is_null() {
        return;
    }
    let out = unsafe { &mut *(user as *mut Option<JointStateSample>) };

    let mut owned_names = Vec::with_capacity(n_names);
    if !names.is_null() {
        for i in 0..n_names {
            let p = unsafe { *names.add(i) };
            if p.is_null() {
                owned_names.push(String::new());
            } else {
                owned_names.push(unsafe { CStr::from_ptr(p) }.to_string_lossy().into_owned());
            }
        }
    }

    *out = Some(JointStateSample {
        ts_us,
        names: owned_names,
        positions: slice_to_vec(positions, n_positions),
        velocities: slice_to_vec(velocities, n_velocities),
        efforts: slice_to_vec(efforts, n_efforts),
    });
}

fn slice_to_vec(ptr: *const f64, n: usize) -> Vec<f64> {
    if ptr.is_null() || n == 0 {
        Vec::new()
    } else {
        unsafe { slice::from_raw_parts(ptr, n) }.to_vec()
    }
}
