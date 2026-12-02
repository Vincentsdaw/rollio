//! Standalone Imu CDR decode over the local C++ shim.
//!
//! The imu-cora device no longer creates a DDS participant. It receives raw
//! CDR bytes relayed by `rollio-cora-bridge` over iceoryx2 and decodes each
//! frame here via [`decode_imu`], which calls the generated
//! `ImuPubSubType::deserialize` with no participant.

// `orientation` is decoded but unused in phase 1 (only accel+gyro are
// published); kept on the struct so future orientation consumers need no
// shim change.
#![allow(dead_code)]

use thiserror::Error;

use crate::ffi;

/// One decoded Imu sample. Owned; no shim borrows survive the call.
#[derive(Debug, Clone)]
pub struct ImuSample {
    /// Message header stamp (µs since epoch), or 0 when the publisher left it
    /// unset — the caller then falls back to the relay header timestamp.
    pub ts_us: u64,
    pub accel: [f64; 3],
    pub gyro: [f64; 3],
    /// Quaternion `[x, y, z, w]`.
    pub orientation: [f64; 4],
}

#[derive(Debug, Error)]
pub enum DecodeError {
    #[error("null pointer passed to cora_decode_imu")]
    Null,
    #[error("CDR deserialize failed (malformed frame or type mismatch)")]
    Deserialize,
    #[error("decode shim threw a C++ exception")]
    Exception,
    #[error("decode returned unknown code {0}")]
    Unknown(i32),
}

/// Decode one raw CDR Imu frame (including the 4-byte encapsulation header).
pub fn decode_imu(cdr: &[u8]) -> Result<ImuSample, DecodeError> {
    let mut out = ffi::cora_imu_sample_t {
        ts_us: 0,
        accel: [0.0; 3],
        gyro: [0.0; 3],
        orientation: [0.0; 4],
    };
    // SAFETY: `cdr` is a valid slice; the shim only reads `len` bytes and writes
    // `out`. It does not retain either pointer past the call.
    let rc = unsafe { ffi::cora_decode_imu(cdr.as_ptr(), cdr.len(), &mut out) };
    match rc {
        rc if rc == ffi::CORA_DECODE_OK as i32 => Ok(ImuSample {
            ts_us: out.ts_us,
            accel: out.accel,
            gyro: out.gyro,
            orientation: out.orientation,
        }),
        rc if rc == ffi::CORA_DECODE_ERR_NULL => Err(DecodeError::Null),
        rc if rc == ffi::CORA_DECODE_ERR_DESERIALIZE => Err(DecodeError::Deserialize),
        rc if rc == ffi::CORA_DECODE_ERR_EXCEPTION => Err(DecodeError::Exception),
        other => Err(DecodeError::Unknown(other)),
    }
}
