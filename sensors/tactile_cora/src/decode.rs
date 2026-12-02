//! Standalone PointCloud2 CDR decode over the local C++ shim.
//!
//! The tactile-cora device no longer creates a DDS participant. It receives raw
//! CDR bytes relayed by `rollio-cora-bridge` over iceoryx2 and decodes each
//! frame here via [`decode_point_cloud2`], which calls the generated
//! `PointCloud2PubSubType::deserialize` with no participant.

#![allow(dead_code)]

use std::ffi::{c_void, CStr};
use std::slice;

use thiserror::Error;

use crate::ffi;

#[derive(Debug, Clone)]
pub struct PointField {
    pub name: String,
    pub offset: u32,
    /// `sensor_msgs::msg::PointField` datatype: INT8=1, UINT8=2, INT16=3,
    /// UINT16=4, INT32=5, UINT32=6, FLOAT32=7, FLOAT64=8.
    pub datatype: u8,
    pub count: u32,
}

#[derive(Debug, Clone)]
pub struct PointCloud2Sample {
    /// Message header stamp (µs since epoch), or 0 when unset — the caller then
    /// falls back to the relay header timestamp.
    pub ts_us: u64,
    pub width: u32,
    pub height: u32,
    pub point_step: u32,
    pub row_step: u32,
    pub fields: Vec<PointField>,
    pub data: Vec<u8>,
    pub is_bigendian: bool,
    pub is_dense: bool,
}

#[derive(Debug, Error)]
pub enum DecodeError {
    #[error("null pointer passed to cora_decode_point_cloud2")]
    Null,
    #[error("CDR deserialize failed (malformed frame or type mismatch)")]
    Deserialize,
    #[error("decode shim threw a C++ exception")]
    Exception,
    #[error("decode returned unknown code {0}")]
    Unknown(i32),
}

/// Decode one raw CDR PointCloud2 frame (including the 4-byte encapsulation
/// header).
pub fn decode_point_cloud2(cdr: &[u8]) -> Result<PointCloud2Sample, DecodeError> {
    let mut out: Option<PointCloud2Sample> = None;
    // SAFETY: `cdr` is a valid slice; the shim reads only `len` bytes and fires
    // `trampoline` synchronously with `&mut out` as the user pointer. Neither
    // pointer is retained past the call.
    let rc = unsafe {
        ffi::cora_decode_point_cloud2(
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

extern "C" fn trampoline(
    ts_us: u64,
    width: u32,
    height: u32,
    point_step: u32,
    row_step: u32,
    fields: *const ffi::cora_point_field_t,
    n_fields: usize,
    data: *const u8,
    len: usize,
    is_bigendian: u8,
    is_dense: u8,
    user: *mut c_void,
) {
    if user.is_null() {
        return;
    }
    let out = unsafe { &mut *(user as *mut Option<PointCloud2Sample>) };

    let mut owned_fields = Vec::with_capacity(n_fields);
    if !fields.is_null() && n_fields > 0 {
        let raw_fields = unsafe { slice::from_raw_parts(fields, n_fields) };
        for f in raw_fields {
            let name = if f.name.is_null() {
                String::new()
            } else {
                unsafe { CStr::from_ptr(f.name) }
                    .to_string_lossy()
                    .into_owned()
            };
            owned_fields.push(PointField {
                name,
                offset: f.offset,
                datatype: f.datatype,
                count: f.count,
            });
        }
    }

    let bytes = if data.is_null() || len == 0 {
        Vec::new()
    } else {
        unsafe { slice::from_raw_parts(data, len) }.to_vec()
    };

    *out = Some(PointCloud2Sample {
        ts_us,
        width,
        height,
        point_step,
        row_step,
        fields: owned_fields,
        data: bytes,
        is_bigendian: is_bigendian != 0,
        is_dense: is_dense != 0,
    });
}
