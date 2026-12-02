//! Safe Rust wrappers over the C++ CDR decode shim (`cpp/cora_camera_decode`).
//!
//! Mirrors `sensors/metadata_cora/src/decode.rs`: each decoder hands the shim a
//! trampoline + a `*mut Option<Sample>` user pointer; the shim fires the
//! trampoline synchronously with borrowed fields which we copy into owned Rust
//! types. Nothing the shim passes is retained past the call.
//!
//! Consumed by `run.rs` (Task 9); `#![allow(dead_code)]` until then.
#![allow(dead_code)]

use std::ffi::CStr;
use std::os::raw::{c_char, c_void};
use std::slice;

mod ffi {
    #![allow(non_camel_case_types, non_upper_case_globals, dead_code)]
    include!(concat!(env!("OUT_DIR"), "/cora_camera_sys.rs"));
}

/// Failure modes of the C++ CDR decoders.
#[derive(Debug, thiserror::Error)]
pub enum DecodeError {
    #[error("null pointer passed to decoder")]
    Null,
    #[error("CDR deserialize failed")]
    Deserialize,
    #[error("C++ decoder threw")]
    Exception,
    #[error("unknown decoder rc {0}")]
    Unknown(i32),
}

/// Decoded `sensor_msgs/Image`.
#[derive(Debug, Clone)]
pub struct ImageSample {
    pub ts_us: u64,
    pub frame_id: String,
    pub height: u32,
    pub width: u32,
    pub encoding: String,
    pub is_bigendian: bool,
    pub step: u32,
    pub data: Vec<u8>,
}

/// Decoded `foxglove_msgs/CompressedVideo`. The wire message carries no
/// width/height/keyframe — keyframe is determined by the NAL scanner and dims
/// come from config.
#[derive(Debug, Clone)]
pub struct CompressedVideoSample {
    pub ts_us: u64,
    pub frame_id: String,
    pub format: String,
    pub data: Vec<u8>,
}

/// # Safety
/// `p` must be null or a valid NUL-terminated C string borrowed for the call.
unsafe fn cstr(p: *const c_char) -> String {
    if p.is_null() {
        String::new()
    } else {
        CStr::from_ptr(p).to_string_lossy().into_owned()
    }
}

fn rc_to_result<T>(rc: i32, out: Option<T>) -> Result<T, DecodeError> {
    match rc {
        x if x == ffi::CORA_DECODE_OK as i32 => out.ok_or(DecodeError::Deserialize),
        x if x == ffi::CORA_DECODE_ERR_NULL as i32 => Err(DecodeError::Null),
        x if x == ffi::CORA_DECODE_ERR_DESERIALIZE as i32 => Err(DecodeError::Deserialize),
        x if x == ffi::CORA_DECODE_ERR_EXCEPTION as i32 => Err(DecodeError::Exception),
        other => Err(DecodeError::Unknown(other)),
    }
}

#[allow(clippy::too_many_arguments)]
extern "C" fn image_trampoline(
    ts_us: u64,
    frame_id: *const c_char,
    height: u32,
    width: u32,
    encoding: *const c_char,
    is_bigendian: u8,
    step: u32,
    data: *const u8,
    data_len: usize,
    user: *mut c_void,
) {
    if user.is_null() {
        return;
    }
    // SAFETY: `user` is the `&mut Option<ImageSample>` we passed to the shim.
    let out = unsafe { &mut *(user as *mut Option<ImageSample>) };
    let data = if data.is_null() || data_len == 0 {
        Vec::new()
    } else {
        // SAFETY: shim guarantees `data[0..data_len]` valid for the call.
        unsafe { slice::from_raw_parts(data, data_len) }.to_vec()
    };
    *out = Some(ImageSample {
        ts_us,
        frame_id: unsafe { cstr(frame_id) },
        height,
        width,
        encoding: unsafe { cstr(encoding) },
        is_bigendian: is_bigendian != 0,
        step,
        data,
    });
}

/// Decode one raw CDR `sensor_msgs/Image` frame (including the 4-byte
/// encapsulation header).
pub fn decode_image(cdr: &[u8]) -> Result<ImageSample, DecodeError> {
    let mut out: Option<ImageSample> = None;
    // SAFETY: `cdr` is a valid slice; the shim reads only `len` bytes and fires
    // `image_trampoline` synchronously with `&mut out` as the user pointer.
    let rc = unsafe {
        ffi::cora_decode_image(
            cdr.as_ptr(),
            cdr.len(),
            Some(image_trampoline),
            &mut out as *mut _ as *mut c_void,
        )
    };
    rc_to_result(rc, out)
}

extern "C" fn cv_trampoline(
    ts_us: u64,
    frame_id: *const c_char,
    format: *const c_char,
    data: *const u8,
    data_len: usize,
    user: *mut c_void,
) {
    if user.is_null() {
        return;
    }
    // SAFETY: `user` is the `&mut Option<CompressedVideoSample>` we passed in.
    let out = unsafe { &mut *(user as *mut Option<CompressedVideoSample>) };
    let data = if data.is_null() || data_len == 0 {
        Vec::new()
    } else {
        // SAFETY: shim guarantees `data[0..data_len]` valid for the call.
        unsafe { slice::from_raw_parts(data, data_len) }.to_vec()
    };
    *out = Some(CompressedVideoSample {
        ts_us,
        frame_id: unsafe { cstr(frame_id) },
        format: unsafe { cstr(format) },
        data,
    });
}

/// Decode one raw CDR `foxglove_msgs/CompressedVideo` frame (including the
/// 4-byte encapsulation header).
pub fn decode_compressed_video(cdr: &[u8]) -> Result<CompressedVideoSample, DecodeError> {
    let mut out: Option<CompressedVideoSample> = None;
    // SAFETY: see `decode_image`.
    let rc = unsafe {
        ffi::cora_decode_compressed_video(
            cdr.as_ptr(),
            cdr.len(),
            Some(cv_trampoline),
            &mut out as *mut _ as *mut c_void,
        )
    };
    rc_to_result(rc, out)
}

#[cfg(test)]
mod tests {
    use super::*;

    // Bytes laid out to match `parse_cora_raw_image` in cora_types.cpp exactly:
    // encapsulation(4) | sec(i32) nanosec(u32) | frame_id(string) |
    // height(u32) width(u32) | encoding(string) | is_bigendian(u8) align(4)
    // step(u32) | data(seq<u8>). CDR strings carry a u32 length INCLUDING the
    // NUL, then the bytes incl NUL. The 4-byte encapsulation keeps
    // `b.len() % 4` equal to the CDR-relative position, so alignment padding
    // computed on `b` matches the parser's `align(4)`.
    fn synthetic_image_cdr() -> Vec<u8> {
        let mut b = vec![0x00, 0x01, 0x00, 0x00]; // CDR_LE encapsulation
        b.extend_from_slice(&1i32.to_le_bytes()); // stamp.sec = 1
        b.extend_from_slice(&0u32.to_le_bytes()); // stamp.nanosec = 0
        b.extend_from_slice(&4u32.to_le_bytes()); // frame_id len incl NUL
        b.extend_from_slice(b"cam\0");
        b.extend_from_slice(&2u32.to_le_bytes()); // height
        b.extend_from_slice(&2u32.to_le_bytes()); // width
        b.extend_from_slice(&5u32.to_le_bytes()); // encoding len incl NUL
        b.extend_from_slice(b"nv12\0");
        b.push(0); // is_bigendian
        while b.len() % 4 != 0 {
            b.push(0); // align(4) before step
        }
        b.extend_from_slice(&2u32.to_le_bytes()); // step
        b.extend_from_slice(&6u32.to_le_bytes()); // data seq len
        b.extend_from_slice(&[10, 20, 30, 40, 128, 128]);
        b
    }

    #[test]
    fn decodes_synthetic_image() {
        let s = decode_image(&synthetic_image_cdr()).expect("decode ok");
        assert_eq!(s.width, 2);
        assert_eq!(s.height, 2);
        assert_eq!(s.encoding, "nv12");
        assert_eq!(s.step, 2);
        assert_eq!(s.data, vec![10, 20, 30, 40, 128, 128]);
        assert_eq!(s.frame_id, "cam");
        assert_eq!(s.ts_us, 1_000_000);
        assert!(!s.is_bigendian);
    }

    #[test]
    fn rejects_short_input() {
        assert!(matches!(
            decode_image(&[0, 1]),
            Err(DecodeError::Deserialize)
        ));
    }
}
