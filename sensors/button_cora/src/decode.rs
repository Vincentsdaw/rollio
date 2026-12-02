//! Standalone `std_msgs/Bool` CDR decode — pure Rust, no DDS participant and no
//! C++ shim. Bool is a fixed 4-byte CDR encapsulation header followed by one
//! data byte, so there is no variable-length field to mis-parse (contrast
//! imu/tactile/gripper which deserialize via the generated PubSubType). The
//! message carries no timestamp; callers use the relay frame `ts_us`.

use thiserror::Error;

#[derive(Debug, Error, PartialEq, Eq)]
pub enum DecodeError {
    #[error("Bool CDR frame too short: {0} bytes (need >= 5)")]
    TooShort(usize),
}

/// Decode one raw-CDR `std_msgs/Bool` frame (including the 4-byte encapsulation
/// header). Returns the boolean `data` field. Endianness is irrelevant for a
/// single byte, so only the length is validated.
pub fn decode_bool(cdr: &[u8]) -> Result<bool, DecodeError> {
    // 4-byte encapsulation header + 1 data byte.
    if cdr.len() < 5 {
        return Err(DecodeError::TooShort(cdr.len()));
    }
    Ok(cdr[4] != 0)
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn decodes_true_and_false_after_encapsulation_header() {
        // CDR_LE header, data = 1
        assert_eq!(decode_bool(&[0x00, 0x01, 0x00, 0x00, 0x01]), Ok(true));
        // data = 0
        assert_eq!(decode_bool(&[0x00, 0x01, 0x00, 0x00, 0x00]), Ok(false));
        // any non-zero data byte is true
        assert_eq!(decode_bool(&[0x00, 0x01, 0x00, 0x00, 0xFF]), Ok(true));
    }

    #[test]
    fn rejects_short_frames() {
        assert_eq!(
            decode_bool(&[0x00, 0x01, 0x00, 0x00]),
            Err(DecodeError::TooShort(4))
        );
        assert_eq!(decode_bool(&[]), Err(DecodeError::TooShort(0)));
    }
}
