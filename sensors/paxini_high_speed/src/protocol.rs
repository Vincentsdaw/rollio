//! PaXini GEN3 high-speed communication-board protocol and S1610 decoding.
//!
//! Output rows stay in the vendor sensor-local frame as
//! `[x, y, z, fx, fy, fz]`: position is in millimetres and force in newtons.

use thiserror::Error;

pub const REQUEST_HEAD: [u8; 2] = [0x55, 0xAA];
pub const RESPONSE_HEAD: [u8; 2] = [0xAA, 0x55];
pub const SERIAL_BAUD_RATE: u32 = 921_600;
pub const FUNC_READ: u8 = 0x03;
pub const FUNC_WRITE: u8 = 0x10;
pub const FUNC_CALIBRATE: u8 = 0x17;
pub const VERSION_REGISTER: u16 = 0x0000;
pub const VERSION_BYTES: u16 = 15;
pub const CONNECTED_MODULES_REGISTER: u16 = 0x0010;
pub const CONNECTED_MODULES_BYTES: u16 = 4;
pub const AUTO_RETURN_REGISTER: u16 = 0x0017;
pub const CALIBRATION_REGISTER: u16 = 0x0002;
pub const MAX_MODULE_ID: u8 = 27;
pub const S1610_POINT_COUNT: usize = 25;
pub const S1610_POINT_BYTES: usize = 3;
pub const S1610_DATA_BYTES: usize = S1610_POINT_COUNT * S1610_POINT_BYTES;
pub const S1610_PAYLOAD_BYTES: usize = S1610_POINT_COUNT * 6 * 4;

/// S1610 point coordinates from the PaXini vendor table, in point order.
/// No rotation, translation, mirroring, or unit conversion is applied.
#[allow(clippy::excessive_precision)]
pub const S1610_COORDINATES_MM: [[f32; 3]; S1610_POINT_COUNT] = [
    [-4.47460887, 0.75830123, 3.55238929],
    [-4.4746079, 4.27915026, 3.55239087],
    [-4.47460648, 7.7999996, 3.55239318],
    [-4.47460505, 11.32084894, 3.55239549],
    [-4.47460359, 14.84169824, 3.55239788],
    [-2.535635, 1.40591643, 5.06517231],
    [-2.53561768, 14.19409739, 5.06517876],
    [-2.49934586, 4.27915015, 5.07853251],
    [-2.49934338, 11.32084844, 5.07853342],
    [-2.49933351, 7.79999934, 5.07853701],
    [0.00000198, 14.00005624, 5.50000006],
    [0.00000198, 11.32084804, 5.50000006],
    [0.00000199, 7.79999907, 5.50000006],
    [0.00000199, 4.27915006, 5.50000006],
    [0.000002, 1.59994376, 5.50000006],
    [2.49933351, 7.79999934, 5.07853701],
    [2.49934338, 11.32084844, 5.07853342],
    [2.49934586, 4.27915015, 5.07853251],
    [2.53561768, 14.19409739, 5.06517876],
    [2.535635, 1.40591643, 5.06517231],
    [4.47460359, 14.84169824, 3.55239788],
    [4.47460505, 11.32084894, 3.55239549],
    [4.47460648, 7.7999996, 3.55239318],
    [4.4746079, 4.27915026, 3.55239087],
    [4.47460887, 0.75830123, 3.55238929],
];

#[derive(Debug, Error, PartialEq, Eq)]
pub enum ProtocolError {
    #[error("response header AA 55 not found")]
    MissingHeader,
    #[error("response is too short: {0} bytes")]
    TooShort(usize),
    #[error(
        "response payload is truncated: declared {declared} bytes, got frame length {frame_len}"
    )]
    Truncated { declared: usize, frame_len: usize },
    #[error("response frame length mismatch: declared {declared} bytes, frame length {frame_len}")]
    LengthMismatch { declared: usize, frame_len: usize },
    #[error("response LRC mismatch")]
    LrcMismatch,
    #[error("board returned protocol error function 0x{0:02X}")]
    DeviceError(u8),
    #[error("unexpected response function 0x{actual:02X}, expected 0x{expected:02X}")]
    UnexpectedFunction { expected: u8, actual: u8 },
    #[error("unexpected response register 0x{actual:04X}, expected 0x{expected:04X}")]
    UnexpectedRegister { expected: u16, actual: u16 },
    #[error("module index must be in 0..={MAX_MODULE_ID}, got {0}")]
    InvalidModuleId(u8),
    #[error("register read length must be in 1..=512, got {0}")]
    InvalidReadLength(u16),
    #[error("register write length must be in 1..=10, got {0}")]
    InvalidWriteLength(usize),
    #[error("sensor data must contain exactly {expected} bytes, got {actual}")]
    InvalidDataLength { expected: usize, actual: usize },
}

#[derive(Debug, Clone, PartialEq, Eq)]
pub struct RegisterResponse {
    pub function: u8,
    pub register: u16,
    pub data: Vec<u8>,
}

pub fn calculate_lrc(data: &[u8]) -> u8 {
    (0u8).wrapping_sub(data.iter().fold(0u8, |sum, byte| sum.wrapping_add(*byte)))
}

pub fn build_read_register(register: u16, length: u16) -> Result<Vec<u8>, ProtocolError> {
    if !(1..=512).contains(&length) {
        return Err(ProtocolError::InvalidReadLength(length));
    }
    build_request(FUNC_READ, register, length, &[])
}

pub fn build_write_register(register: u16, data: &[u8]) -> Result<Vec<u8>, ProtocolError> {
    if !(1..=10).contains(&data.len()) {
        return Err(ProtocolError::InvalidWriteLength(data.len()));
    }
    build_request(FUNC_WRITE, register, data.len() as u16, data)
}

/// Build the vendor high-speed-board no-load calibration command.
pub fn build_calibration_request() -> Result<Vec<u8>, ProtocolError> {
    build_request(FUNC_CALIBRATE, CALIBRATION_REGISTER, 1, &[1])
}

fn build_request(
    function: u8,
    register: u16,
    length: u16,
    data: &[u8],
) -> Result<Vec<u8>, ProtocolError> {
    let mut frame = Vec::with_capacity(9 + data.len());
    frame.extend_from_slice(&REQUEST_HEAD);
    frame.push(0);
    frame.push(function);
    frame.extend_from_slice(&register.to_le_bytes());
    frame.extend_from_slice(&length.to_le_bytes());
    frame.extend_from_slice(data);
    frame.push(calculate_lrc(&frame));
    Ok(frame)
}

pub fn response_frame_bounds(buffer: &[u8]) -> Option<(usize, usize)> {
    let start = buffer
        .windows(RESPONSE_HEAD.len())
        .position(|window| window == RESPONSE_HEAD)?;
    if buffer.len() < start + 8 {
        return None;
    }
    let data_length = u16::from_le_bytes([buffer[start + 6], buffer[start + 7]]) as usize;
    Some((start, 9 + data_length))
}

pub fn parse_response(raw: &[u8]) -> Result<RegisterResponse, ProtocolError> {
    let start = raw
        .windows(RESPONSE_HEAD.len())
        .position(|window| window == RESPONSE_HEAD)
        .ok_or(ProtocolError::MissingHeader)?;
    if raw.len() < start + 8 {
        return Err(ProtocolError::TooShort(raw.len().saturating_sub(start)));
    }
    let declared = u16::from_le_bytes([raw[start + 6], raw[start + 7]]) as usize;
    let expected_len = 9 + declared;
    if raw.len() < start + expected_len {
        return Err(ProtocolError::Truncated {
            declared,
            frame_len: raw.len().saturating_sub(start),
        });
    }
    let frame = &raw[start..start + expected_len];
    if frame.len() != expected_len {
        return Err(ProtocolError::LengthMismatch {
            declared,
            frame_len: frame.len(),
        });
    }
    if calculate_lrc(&frame[..frame.len() - 1]) != frame[frame.len() - 1] {
        return Err(ProtocolError::LrcMismatch);
    }
    let function = frame[3];
    if function & 0x80 != 0 {
        return Err(ProtocolError::DeviceError(function & 0x7F));
    }
    Ok(RegisterResponse {
        function,
        register: u16::from_le_bytes([frame[4], frame[5]]),
        data: frame[8..8 + declared].to_vec(),
    })
}

pub fn ensure_response(
    response: RegisterResponse,
    function: u8,
    register: u16,
) -> Result<RegisterResponse, ProtocolError> {
    if response.function != function {
        return Err(ProtocolError::UnexpectedFunction {
            expected: function,
            actual: response.function,
        });
    }
    if response.register != register {
        return Err(ProtocolError::UnexpectedRegister {
            expected: register,
            actual: response.register,
        });
    }
    Ok(response)
}

pub fn connected_modules(bitmap: &[u8]) -> Vec<u8> {
    bitmap
        .iter()
        .take(CONNECTED_MODULES_BYTES as usize)
        .enumerate()
        .flat_map(|(byte_index, byte)| {
            (0..8).filter_map(move |bit| {
                let module = (byte_index * 8 + bit) as u8;
                (module <= MAX_MODULE_ID && byte & (1 << bit) != 0).then_some(module)
            })
        })
        .collect()
}

pub fn point_count_register(module_id: u8) -> Result<u16, ProtocolError> {
    validate_module(module_id)?;
    if module_id < 20 {
        Ok(0x0030 + u16::from(module_id) * 2)
    } else {
        Ok(0x0066 + u16::from(module_id - 20) * 2)
    }
}

pub fn distribution_register(module_id: u8) -> Result<u16, ProtocolError> {
    validate_module(module_id)?;
    if module_id < 20 {
        Ok(0x1000 + u16::from(module_id) * 0x0200)
    } else {
        Ok(0x3800 + u16::from(module_id - 20) * 0x0100)
    }
}

fn validate_module(module_id: u8) -> Result<(), ProtocolError> {
    if module_id > MAX_MODULE_ID {
        return Err(ProtocolError::InvalidModuleId(module_id));
    }
    Ok(())
}

pub fn extract_s1610_data(data: Vec<u8>) -> Result<[u8; S1610_DATA_BYTES], ProtocolError> {
    let actual = data.len();
    data.try_into()
        .map_err(|_| ProtocolError::InvalidDataLength {
            expected: S1610_DATA_BYTES,
            actual,
        })
}

/// Fx/Fy are signed int8, Fz is unsigned u8, all scaled by 0.1 N.
pub fn decode_s1610_points(data: &[u8; S1610_DATA_BYTES]) -> [[f32; 6]; S1610_POINT_COUNT] {
    let mut points = [[0.0; 6]; S1610_POINT_COUNT];
    for (index, chunk) in data.chunks_exact(3).enumerate() {
        points[index][..3].copy_from_slice(&S1610_COORDINATES_MM[index]);
        points[index][3] = i8::from_ne_bytes([chunk[0]]) as f32 * 0.1;
        points[index][4] = i8::from_ne_bytes([chunk[1]]) as f32 * 0.1;
        points[index][5] = chunk[2] as f32 * 0.1;
    }
    points
}

pub fn encode_points(points: &[[f32; 6]; S1610_POINT_COUNT]) -> [u8; S1610_PAYLOAD_BYTES] {
    let mut payload = [0u8; S1610_PAYLOAD_BYTES];
    for (index, point) in points.iter().enumerate() {
        for (slot, value) in point.iter().enumerate() {
            let offset = (index * 6 + slot) * 4;
            payload[offset..offset + 4].copy_from_slice(&value.to_le_bytes());
        }
    }
    payload
}

#[cfg(test)]
mod tests {
    use super::*;

    fn make_response(function: u8, register: u16, payload: &[u8]) -> Vec<u8> {
        let mut frame = RESPONSE_HEAD.to_vec();
        frame.push(0);
        frame.push(function);
        frame.extend_from_slice(&register.to_le_bytes());
        frame.extend_from_slice(&(payload.len() as u16).to_le_bytes());
        frame.extend_from_slice(payload);
        frame.push(calculate_lrc(&frame));
        frame
    }

    #[test]
    fn requests_match_vendor_examples() {
        assert_eq!(
            build_read_register(VERSION_REGISTER, VERSION_BYTES).unwrap(),
            bytes("55 AA 00 03 00 00 0F 00 EF")
        );
        assert_eq!(
            build_read_register(CONNECTED_MODULES_REGISTER, CONNECTED_MODULES_BYTES).unwrap(),
            bytes("55 AA 00 03 10 00 04 00 EA")
        );
        assert_eq!(
            build_write_register(AUTO_RETURN_REGISTER, &[0]).unwrap(),
            bytes("55 AA 00 10 17 00 01 00 00 D9")
        );
        assert_eq!(
            build_calibration_request().unwrap(),
            bytes("55 AA 00 17 02 00 01 00 01 E6")
        );
    }

    #[test]
    fn accepts_vendor_calibration_response() {
        let frame = make_response(FUNC_CALIBRATE, CALIBRATION_REGISTER, &[0]);
        let response = parse_response(&frame).unwrap();
        let response = ensure_response(response, FUNC_CALIBRATE, CALIBRATION_REGISTER).unwrap();
        assert_eq!(response.data, [0]);
    }

    #[test]
    fn parses_response_and_rejects_bad_lrc() {
        let frame = make_response(FUNC_READ, VERSION_REGISTER, b"V1.0.6");
        let response = parse_response(&frame).unwrap();
        assert_eq!(response.data, b"V1.0.6");
        let mut bad = frame;
        *bad.last_mut().unwrap() ^= 1;
        assert_eq!(parse_response(&bad), Err(ProtocolError::LrcMismatch));
    }

    #[test]
    fn decodes_current_connection_bitmap_and_register_map() {
        assert_eq!(connected_modules(&[0x20, 0x02, 0, 0]), vec![5, 9]);
        assert_eq!(point_count_register(5).unwrap(), 0x003A);
        assert_eq!(distribution_register(5).unwrap(), 0x1A00);
        assert_eq!(point_count_register(9).unwrap(), 0x0042);
        assert_eq!(distribution_register(9).unwrap(), 0x2200);
        assert_eq!(point_count_register(20).unwrap(), 0x0066);
        assert_eq!(distribution_register(20).unwrap(), 0x3800);
    }

    #[test]
    fn decodes_s1610_force_triplets() {
        let mut data = [0u8; S1610_DATA_BYTES];
        data[..3].copy_from_slice(&[0xFF, 0x02, 0x0A]);
        let points = decode_s1610_points(&data);
        assert!((points[0][3] + 0.1).abs() < f32::EPSILON);
        assert!((points[0][4] - 0.2).abs() < f32::EPSILON);
        assert!((points[0][5] - 1.0).abs() < f32::EPSILON);
        assert_eq!(points[24][..3], S1610_COORDINATES_MM[24]);
    }

    fn bytes(text: &str) -> Vec<u8> {
        text.split_whitespace()
            .map(|byte| u8::from_str_radix(byte, 16).unwrap())
            .collect()
    }
}
