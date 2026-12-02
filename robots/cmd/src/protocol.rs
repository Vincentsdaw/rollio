use serde::Deserialize;

pub const KIND_CAMERA_FRAME: u8 = 0x03;
pub const KIND_ROBOT_STATE: u8 = 0x04;
pub const KIND_TYPED_STATE: u8 = 0x05;
pub const KIND_SENSOR_FRAME: u8 = 0x06;

pub const TYPED_STATE_SCALAR: u8 = 0x01;
pub const TYPED_STATE_VECTOR: u8 = 0x02;
pub const TYPED_STATE_PARALLEL_VECTOR: u8 = 0x03;
pub const TYPED_STATE_POSE: u8 = 0x04;
pub const TYPED_STATE_FIXED_STRING64: u8 = 0x05;
pub const TYPED_STATE_BITSET1024: u8 = 0x06;

// State-kind byte codes (binary wire format).
pub const STATE_JOINT_POSITION: u8 = 0x01;
pub const STATE_JOINT_VELOCITY: u8 = 0x02;
pub const STATE_JOINT_EFFORT: u8 = 0x03;
pub const STATE_EE_POSE: u8 = 0x04;
pub const STATE_EE_TWIST: u8 = 0x05;
pub const STATE_EE_WRENCH: u8 = 0x06;
pub const STATE_PARALLEL_POSITION: u8 = 0x07;
pub const STATE_PARALLEL_VELOCITY: u8 = 0x08;
pub const STATE_PARALLEL_EFFORT: u8 = 0x09;

pub fn state_kind_code(kind: &str) -> Option<u8> {
    Some(match kind {
        "joint_position" => STATE_JOINT_POSITION,
        "joint_velocity" => STATE_JOINT_VELOCITY,
        "joint_effort" => STATE_JOINT_EFFORT,
        "end_effector_pose" => STATE_EE_POSE,
        "end_effector_twist" => STATE_EE_TWIST,
        "end_effector_wrench" => STATE_EE_WRENCH,
        "parallel_position" => STATE_PARALLEL_POSITION,
        "parallel_velocity" => STATE_PARALLEL_VELOCITY,
        "parallel_effort" => STATE_PARALLEL_EFFORT,
        _ => return None,
    })
}

/// Encode a camera frame: kind(1) | name_len(2) | name | pixel_format(1) |
/// flags(1) | width(4) | height(4) | obs_ts_us(8) | server_recv_ts_us(8) |
/// payload_len(4) | payload
///
/// `flags` bit 0 is set when the packet is a keyframe (carries SPS+PPS for H.264).
#[allow(clippy::too_many_arguments)]
pub fn encode_camera_frame(
    name: &str,
    pixel_format: u8,
    flags: u8,
    width: u32,
    height: u32,
    obs_ts_us: u64,
    server_recv_ts_us: u64,
    payload: &[u8],
) -> Vec<u8> {
    let name_bytes = name.as_bytes();
    let mut buf =
        Vec::with_capacity(1 + 2 + name_bytes.len() + 1 + 1 + 4 + 4 + 8 + 8 + 4 + payload.len());
    buf.push(KIND_CAMERA_FRAME);
    buf.extend_from_slice(&(name_bytes.len() as u16).to_le_bytes());
    buf.extend_from_slice(name_bytes);
    buf.push(pixel_format);
    buf.push(flags);
    buf.extend_from_slice(&width.to_le_bytes());
    buf.extend_from_slice(&height.to_le_bytes());
    buf.extend_from_slice(&obs_ts_us.to_le_bytes());
    buf.extend_from_slice(&server_recv_ts_us.to_le_bytes());
    buf.extend_from_slice(&(payload.len() as u32).to_le_bytes());
    buf.extend_from_slice(payload);
    buf
}

pub const CAMERA_FLAG_KEYFRAME: u8 = 1 << 0;

/// Encode a robot state: kind(1) | name_len(2) | name | state_kind(1) |
/// obs_ts_us(8) | server_recv_ts_us(8) | len(4) | values(f64 × len)
pub fn encode_robot_state(
    name: &str,
    state_kind_code: u8,
    obs_ts_us: u64,
    server_recv_ts_us: u64,
    values: &[f64],
) -> Vec<u8> {
    let name_bytes = name.as_bytes();
    let mut buf = Vec::with_capacity(1 + 2 + name_bytes.len() + 1 + 8 + 8 + 4 + values.len() * 8);
    buf.push(KIND_ROBOT_STATE);
    buf.extend_from_slice(&(name_bytes.len() as u16).to_le_bytes());
    buf.extend_from_slice(name_bytes);
    buf.push(state_kind_code);
    buf.extend_from_slice(&obs_ts_us.to_le_bytes());
    buf.extend_from_slice(&server_recv_ts_us.to_le_bytes());
    buf.extend_from_slice(&(values.len() as u32).to_le_bytes());
    for v in values {
        buf.extend_from_slice(&v.to_le_bytes());
    }
    buf
}

/// Encode a sensor frame while preserving its tensor contract:
/// kind(1) | name_len(2) | name | sensor_kind(4) | dtype(1) | ndim(1) |
/// reserved(2) | obs_ts_us(8) | server_recv_ts_us(8) | sample_index(8) |
/// shape(6x u32) | payload_len(4) | payload.
#[allow(clippy::too_many_arguments)]
pub fn encode_sensor_frame(
    name: &str,
    sensor_kind: u32,
    dtype: u8,
    ndim: u8,
    shape: &[u32; rollio_types::messages::SENSOR_FRAME_MAX_DIMS],
    obs_ts_us: u64,
    server_recv_ts_us: u64,
    sample_index: u64,
    payload: &[u8],
) -> Vec<u8> {
    let name_bytes = name.as_bytes();
    let mut buf = Vec::with_capacity(
        1 + 2 + name_bytes.len() + 4 + 1 + 1 + 2 + 8 + 8 + 8 + shape.len() * 4 + 4 + payload.len(),
    );
    buf.push(KIND_SENSOR_FRAME);
    buf.extend_from_slice(&(name_bytes.len() as u16).to_le_bytes());
    buf.extend_from_slice(name_bytes);
    buf.extend_from_slice(&sensor_kind.to_le_bytes());
    buf.push(dtype);
    buf.push(ndim);
    buf.extend_from_slice(&[0; 2]);
    buf.extend_from_slice(&obs_ts_us.to_le_bytes());
    buf.extend_from_slice(&server_recv_ts_us.to_le_bytes());
    buf.extend_from_slice(&sample_index.to_le_bytes());
    for dim in shape {
        buf.extend_from_slice(&dim.to_le_bytes());
    }
    buf.extend_from_slice(&(payload.len() as u32).to_le_bytes());
    buf.extend_from_slice(payload);
    buf
}

/// Encode a generic numeric state observation:
/// kind(1) | name_len(2) | name | payload_type(1) | obs_ts_us(8) |
/// server_recv_ts_us(8) | field_count(2) | fields(name_len+name)* |
/// len(4) | values(f64 x len).
pub fn encode_typed_state(
    name: &str,
    payload_type: u8,
    obs_ts_us: u64,
    server_recv_ts_us: u64,
    fields: &[String],
    values: &[f64],
) -> Vec<u8> {
    let name_bytes = name.as_bytes();
    let fields_len: usize = fields.iter().map(|f| 2 + f.len()).sum();
    let mut buf = Vec::with_capacity(
        1 + 2 + name_bytes.len() + 1 + 8 + 8 + 2 + fields_len + 4 + values.len() * 8,
    );
    buf.push(KIND_TYPED_STATE);
    buf.extend_from_slice(&(name_bytes.len() as u16).to_le_bytes());
    buf.extend_from_slice(name_bytes);
    buf.push(payload_type);
    buf.extend_from_slice(&obs_ts_us.to_le_bytes());
    buf.extend_from_slice(&server_recv_ts_us.to_le_bytes());
    buf.extend_from_slice(&(fields.len() as u16).to_le_bytes());
    for field in fields {
        let field_bytes = field.as_bytes();
        buf.extend_from_slice(&(field_bytes.len() as u16).to_le_bytes());
        buf.extend_from_slice(field_bytes);
    }
    buf.extend_from_slice(&(values.len() as u32).to_le_bytes());
    for value in values {
        buf.extend_from_slice(&value.to_le_bytes());
    }
    buf
}

fn encode_typed_state_prefix(
    name: &str,
    payload_type: u8,
    obs_ts_us: u64,
    server_recv_ts_us: u64,
    extra_capacity: usize,
) -> Vec<u8> {
    let name_bytes = name.as_bytes();
    let mut buf = Vec::with_capacity(1 + 2 + name_bytes.len() + 1 + 8 + 8 + extra_capacity);
    buf.push(KIND_TYPED_STATE);
    buf.extend_from_slice(&(name_bytes.len() as u16).to_le_bytes());
    buf.extend_from_slice(name_bytes);
    buf.push(payload_type);
    buf.extend_from_slice(&obs_ts_us.to_le_bytes());
    buf.extend_from_slice(&server_recv_ts_us.to_le_bytes());
    buf
}

/// Encode a generic string state observation:
/// kind(1) | name_len(2) | name | payload_type(1) | obs_ts_us(8) |
/// server_recv_ts_us(8) | value_len(2) | utf8_value.
pub fn encode_typed_string_state(
    name: &str,
    payload_type: u8,
    obs_ts_us: u64,
    server_recv_ts_us: u64,
    value: &str,
) -> Vec<u8> {
    let value_bytes = value.as_bytes();
    let value_len = value_bytes.len().min(u16::MAX as usize);
    let mut buf = encode_typed_state_prefix(
        name,
        payload_type,
        obs_ts_us,
        server_recv_ts_us,
        2 + value_len,
    );
    buf.extend_from_slice(&(value_len as u16).to_le_bytes());
    buf.extend_from_slice(&value_bytes[..value_len]);
    buf
}

/// Encode a generic packed boolean state observation:
/// kind(1) | name_len(2) | name | payload_type(1) | obs_ts_us(8) |
/// server_recv_ts_us(8) | ok(1) | start_address(2) | count(2) |
/// byte_len(2) | bits(byte_len).
#[allow(clippy::too_many_arguments)]
pub fn encode_typed_bitset_state(
    name: &str,
    payload_type: u8,
    obs_ts_us: u64,
    server_recv_ts_us: u64,
    ok: bool,
    start_address: u16,
    count: u16,
    bits: &[u8],
) -> Vec<u8> {
    let byte_len = bits.len().min(u16::MAX as usize);
    let mut buf = encode_typed_state_prefix(
        name,
        payload_type,
        obs_ts_us,
        server_recv_ts_us,
        1 + 2 + 2 + 2 + byte_len,
    );
    buf.push(u8::from(ok));
    buf.extend_from_slice(&start_address.to_le_bytes());
    buf.extend_from_slice(&count.to_le_bytes());
    buf.extend_from_slice(&(byte_len as u16).to_le_bytes());
    buf.extend_from_slice(&bits[..byte_len]);
    buf
}

/// Inbound action message from the algorithm client.
#[derive(Debug, Clone, Deserialize)]
#[serde(tag = "type", rename_all = "snake_case")]
pub enum ClientMessage {
    Action {
        channel: String,
        state_kind: String,
        values: Vec<f64>,
        #[serde(default)]
        observation_recv_ts_us: Option<u64>,
    },
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn typed_state_frame_encodes_name_fields_and_values() {
        let bytes = encode_typed_state(
            "door",
            TYPED_STATE_VECTOR,
            11,
            22,
            &["angle_deg".into(), "lock_position".into()],
            &[45.5, 0.25],
        );

        assert_eq!(bytes[0], KIND_TYPED_STATE);
        let name_len = u16::from_le_bytes([bytes[1], bytes[2]]) as usize;
        assert_eq!(&bytes[3..3 + name_len], b"door");
        let mut offset = 3 + name_len;
        assert_eq!(bytes[offset], TYPED_STATE_VECTOR);
        offset += 1;
        assert_eq!(
            u64::from_le_bytes(bytes[offset..offset + 8].try_into().unwrap()),
            11
        );
        offset += 8;
        assert_eq!(
            u64::from_le_bytes(bytes[offset..offset + 8].try_into().unwrap()),
            22
        );
        offset += 8;
        assert_eq!(
            u16::from_le_bytes(bytes[offset..offset + 2].try_into().unwrap()),
            2
        );
    }

    #[test]
    fn sensor_frame_preserves_header_and_payload() {
        let bytes = encode_sensor_frame(
            "paxini/tactile_left",
            1,
            0,
            2,
            &[25, 6, 0, 0, 0, 0],
            11,
            22,
            33,
            &[1, 2, 3, 4],
        );

        assert_eq!(bytes[0], KIND_SENSOR_FRAME);
        let name_len = u16::from_le_bytes([bytes[1], bytes[2]]) as usize;
        assert_eq!(&bytes[3..3 + name_len], b"paxini/tactile_left");
        let mut offset = 3 + name_len;
        assert_eq!(
            u32::from_le_bytes(bytes[offset..offset + 4].try_into().unwrap()),
            1
        );
        offset += 4;
        assert_eq!(bytes[offset], 0);
        assert_eq!(bytes[offset + 1], 2);
        offset += 4;
        assert_eq!(
            u64::from_le_bytes(bytes[offset..offset + 8].try_into().unwrap()),
            11
        );
    }

    #[test]
    fn typed_string_state_frame_encodes_value() {
        let bytes = encode_typed_string_state(
            "door_handle_lock",
            TYPED_STATE_FIXED_STRING64,
            11,
            22,
            "lock-7",
        );

        let name_len = u16::from_le_bytes([bytes[1], bytes[2]]) as usize;
        let mut offset = 3 + name_len;
        assert_eq!(bytes[offset], TYPED_STATE_FIXED_STRING64);
        offset += 1 + 8 + 8;
        let value_len = u16::from_le_bytes(bytes[offset..offset + 2].try_into().unwrap()) as usize;
        offset += 2;
        assert_eq!(&bytes[offset..offset + value_len], b"lock-7");
    }

    #[test]
    fn typed_bitset_state_frame_encodes_status_and_bits() {
        let bytes = encode_typed_bitset_state(
            "switch",
            TYPED_STATE_BITSET1024,
            11,
            22,
            true,
            10,
            3,
            &[0b00000101],
        );

        let name_len = u16::from_le_bytes([bytes[1], bytes[2]]) as usize;
        let mut offset = 3 + name_len;
        assert_eq!(bytes[offset], TYPED_STATE_BITSET1024);
        offset += 1 + 8 + 8;
        assert_eq!(bytes[offset], 1);
        offset += 1;
        assert_eq!(
            u16::from_le_bytes(bytes[offset..offset + 2].try_into().unwrap()),
            10
        );
        offset += 2;
        assert_eq!(
            u16::from_le_bytes(bytes[offset..offset + 2].try_into().unwrap()),
            3
        );
        offset += 2;
        assert_eq!(
            u16::from_le_bytes(bytes[offset..offset + 2].try_into().unwrap()),
            1
        );
        offset += 2;
        assert_eq!(bytes[offset], 0b00000101);
    }
}
