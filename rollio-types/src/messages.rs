use iceoryx2::prelude::*;
use serde::{Deserialize, Serialize};
use serde_json::Value as JsonValue;
use std::collections::BTreeMap;

pub const MAX_JOINTS: usize = 16;
pub const MAX_DOF: usize = 15;
pub const MAX_PARALLEL: usize = 2;
pub const BITSET_STATE1024_BITS: usize = 1024;
pub const BITSET_STATE1024_BYTES: usize = BITSET_STATE1024_BITS / 8;
pub const MAX_PROCESS_ID_LEN: usize = 64;
pub const MAX_METRIC_NAME_LEN: usize = 64;
pub const MAX_METRICS: usize = 32;
pub const MAX_FILE_PATH_LEN: usize = 256;
pub const MAX_EXPLANATION_LEN: usize = 256;
pub const MAX_QUEUE_NAME_LEN: usize = 64;

/// Fixed-size byte string for use in `#[repr(C)]` shared-memory types.
#[derive(Debug, Clone, Copy, ZeroCopySend)]
#[type_name("FixedString64")]
#[repr(C)]
pub struct FixedString64 {
    pub data: [u8; 64],
    pub len: u32,
}

impl FixedString64 {
    pub fn new(s: &str) -> Self {
        let bytes = s.as_bytes();
        let len = bytes.len().min(64);
        let mut data = [0u8; 64];
        data[..len].copy_from_slice(&bytes[..len]);
        Self {
            data,
            len: len as u32,
        }
    }

    pub fn as_str(&self) -> &str {
        core::str::from_utf8(&self.data[..self.len as usize]).unwrap_or("")
    }
}

impl Default for FixedString64 {
    fn default() -> Self {
        Self {
            data: [0u8; 64],
            len: 0,
        }
    }
}

/// Fixed-size byte string (256 bytes) for file paths and longer text.
#[derive(Debug, Clone, Copy, ZeroCopySend)]
#[type_name("FixedString256")]
#[repr(C)]
pub struct FixedString256 {
    pub data: [u8; 256],
    pub len: u32,
}

impl FixedString256 {
    pub fn new(s: &str) -> Self {
        let bytes = s.as_bytes();
        let len = bytes.len().min(256);
        let mut data = [0u8; 256];
        data[..len].copy_from_slice(&bytes[..len]);
        Self {
            data,
            len: len as u32,
        }
    }

    pub fn as_str(&self) -> &str {
        core::str::from_utf8(&self.data[..self.len as usize]).unwrap_or("")
    }
}

impl Default for FixedString256 {
    fn default() -> Self {
        Self {
            data: [0u8; 256],
            len: 0,
        }
    }
}

/// Fixed-size byte string (4096 bytes) for JSON control payloads.
#[derive(Debug, Clone, Copy, ZeroCopySend)]
#[type_name("FixedString4096")]
#[repr(C)]
pub struct FixedString4096 {
    pub data: [u8; 4096],
    pub len: u32,
}

impl FixedString4096 {
    pub const MAX_LEN: usize = 4096;

    pub fn new(s: &str) -> Self {
        let bytes = s.as_bytes();
        let len = bytes.len().min(Self::MAX_LEN);
        let mut data = [0u8; Self::MAX_LEN];
        data[..len].copy_from_slice(&bytes[..len]);
        Self {
            data,
            len: len as u32,
        }
    }

    pub fn as_str(&self) -> &str {
        core::str::from_utf8(&self.data[..self.len as usize]).unwrap_or("")
    }
}

impl Default for FixedString4096 {
    fn default() -> Self {
        Self {
            data: [0u8; FixedString4096::MAX_LEN],
            len: 0,
        }
    }
}

/// Fixed-size byte string (262144 bytes) for setup state snapshots.
///
/// Setup-state envelopes can include large discovered capability sets (for
/// example V4L2 cameras exposing many modes), so the payload needs headroom
/// well beyond typical control messages.
#[derive(Debug, Clone, Copy, ZeroCopySend)]
#[type_name("FixedString262144")]
#[repr(C)]
pub struct FixedString262144 {
    pub data: [u8; 262_144],
    pub len: u32,
}

impl FixedString262144 {
    pub const MAX_LEN: usize = 262_144;

    pub fn new(s: &str) -> Self {
        let bytes = s.as_bytes();
        let len = bytes.len().min(Self::MAX_LEN);
        let mut data = [0u8; Self::MAX_LEN];
        data[..len].copy_from_slice(&bytes[..len]);
        Self {
            data,
            len: len as u32,
        }
    }

    pub fn as_str(&self) -> &str {
        core::str::from_utf8(&self.data[..self.len as usize]).unwrap_or("")
    }
}

impl Default for FixedString262144 {
    fn default() -> Self {
        Self {
            data: [0u8; 262_144],
            len: 0,
        }
    }
}

/// JSON-encoded setup command sent from an operator UI to the controller.
#[derive(Debug, Clone, Copy, Default, ZeroCopySend)]
#[type_name("SetupCommandMessage")]
#[repr(C)]
pub struct SetupCommandMessage {
    pub payload: FixedString4096,
}

impl SetupCommandMessage {
    pub fn new(payload: &str) -> Self {
        Self {
            payload: FixedString4096::new(payload),
        }
    }

    pub fn as_str(&self) -> &str {
        self.payload.as_str()
    }
}

/// JSON-encoded setup state snapshot sent from the controller to the UI.
#[derive(Debug, Clone, Copy, Default, ZeroCopySend)]
#[type_name("SetupStateMessage")]
#[repr(C)]
pub struct SetupStateMessage {
    pub payload: FixedString262144,
}

impl SetupStateMessage {
    pub const MAX_LEN: usize = FixedString262144::MAX_LEN;

    pub fn new(payload: &str) -> Self {
        Self {
            payload: FixedString262144::new(payload),
        }
    }

    pub fn as_str(&self) -> &str {
        self.payload.as_str()
    }
}

/// Read-only coordinator snapshot. Never used to grant motion or recording permission.
#[derive(Debug, Clone, Copy, Default, ZeroCopySend)]
#[type_name("TeleopStatusMessage")]
#[repr(C)]
pub struct TeleopStatusMessage {
    pub payload: FixedString4096,
}
impl TeleopStatusMessage {
    pub fn try_new(json: &str) -> Result<Self, String> {
        Ok(Self {
            payload: fixed_payload_4096(json)?,
        })
    }
    pub fn as_str(&self) -> &str {
        self.payload.as_str()
    }
}

/// Runtime-configurable episode metadata captured at `RecordingStart`.
pub type EpisodeExtraParams = BTreeMap<String, JsonValue>;

pub const EPISODE_EXTRA_PARAMS_MAX_KEYS: usize = 32;
pub const EPISODE_EXTRA_PARAMS_MAX_KEY_LEN: usize = 64;
pub const EPISODE_EXTRA_PARAMS_MAX_STRING_VALUE_LEN: usize = 256;

/// JSON request sent over request-response services for episode extra params.
#[derive(Debug, Clone, Copy, Default, ZeroCopySend)]
#[type_name("EpisodeExtraParamsRequest")]
#[repr(C)]
pub struct EpisodeExtraParamsRequest {
    pub payload: FixedString4096,
}

impl EpisodeExtraParamsRequest {
    pub fn try_new(payload: &str) -> Result<Self, String> {
        fixed_payload_4096(payload).map(|payload| Self { payload })
    }

    pub fn as_str(&self) -> &str {
        self.payload.as_str()
    }
}

/// JSON response sent over request-response services for episode extra params.
#[derive(Debug, Clone, Copy, Default, ZeroCopySend)]
#[type_name("EpisodeExtraParamsResponse")]
#[repr(C)]
pub struct EpisodeExtraParamsResponse {
    pub payload: FixedString4096,
}

impl EpisodeExtraParamsResponse {
    pub fn try_new(payload: &str) -> Result<Self, String> {
        fixed_payload_4096(payload).map(|payload| Self { payload })
    }

    pub fn as_str(&self) -> &str {
        self.payload.as_str()
    }
}

/// Relay control op. `#[repr(u8)]` so it embeds in a `ZeroCopySend` struct.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
#[repr(u8)]
pub enum CoraRelayOp {
    Subscribe = 0,
    Unsubscribe = 1,
}

/// Empty request body for the bridge "list discovered topics" service.
#[derive(Debug, Clone, Copy, Default, ZeroCopySend)]
#[type_name("CoraListTopicsRequest")]
#[repr(C)]
pub struct CoraListTopicsRequest {
    /// Reserved; iceoryx2 needs a non-ZST payload.
    pub _reserved: u8,
}

impl CoraListTopicsRequest {
    pub fn new() -> Self {
        Self { _reserved: 0 }
    }
}

/// Bridge → device discovery snapshot, JSON array of `DiscoveredTopicDto`.
#[derive(Debug, Clone, Copy, Default, ZeroCopySend)]
#[type_name("CoraListTopicsResponse")]
#[repr(C)]
pub struct CoraListTopicsResponse {
    pub payload: FixedString262144,
}

impl CoraListTopicsResponse {
    /// Maximum JSON payload size. Callers (the bridge) must ensure the encoded
    /// discovery snapshot fits — a larger payload is silently truncated by
    /// `FixedString262144::new`, which would yield invalid JSON that
    /// `decode_discovered_topics` then rejects.
    pub const MAX_LEN: usize = FixedString262144::MAX_LEN;

    pub fn new(json: &str) -> Self {
        Self {
            payload: FixedString262144::new(json),
        }
    }

    pub fn as_str(&self) -> &str {
        self.payload.as_str()
    }
}

/// Device → bridge relay subscribe/unsubscribe (reference-counted server-side).
#[derive(Debug, Clone, Copy, Default, ZeroCopySend)]
#[type_name("CoraRelayRequest")]
#[repr(C)]
pub struct CoraRelayRequest {
    pub topic: FixedString256,
    /// 0 = subscribe, 1 = unsubscribe (see `CoraRelayOp`).
    pub op: u8,
}

impl CoraRelayRequest {
    pub fn new(ros_topic: &str, op: CoraRelayOp) -> Self {
        Self {
            topic: FixedString256::new(ros_topic),
            op: op as u8,
        }
    }

    pub fn topic_str(&self) -> &str {
        self.topic.as_str()
    }

    pub fn op(&self) -> CoraRelayOp {
        match self.op {
            1 => CoraRelayOp::Unsubscribe,
            // 0 is Subscribe (also the zero/Default value); any other byte can
            // only arise from memory corruption — treat conservatively as
            // Subscribe rather than panicking on the IPC path.
            _ => CoraRelayOp::Subscribe,
        }
    }
}

/// Bridge → device relay control result. `status` 0 = ok, negative = error.
#[derive(Debug, Clone, Copy, Default, ZeroCopySend)]
#[type_name("CoraRelayResponse")]
#[repr(C)]
pub struct CoraRelayResponse {
    pub status: i32,
}

impl CoraRelayResponse {
    pub fn ok() -> Self {
        Self { status: 0 }
    }

    pub fn err(status: i32) -> Self {
        Self { status }
    }

    pub fn is_ok(&self) -> bool {
        self.status == 0
    }
}

/// Controller → bridge "force the next H.264 frame to be an IDR keyframe"
/// request. The bridge forwards it to the cora `camera/idr/request` RPC
/// (`DeviceControlRequest{action:"set", value:"idr_request"}`). `target` is the
/// cora target selector; empty means all cameras.
#[derive(Debug, Clone, Copy, Default, ZeroCopySend)]
#[type_name("CoraIdrRequest")]
#[repr(C)]
pub struct CoraIdrRequest {
    pub target: FixedString256,
}

impl CoraIdrRequest {
    pub fn new(target: &str) -> Self {
        Self {
            target: FixedString256::new(target),
        }
    }

    pub fn target_str(&self) -> &str {
        self.target.as_str()
    }
}

/// Bridge → controller IDR request result. `status` 0 = ok (the cora RPC
/// returned success), negative = error (no server / RPC failed / rejected).
#[derive(Debug, Clone, Copy, Default, ZeroCopySend)]
#[type_name("CoraIdrResponse")]
#[repr(C)]
pub struct CoraIdrResponse {
    pub status: i32,
}

impl CoraIdrResponse {
    pub fn ok() -> Self {
        Self { status: 0 }
    }

    pub fn err(status: i32) -> Self {
        Self { status }
    }

    pub fn is_ok(&self) -> bool {
        self.status == 0
    }
}

/// User header attached to every raw-CDR relay sample the cora bridge
/// publishes on `cora/relay/<topic>`. The sample bytes themselves travel as
/// the `[u8]` payload; this header carries the bridge-side receive timestamp
/// so P3 device subscribers can stamp latency without parsing the CDR.
///
/// Layout is fixed (`#[repr(C)]`, ZeroCopySend) so it crosses the iceoryx2
/// boundary verbatim.
#[derive(Debug, Clone, Copy, Default, ZeroCopySend)]
#[type_name("RelayHeader")]
#[repr(C)]
pub struct RelayHeader {
    /// Bridge DDS-reader receive timestamp, microseconds since the UNIX epoch.
    pub ts_us: u64,
}

impl RelayHeader {
    pub fn new(ts_us: u64) -> Self {
        Self { ts_us }
    }
}

/// JSON request sent over the storage-owned Dataloop config service.
#[derive(Debug, Clone, Copy, Default, ZeroCopySend)]
#[type_name("DataloopConfigRequest")]
#[repr(C)]
pub struct DataloopConfigRequest {
    pub payload: FixedString4096,
}

impl DataloopConfigRequest {
    pub fn try_new(payload: &str) -> Result<Self, String> {
        fixed_payload_4096(payload).map(|payload| Self { payload })
    }

    pub fn as_str(&self) -> &str {
        self.payload.as_str()
    }
}

/// JSON response sent over the storage-owned Dataloop config service.
#[derive(Debug, Clone, Copy, Default, ZeroCopySend)]
#[type_name("DataloopConfigResponse")]
#[repr(C)]
pub struct DataloopConfigResponse {
    pub payload: FixedString4096,
}

impl DataloopConfigResponse {
    pub fn try_new(payload: &str) -> Result<Self, String> {
        fixed_payload_4096(payload).map(|payload| Self { payload })
    }

    pub fn as_str(&self) -> &str {
        self.payload.as_str()
    }
}

fn fixed_payload_4096(payload: &str) -> Result<FixedString4096, String> {
    if payload.len() > FixedString4096::MAX_LEN {
        return Err(format!(
            "payload exceeds {} bytes",
            FixedString4096::MAX_LEN
        ));
    }
    Ok(FixedString4096::new(payload))
}

/// Latched JSON snapshot of recording-time metadata (camera intrinsics from
/// `camera_info`, static transforms from `tf_static`) published by
/// `metadata-cora` and injected into every recorded MCAP at staging.
///
/// Payload shape: `{ "<mcap_record_name>": { "<key>": "<value>", ... }, ... }`.
/// The assembler is a dumb relay — it writes one MCAP metadata record per
/// top-level entry — so the producer fully owns the schema.
#[derive(Debug, Clone, Copy, Default, ZeroCopySend)]
#[type_name("RecordingMetadata")]
#[repr(C)]
pub struct RecordingMetadata {
    pub payload: FixedString262144,
}

impl RecordingMetadata {
    pub fn try_new(payload: &str) -> Result<Self, String> {
        if payload.len() > FixedString262144::MAX_LEN {
            return Err(format!(
                "payload exceeds {} bytes",
                FixedString262144::MAX_LEN
            ));
        }
        Ok(Self {
            payload: FixedString262144::new(payload),
        })
    }

    pub fn as_str(&self) -> &str {
        self.payload.as_str()
    }
}

pub fn validate_episode_extra_params(params: &EpisodeExtraParams) -> Result<(), String> {
    if params.len() > EPISODE_EXTRA_PARAMS_MAX_KEYS {
        return Err(format!(
            "episode extra params exceed {EPISODE_EXTRA_PARAMS_MAX_KEYS} keys"
        ));
    }

    for (key, value) in params {
        validate_episode_extra_param_key(key)?;
        validate_episode_extra_param_value(key, value)?;
    }

    let json = serde_json::to_vec(params)
        .map_err(|error| format!("episode extra params are not JSON-serializable: {error}"))?;
    if json.len() > FixedString4096::MAX_LEN {
        return Err(format!(
            "episode extra params JSON exceeds {} bytes",
            FixedString4096::MAX_LEN
        ));
    }

    Ok(())
}

pub fn is_reserved_episode_metadata_key(key: &str) -> bool {
    matches!(
        key,
        "episode_index"
            | "controller_start_us"
            | "controller_stop_us"
            | "length"
            | "tasks"
            | "start_time_us"
            | "stop_time_us"
            | "config_toml"
    )
}

pub fn episode_extra_params_to_mcap_metadata(
    params: &EpisodeExtraParams,
) -> BTreeMap<String, String> {
    params
        .iter()
        .map(|(key, value)| {
            let encoded = match value {
                JsonValue::String(value) => value.clone(),
                JsonValue::Number(_) | JsonValue::Bool(_) | JsonValue::Null => value.to_string(),
                JsonValue::Array(_) | JsonValue::Object(_) => String::new(),
            };
            (key.clone(), encoded)
        })
        .collect()
}

fn validate_episode_extra_param_key(key: &str) -> Result<(), String> {
    if key.is_empty() {
        return Err("episode extra param key must not be empty".into());
    }
    if key.len() > EPISODE_EXTRA_PARAMS_MAX_KEY_LEN {
        return Err(format!(
            "episode extra param key \"{key}\" exceeds {EPISODE_EXTRA_PARAMS_MAX_KEY_LEN} bytes"
        ));
    }
    if !key
        .bytes()
        .all(|b| b.is_ascii_alphanumeric() || matches!(b, b'_' | b'.' | b'-'))
    {
        return Err(format!(
            "episode extra param key \"{key}\" must match [A-Za-z0-9_.-]+"
        ));
    }
    if is_reserved_episode_metadata_key(key) {
        return Err(format!(
            "episode extra param key \"{key}\" conflicts with reserved episode metadata"
        ));
    }
    Ok(())
}

fn validate_episode_extra_param_value(key: &str, value: &JsonValue) -> Result<(), String> {
    match value {
        JsonValue::Null | JsonValue::Bool(_) | JsonValue::Number(_) => Ok(()),
        JsonValue::String(value) => {
            if value.len() > EPISODE_EXTRA_PARAMS_MAX_STRING_VALUE_LEN {
                return Err(format!(
                    "episode extra param \"{key}\" string value exceeds {EPISODE_EXTRA_PARAMS_MAX_STRING_VALUE_LEN} bytes"
                ));
            }
            Ok(())
        }
        JsonValue::Array(_) | JsonValue::Object(_) => Err(format!(
            "episode extra param \"{key}\" must be a JSON scalar"
        )),
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use std::mem;

    #[test]
    fn cora_list_response_carries_json_payload() {
        let json = r#"[{"topic":"/imu","dds_type":"Imu","reliable":true}]"#;
        let resp = CoraListTopicsResponse::new(json);
        assert_eq!(resp.as_str(), json);
    }

    #[test]
    fn cora_relay_request_roundtrips_topic_and_op() {
        let req = CoraRelayRequest::new("/robot/imu", CoraRelayOp::Subscribe);
        assert_eq!(req.topic_str(), "/robot/imu");
        assert_eq!(req.op(), CoraRelayOp::Subscribe);
        let unsub = CoraRelayRequest::new("/robot/imu", CoraRelayOp::Unsubscribe);
        assert_eq!(unsub.op(), CoraRelayOp::Unsubscribe);
    }

    #[test]
    fn cora_relay_response_status_ok_and_err() {
        assert!(CoraRelayResponse::ok().is_ok());
        assert!(!CoraRelayResponse::err(-3).is_ok());
        assert_eq!(CoraRelayResponse::err(-3).status, -3);
    }

    #[test]
    fn setup_state_message_round_trips_large_payloads() {
        let payload = format!(
            r#"{{"type":"setup_state","padding":"{}"}}"#,
            "x".repeat(20_000)
        );
        assert!(payload.len() > 16_384);

        let msg = SetupStateMessage::new(&payload);
        assert_eq!(msg.as_str(), payload);
    }

    #[test]
    fn fixed_string_state_64_carries_timestamp_and_value() {
        let state = FixedStringState64::new(123, "lock-7");

        assert_eq!(state.timestamp_us, 123);
        assert_eq!(state.as_str(), "lock-7");
        assert_eq!(mem::size_of::<FixedStringState64>(), 80);
    }

    #[test]
    fn bitset_state_1024_carries_status_address_count_and_bits() {
        let state = BitsetState1024::from_bools(456, true, 10, &[true, false, true]);

        assert_eq!(state.timestamp_us, 456);
        assert!(state.ok);
        assert_eq!(state.start_address, 10);
        assert_eq!(state.count, 3);
        assert!(state.bit_get(0));
        assert!(!state.bit_get(1));
        assert!(state.bit_get(2));
        assert!(!state.bit_get(3));
        assert_eq!(mem::size_of::<BitsetState1024>(), 144);
    }
}

// ---------------------------------------------------------------------------
// Pixel format
// ---------------------------------------------------------------------------

#[derive(Debug, Clone, Copy, PartialEq, Eq, ZeroCopySend, Serialize, Deserialize)]
#[serde(rename_all = "kebab-case")]
#[type_name("PixelFormat")]
#[repr(C)]
pub enum PixelFormat {
    Rgb24 = 0,
    Bgr24 = 1,
    Yuyv = 2,
    Mjpeg = 3,
    Depth16 = 4,
    Gray8 = 5,
    /// Pre-encoded H.264 in Annex B framing (start-code-prefixed
    /// NAL units, possibly including in-band SPS/PPS before each IDR).
    /// Today no rollio camera publishes this format; the variant exists
    /// to let the encoder route compressed-from-camera streams to the
    /// passthrough backend (which forwards bytes verbatim, no decode +
    /// re-encode, no scaling).
    H264AnnexB = 6,
    /// Semi-planar YUV 4:2:0 (Y plane followed by interleaved UV plane).
    /// Native input format for hardware encoders (e.g. Horizon X5 VPU).
    Nv12 = 7,
}

impl PixelFormat {
    pub fn bytes_per_pixel(&self) -> usize {
        match self {
            Self::Rgb24 | Self::Bgr24 => 3,
            Self::Yuyv => 2,
            Self::Mjpeg => 0, // variable-length compressed
            Self::Depth16 => 2,
            Self::Gray8 => 1,
            Self::H264AnnexB => 0, // variable-length compressed
            Self::Nv12 => 0,       // planar: 1.5 bytes/pixel average, not per-pixel addressable
        }
    }
}

// ---------------------------------------------------------------------------
// Hierarchical device payloads
// ---------------------------------------------------------------------------

#[derive(Debug, Clone, Copy, Default, PartialEq, Eq, ZeroCopySend, Serialize, Deserialize)]
#[serde(rename_all = "kebab-case")]
#[type_name("DeviceStatus")]
#[repr(C)]
pub enum DeviceStatus {
    #[default]
    Okay = 0,
    Degraded = 1,
    Error = 2,
}

#[derive(Debug, Clone, Copy, Default, PartialEq, Eq, ZeroCopySend, Serialize, Deserialize)]
#[serde(rename_all = "kebab-case")]
#[type_name("DeviceChannelMode")]
#[repr(C)]
pub enum DeviceChannelMode {
    #[default]
    Disabled = 0,
    Enabled = 1,
    FreeDrive = 2,
    CommandFollowing = 3,
    Identifying = 4,
    /// Operator-requested parking; acknowledged as Disabled only after arrival.
    Park = 5,
}

impl DeviceChannelMode {
    pub fn as_str(self) -> &'static str {
        match self {
            Self::Disabled => "disabled",
            Self::Enabled => "enabled",
            Self::FreeDrive => "free-drive",
            Self::CommandFollowing => "command-following",
            Self::Identifying => "identifying",
            Self::Park => "park",
        }
    }
}

#[derive(Debug, Clone, Copy, ZeroCopySend, Serialize, Deserialize)]
#[type_name("JointVector15")]
#[repr(C)]
pub struct JointVector15 {
    pub timestamp_us: u64,
    pub len: u32,
    pub values: [f64; MAX_DOF],
}

impl Default for JointVector15 {
    fn default() -> Self {
        Self {
            timestamp_us: 0,
            len: 0,
            values: [0.0; MAX_DOF],
        }
    }
}

impl JointVector15 {
    pub fn from_slice(timestamp_us: u64, values: &[f64]) -> Self {
        let mut payload = Self {
            timestamp_us,
            len: values.len().min(MAX_DOF) as u32,
            ..Self::default()
        };
        payload.values[..payload.len as usize].copy_from_slice(&values[..payload.len as usize]);
        payload
    }
}

#[derive(Debug, Clone, Copy, ZeroCopySend, Serialize, Deserialize)]
#[type_name("ParallelVector2")]
#[repr(C)]
pub struct ParallelVector2 {
    pub timestamp_us: u64,
    pub len: u32,
    pub values: [f64; MAX_PARALLEL],
}

impl Default for ParallelVector2 {
    fn default() -> Self {
        Self {
            timestamp_us: 0,
            len: 0,
            values: [0.0; MAX_PARALLEL],
        }
    }
}

impl ParallelVector2 {
    pub fn from_slice(timestamp_us: u64, values: &[f64]) -> Self {
        let mut payload = Self {
            timestamp_us,
            len: values.len().min(MAX_PARALLEL) as u32,
            ..Self::default()
        };
        payload.values[..payload.len as usize].copy_from_slice(&values[..payload.len as usize]);
        payload
    }
}

#[derive(Debug, Clone, Copy, ZeroCopySend, Serialize, Deserialize)]
#[type_name("Pose7")]
#[repr(C)]
pub struct Pose7 {
    pub timestamp_us: u64,
    pub values: [f64; 7],
}

impl Default for Pose7 {
    fn default() -> Self {
        Self {
            timestamp_us: 0,
            values: [0.0; 7],
        }
    }
}

#[derive(Debug, Clone, Copy, Default, PartialEq, Eq, Serialize, Deserialize)]
#[serde(rename_all = "snake_case")]
#[repr(u8)]
pub enum XrConnectionState {
    #[default]
    Unknown = 0,
    Connected = 1,
    Disconnected = 2,
}

// The IPC ABI deliberately fixes this discriminant at one byte. iceoryx2's
// derive only accepts `repr(C)`, whose fieldless enum layout is platform-sized.
unsafe impl ZeroCopySend for XrConnectionState {
    unsafe fn type_name() -> &'static str {
        "XrConnectionState"
    }
}

pub const XR_BUTTON_MENU: u32 = 1 << 0;
pub const XR_BUTTON_AXIS_CLICK: u32 = 1 << 1;
pub const XR_BUTTON_PRIMARY: u32 = 1 << 2;
pub const XR_BUTTON_SECONDARY: u32 = 1 << 3;

/// Fixed-size XR controller sample paired with a controller Pose7 by
/// `timestamp_us`. The input is intentionally data-only: control policy is
/// interpreted by downstream consumers.
#[derive(Debug, Clone, Copy, Default, ZeroCopySend, Serialize, Deserialize)]
#[type_name("XrControllerInput")]
#[repr(C)]
pub struct XrControllerInput {
    pub timestamp_us: u64,
    pub sequence: u64,
    pub connection_state: XrConnectionState,
    pub tracking_valid: u8,
    pub reserved: [u8; 2],
    pub buttons_bitset: u32,
    pub trigger: f32,
    pub grip: f32,
    pub joystick_x: f32,
    pub joystick_y: f32,
}

impl XrControllerInput {
    /// Numeric observation projection used by dataset and preview adapters.
    /// Wire consumers should continue to use the typed payload directly.
    pub fn observation_values(self) -> [f64; 7] {
        [
            self.connection_state as u8 as f64,
            self.tracking_valid as f64,
            self.buttons_bitset as f64,
            self.trigger as f64,
            self.grip as f64,
            self.joystick_x as f64,
            self.joystick_y as f64,
        ]
    }
}

#[derive(Debug, Clone, Copy, Default, PartialEq, Eq, Serialize, Deserialize)]
#[repr(u8)]
pub enum TeleopRouteState {
    #[default]
    Initializing = 0,
    Healthy = 1,
    Faulted = 2,
}

unsafe impl ZeroCopySend for TeleopRouteState {
    unsafe fn type_name() -> &'static str {
        "TeleopRouteState"
    }
}

#[derive(Debug, Clone, Copy, Default, ZeroCopySend, Serialize, Deserialize)]
#[type_name("TeleopRouteHealth")]
#[repr(C)]
pub struct TeleopRouteHealth {
    pub timestamp_us: u64,
    pub sequence: u64,
    pub state: TeleopRouteState,
    pub reserved: [u8; 7],
}

/// Route-local action carried with a teleoperation gate sample.
/// Control-group mode actions are coordinator-owned, so route gates use `None`.
#[derive(Debug, Clone, Copy, Default, PartialEq, Eq, ZeroCopySend, Serialize, Deserialize)]
#[serde(rename_all = "snake_case")]
#[type_name("TeleopAction")]
#[repr(C)]
pub enum TeleopAction {
    #[default]
    None = 0,
}

/// Health and clutch state paired with a teleoperation pose sample.
///
/// Pose and gate publishers use the same `timestamp_us` and `sequence`. A
/// router must not act on a pose unless the matching gate is healthy and
/// engaged. Integer flags keep the shared-memory ABI explicit across Rust,
/// Python, and C++ consumers.
#[derive(Debug, Clone, Copy, Default, ZeroCopySend, Serialize, Deserialize)]
#[type_name("TeleopGate")]
#[repr(C)]
pub struct TeleopGate {
    pub timestamp_us: u64,
    pub sequence: u64,
    pub engaged: u8,
    pub tracking_valid: u8,
    pub filter_valid: u8,
    pub action: TeleopAction,
    pub reserved: [u8; 4],
}

impl TeleopGate {
    /// Group permit only: healthy operator A+B may keep an existing recording
    /// alive while motion remains revoked. This never authorizes motion/start.
    pub fn permits_recording_continuation(&self) -> bool {
        self.permits_motion() || self.reserved[0] == 1
    }

    pub fn permits_motion(&self) -> bool {
        self.engaged != 0 && self.tracking_valid != 0 && self.filter_valid != 0
    }

    pub fn group_permit(
        timestamp_us: u64,
        sequence: u64,
        permits_motion: bool,
        continue_recording: bool,
    ) -> Self {
        let enabled = u8::from(permits_motion);
        Self {
            timestamp_us,
            sequence,
            engaged: enabled,
            tracking_valid: enabled,
            filter_valid: enabled,
            // The first reserved byte of group permits distinguishes an operator
            // A+B transition from a fault without changing the shared-memory layout.
            reserved: [u8::from(continue_recording), 0, 0, 0],
            ..Self::default()
        }
    }
}

#[derive(Debug, Clone, Copy, ZeroCopySend)]
#[type_name("FixedStringState64")]
#[repr(C)]
pub struct FixedStringState64 {
    pub timestamp_us: u64,
    pub data: [u8; 64],
    pub len: u32,
}

impl Default for FixedStringState64 {
    fn default() -> Self {
        Self {
            timestamp_us: 0,
            data: [0u8; 64],
            len: 0,
        }
    }
}

impl FixedStringState64 {
    pub fn new(timestamp_us: u64, value: &str) -> Self {
        let bytes = value.as_bytes();
        let len = bytes.len().min(64);
        let mut data = [0u8; 64];
        data[..len].copy_from_slice(&bytes[..len]);
        Self {
            timestamp_us,
            data,
            len: len as u32,
        }
    }

    pub fn as_str(&self) -> &str {
        core::str::from_utf8(&self.data[..self.len as usize]).unwrap_or("")
    }
}

#[derive(Debug, Clone, Copy, ZeroCopySend)]
#[type_name("BitsetState1024")]
#[repr(C)]
pub struct BitsetState1024 {
    pub timestamp_us: u64,
    pub ok: bool,
    pub _pad: [u8; 1],
    pub start_address: u16,
    pub count: u16,
    pub _pad2: [u8; 2],
    pub bits: [u8; BITSET_STATE1024_BYTES],
}

impl Default for BitsetState1024 {
    fn default() -> Self {
        Self {
            timestamp_us: 0,
            ok: false,
            _pad: [0u8; 1],
            start_address: 0,
            count: 0,
            _pad2: [0u8; 2],
            bits: [0u8; BITSET_STATE1024_BYTES],
        }
    }
}

impl BitsetState1024 {
    pub fn from_bools(timestamp_us: u64, ok: bool, start_address: u16, values: &[bool]) -> Self {
        let mut payload = Self {
            timestamp_us,
            ok,
            start_address,
            count: values.len().min(BITSET_STATE1024_BITS) as u16,
            ..Self::default()
        };
        for (i, value) in values.iter().take(payload.count as usize).enumerate() {
            if *value {
                payload.bits[i >> 3] |= 1 << (i & 7);
            }
        }
        payload
    }

    pub fn bit_get(&self, index: usize) -> bool {
        if index >= self.count as usize {
            return false;
        }
        ((self.bits[index >> 3] >> (index & 7)) & 1) != 0
    }
}

#[derive(Debug, Clone, Copy, ZeroCopySend, Serialize, Deserialize)]
#[type_name("JointMitCommand15")]
#[repr(C)]
pub struct JointMitCommand15 {
    pub timestamp_us: u64,
    pub len: u32,
    pub position: [f64; MAX_DOF],
    pub velocity: [f64; MAX_DOF],
    pub effort: [f64; MAX_DOF],
    pub kp: [f64; MAX_DOF],
    pub kd: [f64; MAX_DOF],
}

impl Default for JointMitCommand15 {
    fn default() -> Self {
        Self {
            timestamp_us: 0,
            len: 0,
            position: [0.0; MAX_DOF],
            velocity: [0.0; MAX_DOF],
            effort: [0.0; MAX_DOF],
            kp: [0.0; MAX_DOF],
            kd: [0.0; MAX_DOF],
        }
    }
}

#[derive(Debug, Clone, Copy, ZeroCopySend, Serialize, Deserialize)]
#[type_name("ParallelMitCommand2")]
#[repr(C)]
pub struct ParallelMitCommand2 {
    pub timestamp_us: u64,
    pub len: u32,
    pub position: [f64; MAX_PARALLEL],
    pub velocity: [f64; MAX_PARALLEL],
    pub effort: [f64; MAX_PARALLEL],
    pub kp: [f64; MAX_PARALLEL],
    pub kd: [f64; MAX_PARALLEL],
}

impl Default for ParallelMitCommand2 {
    fn default() -> Self {
        Self {
            timestamp_us: 0,
            len: 0,
            position: [0.0; MAX_PARALLEL],
            velocity: [0.0; MAX_PARALLEL],
            effort: [0.0; MAX_PARALLEL],
            kp: [0.0; MAX_PARALLEL],
            kd: [0.0; MAX_PARALLEL],
        }
    }
}

// ---------------------------------------------------------------------------
// EncodedPacketHeader — user header for the recording- and preview-packet
// services. Carries every packet's metadata in a fixed-size, ZeroCopySend
// header so the iceoryx2 payload (`[u8]`) can stay byte-for-byte equal to
// the codec's elementary access unit.
// ---------------------------------------------------------------------------

/// Discriminates the two message shapes carried over a packet topic:
/// encoded access unit and end-of-stream sentinel.
#[derive(Debug, Clone, Copy, PartialEq, Eq, ZeroCopySend, Serialize, Deserialize)]
#[serde(rename_all = "kebab-case")]
#[type_name("EncodedPacketKind")]
#[repr(C)]
pub enum EncodedPacketKind {
    /// One encoded access unit (NALU sequence in Annex B for H.264/H.265,
    /// temporal unit / OBU for AV1, single JPEG for MJPG, single RVL
    /// frame for RVL). For H.264/H.265, MUST be Annex B framing.
    /// Keyframes (`ENCODED_PACKET_FLAG_KEYFRAME`) MUST carry SPS+PPS
    /// (H.264) / VPS+SPS+PPS (H.265) / sequence-header OBU (AV1) inline
    /// ahead of the VCL payload. Delta packets MUST NOT carry parameter
    /// sets.
    Packet = 1,
    /// Marks the end of a recording session for the assembler. The
    /// payload is empty.
    EndOfStream = 2,
}

/// Codec carried in `EncodedPacketHeader.codec`. Mirrors
/// `rollio_types::config::EncoderCodec` but is `#[repr(C)]` for
/// shared-memory transport.
#[derive(Debug, Clone, Copy, PartialEq, Eq, ZeroCopySend, Serialize, Deserialize)]
#[serde(rename_all = "kebab-case")]
#[type_name("EncodedCodecId")]
#[repr(C)]
pub enum EncodedCodecId {
    H264 = 0,
    H265 = 1,
    Av1 = 2,
    Rvl = 3,
    Mjpg = 4,
}

/// Bit set in `EncodedPacketHeader.flags` when the packet is a keyframe
/// (independently decodable). Subscribers use this to recover after a
/// best-effort drop on the preview path.
pub const ENCODED_PACKET_FLAG_KEYFRAME: u32 = 1 << 0;

/// Bit set in `EncodedPacketHeader.flags` when the encoder cannot
/// rescale the stream — output dims are pinned to source dims. The
/// passthrough backend always sets this because its very contract is
/// "rewrite headers and relay NAL bytes verbatim". The visualizer
/// surfaces this flag on `stream_info` so the UI knows not to send
/// `set_preview_size` requests (which the passthrough session would
/// reject anyway).
pub const ENCODED_PACKET_FLAG_SCALING_LOCKED: u32 = 1 << 2;

/// Metadata for one encoded packet. Used as a user header on an iceoryx2
/// `publish_subscribe::<[u8]>()` service so the encoded access unit
/// stays zero-copy. The same header type is used for recording and
/// preview topics; the topic name (`…/recording-*` vs `…/preview-*`)
/// distinguishes them.
#[derive(Debug, Clone, Copy, ZeroCopySend)]
#[type_name("EncodedPacketHeader")]
#[repr(C)]
pub struct EncodedPacketHeader {
    pub kind: EncodedPacketKind,
    pub codec: EncodedCodecId,
    /// Bitwise-OR of `ENCODED_PACKET_FLAG_*` constants.
    pub flags: u32,
    pub width: u32,
    pub height: u32,
    pub pixel_format: PixelFormat,
    /// Reserved for future flag/tag fields; keeps the struct
    /// 8-byte-aligned regardless of how the compiler lays out the
    /// preceding `#[repr(C)]` enums on the host platform.
    pub _reserved0: u32,
    pub time_base_num: u32,
    pub time_base_den: u32,
    pub pts_us: i64,
    pub dts_us: i64,
    pub duration_us: i64,
    pub sequence_number: u64,
    pub source_timestamp_us: u64,
    pub source_frame_index: u64,
    pub episode_index: u32,
    pub payload_len: u32,
}

impl Default for EncodedPacketHeader {
    fn default() -> Self {
        Self {
            kind: EncodedPacketKind::Packet,
            codec: EncodedCodecId::H264,
            flags: 0,
            width: 0,
            height: 0,
            pixel_format: PixelFormat::Rgb24,
            _reserved0: 0,
            time_base_num: 1,
            time_base_den: 1_000_000,
            pts_us: 0,
            dts_us: 0,
            duration_us: 0,
            sequence_number: 0,
            source_timestamp_us: 0,
            source_frame_index: 0,
            episode_index: 0,
            payload_len: 0,
        }
    }
}

impl EncodedPacketHeader {
    pub fn is_keyframe(&self) -> bool {
        self.flags & ENCODED_PACKET_FLAG_KEYFRAME != 0
    }

    pub fn set_keyframe(&mut self, value: bool) {
        if value {
            self.flags |= ENCODED_PACKET_FLAG_KEYFRAME;
        } else {
            self.flags &= !ENCODED_PACKET_FLAG_KEYFRAME;
        }
    }

    pub fn is_scaling_locked(&self) -> bool {
        self.flags & ENCODED_PACKET_FLAG_SCALING_LOCKED != 0
    }

    pub fn set_scaling_locked(&mut self, value: bool) {
        if value {
            self.flags |= ENCODED_PACKET_FLAG_SCALING_LOCKED;
        } else {
            self.flags &= !ENCODED_PACKET_FLAG_SCALING_LOCKED;
        }
    }
}

// ---------------------------------------------------------------------------
// PreviewControl — UI -> preview encoder runtime control
// ---------------------------------------------------------------------------

/// Control message published by the visualizer to a preview encoder.
///
/// - `SetSize` finalizes the current session, rebuilds the codec session
///   at the new dims, and emits a fresh keyframe so subscribers can
///   re-init their decoders without losing more than a few frames.
/// - `RequestKeyframe` asks the preview encoder to force its next
///   output AU to be an IDR. The visualizer publishes this on new WS
///   client connect (and on connection-loss recovery) so a freshly
///   attached browser sees a decodable picture within one camera period
///   instead of waiting for the next natural keyframe in long-GOP IPPP
///   streams. Encoders that share a session with an upstream camera
///   (passthrough path) forward the request to the camera publisher
///   over the per-channel `control/camera` topic.
#[derive(Debug, Clone, Copy, PartialEq, Eq, ZeroCopySend)]
#[type_name("PreviewControl")]
#[repr(C)]
pub enum PreviewControl {
    SetSize { width: u32, height: u32 },
    RequestKeyframe,
}

// ---------------------------------------------------------------------------
// CameraControl — downstream consumer -> camera publisher control
// ---------------------------------------------------------------------------

/// Per-camera back-channel from any consumer (recording runtime,
/// passthrough encoder, visualizer) to the camera publisher. Used to
/// request an IDR / keyframe with minimum latency on IPPP streams so
/// recording or live preview can start within one frame time rather
/// than waiting for the next natural GOP boundary.
///
/// Latched best-effort (`history_size = 0`): a request that arrives
/// before the camera subscribes is lost, which is acceptable because
/// recording-start naturally pairs with a fresh encoder session that
/// already begins with an IDR; the request matters only for
/// long-running sessions (passthrough on an already-streaming camera,
/// or a visualizer mid-stream join).
#[derive(Debug, Clone, Copy, PartialEq, Eq, ZeroCopySend)]
#[type_name("CameraControl")]
#[repr(C)]
pub enum CameraControl {
    RequestKeyframe = 0,
}

// ---------------------------------------------------------------------------
// CameraFrameHeader — user header for publish_subscribe::<[u8]>()
// ---------------------------------------------------------------------------

/// Metadata for a camera frame. Used as a user header on an iceoryx2
/// `publish_subscribe::<[u8]>()` service so the raw pixel payload stays
/// zero-copy.
#[derive(Debug, Clone, Copy, ZeroCopySend)]
#[type_name("CameraFrameHeader")]
#[repr(C)]
pub struct CameraFrameHeader {
    pub timestamp_us: u64,
    pub width: u32,
    pub height: u32,
    pub pixel_format: PixelFormat,
    pub frame_index: u64,
}

impl Default for CameraFrameHeader {
    fn default() -> Self {
        Self {
            timestamp_us: 0,
            width: 0,
            height: 0,
            pixel_format: PixelFormat::Rgb24,
            frame_index: 0,
        }
    }
}

impl CameraFrameHeader {
    pub fn payload_size(&self) -> usize {
        let pixels = self.width as usize * self.height as usize;
        match self.pixel_format {
            PixelFormat::Nv12 => pixels * 3 / 2,
            _ => pixels * self.pixel_format.bytes_per_pixel(),
        }
    }
}

// ---------------------------------------------------------------------------
// RobotState
// ---------------------------------------------------------------------------

#[derive(Debug, Clone, Copy, Default, PartialEq, Eq, ZeroCopySend, Serialize, Deserialize)]
#[serde(rename_all = "kebab-case")]
#[type_name("EndEffectorStatus")]
#[repr(C)]
pub enum EndEffectorStatus {
    #[default]
    Unknown = 0,
    Disabled = 1,
    Enabled = 2,
}

impl EndEffectorStatus {
    pub fn as_str(self) -> &'static str {
        match self {
            Self::Unknown => "unknown",
            Self::Disabled => "disabled",
            Self::Enabled => "enabled",
        }
    }
}

/// Published by robot drivers at their configured rate.
#[derive(Debug, Clone, Copy, ZeroCopySend)]
#[type_name("RobotState")]
#[repr(C)]
pub struct RobotState {
    pub timestamp_ns: u64,
    pub num_joints: u32,
    pub positions: [f64; MAX_JOINTS],
    pub velocities: [f64; MAX_JOINTS],
    pub efforts: [f64; MAX_JOINTS],
    /// End-effector pose: [x, y, z, qx, qy, qz, qw].
    pub ee_pose: [f64; 7],
    pub has_ee_pose: bool,
    /// Optional status for standalone end-effector devices.
    pub end_effector_status: EndEffectorStatus,
    pub has_end_effector_status: bool,
    pub end_effector_feedback_valid: bool,
}

impl Default for RobotState {
    fn default() -> Self {
        Self {
            timestamp_ns: 0,
            num_joints: 0,
            positions: [0.0; MAX_JOINTS],
            velocities: [0.0; MAX_JOINTS],
            efforts: [0.0; MAX_JOINTS],
            ee_pose: [0.0; 7],
            has_ee_pose: false,
            end_effector_status: EndEffectorStatus::Unknown,
            has_end_effector_status: false,
            end_effector_feedback_valid: false,
        }
    }
}

// ---------------------------------------------------------------------------
// RobotCommand
// ---------------------------------------------------------------------------

#[derive(Debug, Clone, Copy, PartialEq, Eq, ZeroCopySend)]
#[type_name("CommandMode")]
#[repr(C)]
pub enum CommandMode {
    Joint = 0,
    Cartesian = 1,
}

/// Sent to a follower robot's command topic by the Teleop Router.
#[derive(Debug, Clone, Copy, ZeroCopySend)]
#[type_name("RobotCommand")]
#[repr(C)]
pub struct RobotCommand {
    pub timestamp_ns: u64,
    pub mode: CommandMode,
    pub num_joints: u32,
    /// Joint-space targets (used when mode == Joint).
    pub joint_targets: [f64; MAX_JOINTS],
    /// Cartesian target: [x, y, z, qx, qy, qz, qw] (used when mode == Cartesian).
    pub cartesian_target: [f64; 7],
}

impl Default for RobotCommand {
    fn default() -> Self {
        Self {
            timestamp_ns: 0,
            mode: CommandMode::Joint,
            num_joints: 0,
            joint_targets: [0.0; MAX_JOINTS],
            cartesian_target: [0.0; 7],
        }
    }
}

// ---------------------------------------------------------------------------
// ControlEvent
// ---------------------------------------------------------------------------

/// Lifecycle and control events published by the Controller.
///
/// `RecordingStart` / `RecordingStop` carry the controller's wall-clock
/// timestamp (`controller_ts_us`, UNIX-epoch microseconds) at the moment
/// the user clicked record / stop. Subscribers (encoder, `rollio-episode-lerobot`
/// use this anchor instead of stamping their own `SystemTime::now()` on
/// receipt so every artifact for a given episode is anchored to a single
/// shared instant — irrespective of bus latency.
#[derive(Debug, Clone, Copy, PartialEq, Eq, ZeroCopySend)]
#[type_name("ControlEvent")]
#[repr(C)]
pub enum ControlEvent {
    RecordingStart {
        episode_index: u32,
        controller_ts_us: u64,
    },
    RecordingStop {
        episode_index: u32,
        controller_ts_us: u64,
    },
    EpisodeKeep {
        episode_index: u32,
    },
    EpisodeDiscard {
        episode_index: u32,
    },
    Shutdown,
    ModeSwitch {
        target_mode: u32,
    },
    /// Precedes Shutdown after a child failure. Drivers must not initiate exit motion.
    /// Appended to preserve existing ControlEvent discriminants and wire size.
    FaultShutdown,
}

// ---------------------------------------------------------------------------
// EpisodeCommand
// ---------------------------------------------------------------------------

/// UI-originated episode control command forwarded by the Visualizer.
///
/// Two-button model: physical buttons (and key bindings) carry only
/// single-click vs double-click semantics, which map directly to
/// `Trigger` (advance the FSM one step) and `Abort` (cancel the
/// in-flight episode). The Controller FSM is the sole authority on
/// what each command means for the current state — see
/// `controller::episode`.
#[derive(Debug, Clone, Copy, PartialEq, Eq, ZeroCopySend)]
#[type_name("EpisodeCommand")]
#[repr(C)]
pub enum EpisodeCommand {
    Trigger,
    Abort,
    /// Stop only if recording; never start or keep an episode.
    Stop,
}

impl EpisodeCommand {
    pub fn as_str(self) -> &'static str {
        match self {
            Self::Trigger => "episode_trigger",
            Self::Abort => "episode_abort",
            Self::Stop => "episode_stop",
        }
    }
}

// ---------------------------------------------------------------------------
// EpisodeStatus
// ---------------------------------------------------------------------------

#[derive(Debug, Clone, Copy, PartialEq, Eq, ZeroCopySend)]
#[type_name("EpisodeState")]
#[repr(C)]
pub enum EpisodeState {
    Idle = 0,
    Recording = 1,
    Pending = 2,
}

impl EpisodeState {
    pub fn as_str(self) -> &'static str {
        match self {
            Self::Idle => "idle",
            Self::Recording => "recording",
            Self::Pending => "pending",
        }
    }
}

#[derive(Debug, Clone, Copy, PartialEq, Eq, ZeroCopySend)]
#[type_name("EpisodeStatus")]
#[repr(C)]
pub struct EpisodeStatus {
    pub state: EpisodeState,
    pub episode_count: u32,
    pub elapsed_ms: u64,
}

impl Default for EpisodeStatus {
    fn default() -> Self {
        Self {
            state: EpisodeState::Idle,
            episode_count: 0,
            elapsed_ms: 0,
        }
    }
}

// ---------------------------------------------------------------------------
// MetricsReport
// ---------------------------------------------------------------------------

/// A single metric entry: name → value.
#[derive(Debug, Clone, Copy, ZeroCopySend)]
#[type_name("MetricEntry")]
#[repr(C)]
pub struct MetricEntry {
    pub name: FixedString64,
    pub value: f64,
}

impl Default for MetricEntry {
    fn default() -> Self {
        Self {
            name: FixedString64::default(),
            value: 0.0,
        }
    }
}

/// Periodic health/performance metrics published by every module.
#[derive(Debug, Clone, Copy, ZeroCopySend)]
#[type_name("MetricsReport")]
#[repr(C)]
pub struct MetricsReport {
    pub process_id: FixedString64,
    pub timestamp_ns: u64,
    pub num_entries: u32,
    pub entries: [MetricEntry; MAX_METRICS],
}

impl Default for MetricsReport {
    fn default() -> Self {
        Self {
            process_id: FixedString64::default(),
            timestamp_ns: 0,
            num_entries: 0,
            entries: [MetricEntry::default(); MAX_METRICS],
        }
    }
}

// ---------------------------------------------------------------------------
// WarningEvent
// ---------------------------------------------------------------------------

/// Published by the Monitor when a threshold is breached.
#[derive(Debug, Clone, Copy, ZeroCopySend)]
#[type_name("WarningEvent")]
#[repr(C)]
pub struct WarningEvent {
    pub process_id: FixedString64,
    pub metric_name: FixedString64,
    pub current_value: f64,
    pub explanation: FixedString256,
}

// ---------------------------------------------------------------------------
// EpisodeReady
// ---------------------------------------------------------------------------

/// Published by the Episode Assembler when a staged episode directory is ready
/// for persistence by Storage.
#[derive(Debug, Clone, Copy, ZeroCopySend)]
#[type_name("EpisodeReady")]
#[repr(C)]
pub struct EpisodeReady {
    pub episode_index: u32,
    pub staging_dir: FixedString256,
}

// ---------------------------------------------------------------------------
// EpisodeStored
// ---------------------------------------------------------------------------

/// Published by Storage after an episode has been durably persisted.
#[derive(Debug, Clone, Copy, ZeroCopySend)]
#[type_name("EpisodeStored")]
#[repr(C)]
pub struct EpisodeStored {
    /// Recording attempt ID used to correlate IPC messages.
    pub episode_index: u32,
    /// Final ID assigned by storage. Discarded recordings do not consume it.
    pub dataset_episode_index: u32,
    pub output_path: FixedString256,
}

// ---------------------------------------------------------------------------
// EpisodeDropped
// ---------------------------------------------------------------------------

/// Published by the Episode Assembler when an episode cannot be staged and is
/// abandoned (e.g. the staging-slot semaphore is full). Lets the controller's
/// lifecycle bookkeeping clear the in-flight entry for `episode_index` even
/// though no `EpisodeStored` will follow.
#[derive(Debug, Clone, Copy, ZeroCopySend)]
#[type_name("EpisodeDropped")]
#[repr(C)]
pub struct EpisodeDropped {
    pub episode_index: u32,
    pub reason: FixedString64,
}

// ---------------------------------------------------------------------------
// BackpressureEvent
// ---------------------------------------------------------------------------

/// Published when an internal queue is full (Encoder or Storage).
#[derive(Debug, Clone, Copy, ZeroCopySend)]
#[type_name("BackpressureEvent")]
#[repr(C)]
pub struct BackpressureEvent {
    pub process_id: FixedString64,
    pub queue_name: FixedString64,
}

// ---------------------------------------------------------------------------
// Sensor frame transport
// ---------------------------------------------------------------------------

/// Maximum rank of a sensor sample tensor. Picked to cover N×6 tactile
/// point clouds and any small image-shaped sensor without inflating the
/// header beyond a cache line.
pub const SENSOR_FRAME_MAX_DIMS: usize = 6;

/// Per-element scalar type for a sensor sample. Mirrors the dtype names
/// downstream consumers (LeRobot Parquet, the visualizer) use.
#[derive(Debug, Clone, Copy, Default, PartialEq, Eq, ZeroCopySend, Serialize, Deserialize)]
#[serde(rename_all = "snake_case")]
#[type_name("SensorDType")]
#[repr(C)]
pub enum SensorDType {
    #[default]
    F32 = 0,
    F64 = 1,
    I32 = 2,
    U32 = 3,
    I16 = 4,
    U16 = 5,
    I8 = 6,
    U8 = 7,
}

impl SensorDType {
    pub fn byte_size(self) -> usize {
        match self {
            Self::F32 | Self::I32 | Self::U32 => 4,
            Self::F64 => 8,
            Self::I16 | Self::U16 => 2,
            Self::I8 | Self::U8 => 1,
        }
    }
}

/// User header for a sensor sample IPC service. The actual sample bytes
/// travel as the `[u8]` payload of a dynamic-payload publish_subscribe
/// service so downstream consumers can stay zero-copy.
///
/// Layout is fixed (`#[repr(C)]`, ZeroCopySend) so headers cross the
/// iceoryx2 boundary verbatim.
#[derive(Debug, Clone, Copy, Default, ZeroCopySend)]
#[type_name("SensorFrameHeader")]
#[repr(C)]
pub struct SensorFrameHeader {
    pub timestamp_us: u64,
    pub sample_index: u64,
    /// Discriminant of `SensorStateKind` (snake_case names map 1:1 to
    /// integer order: `imu_accel_gyro = 0`, `tactile_point_cloud2 = 1`).
    pub sensor_kind: u32,
    pub dtype: SensorDType,
    pub ndim: u8,
    pub _pad: [u8; 2],
    pub shape: [u32; SENSOR_FRAME_MAX_DIMS],
}

impl SensorFrameHeader {
    pub fn element_count(&self) -> usize {
        if self.ndim == 0 {
            return 0;
        }
        let nd = (self.ndim as usize).min(SENSOR_FRAME_MAX_DIMS);
        self.shape[..nd].iter().map(|&d| d as usize).product()
    }

    pub fn payload_size(&self) -> usize {
        self.element_count() * self.dtype.byte_size()
    }
}
