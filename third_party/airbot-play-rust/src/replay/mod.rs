use crate::can::socketcan_io::{SocketCanIo, SocketCanIoError};
use crate::protocol::board::{BoardAssemblerState, BoardProtocol};
use crate::request_service::{
    RequestError, RequestOutcome, RequestService, matching_param_response,
};
use crate::types::{
    DecodedFrame, ParamDefinition, ParamType, ParamValue, ProtocolNode, ProtocolNodeKind,
    RawCanFrame,
};
use crate::warnings::WarningEvent;
use std::collections::{BTreeMap, BTreeSet};
use std::time::{Duration, Instant, SystemTime, UNIX_EPOCH};
use thiserror::Error;

const REPLAY_BASE_PARAMS: &[ParamDefinition] = &[
    ParamDefinition::new(0x00, "board_id", ParamType::UInt32Le, 1, true, false),
    ParamDefinition::new(0x02, "firmware_version", ParamType::Bytes4, 1, true, false),
    ParamDefinition::new(0x03, "pcba_sn", ParamType::String, 4, true, false),
    ParamDefinition::new(0x04, "product_sn", ParamType::String, 4, true, false),
];

pub const REPLAY_ENCODER_MIN_ID: u8 = 1;
pub const REPLAY_ENCODER_MAX_ID: u8 = 7;
pub const REPLAY_ENCODER_POSITION_REGISTER: u8 = 0x11;
pub const REPLAY_PARAM_RESPONSE_BIAS: u32 = 0x100;

#[derive(Debug, Default)]
pub struct ReplayBaseBoardProtocol {
    state: BoardAssemblerState,
}

impl ReplayBaseBoardProtocol {
    pub const BOARD_ID: u16 = 0x00;

    pub fn new() -> Self {
        Self::default()
    }
}

impl BoardProtocol for ReplayBaseBoardProtocol {
    fn node(&self) -> ProtocolNode {
        ProtocolNode {
            kind: ProtocolNodeKind::ReplayBaseBoard,
            id: Self::BOARD_ID,
        }
    }

    fn definitions(&self) -> &[ParamDefinition] {
        REPLAY_BASE_PARAMS
    }

    fn state(&mut self) -> &mut BoardAssemblerState {
        &mut self.state
    }
}

#[derive(Clone, Debug, Error, Eq, PartialEq)]
pub enum ReplayProtocolError {
    #[error("Replay encoder ID must be in 1..=7, got {0}")]
    InvalidEncoderId(u8),
    #[error("expected Replay encoder response CAN ID 0x{expected:03X}, got 0x{actual:03X}")]
    UnexpectedCanId { expected: u32, actual: u32 },
    #[error("Replay encoder response is too short: expected at least 6 bytes, got {0}")]
    InvalidPayloadLength(u8),
    #[error("expected Replay encoder position register 0x11, got 0x{0:02X}")]
    UnexpectedRegister(u8),
    #[error("failed to build Replay CAN frame: {0}")]
    InvalidFrame(String),
}

#[derive(Clone, Copy, Debug, Eq, PartialEq)]
pub struct ReplayEncoderProtocol {
    encoder_id: u8,
}

impl ReplayEncoderProtocol {
    pub fn new(encoder_id: u8) -> Result<Self, ReplayProtocolError> {
        if !(REPLAY_ENCODER_MIN_ID..=REPLAY_ENCODER_MAX_ID).contains(&encoder_id) {
            return Err(ReplayProtocolError::InvalidEncoderId(encoder_id));
        }
        Ok(Self { encoder_id })
    }

    pub fn encoder_id(self) -> u8 {
        self.encoder_id
    }

    pub fn position_request(self) -> Result<RawCanFrame, ReplayProtocolError> {
        RawCanFrame::new(
            u32::from(self.encoder_id),
            &[REPLAY_ENCODER_POSITION_REGISTER],
        )
        .map_err(ReplayProtocolError::InvalidFrame)
    }

    pub fn decode_position(self, frame: &RawCanFrame) -> Result<f64, ReplayProtocolError> {
        let expected_can_id = REPLAY_PARAM_RESPONSE_BIAS + u32::from(self.encoder_id);
        if frame.can_id != expected_can_id {
            return Err(ReplayProtocolError::UnexpectedCanId {
                expected: expected_can_id,
                actual: frame.can_id,
            });
        }
        if frame.can_dlc < 6 {
            return Err(ReplayProtocolError::InvalidPayloadLength(frame.can_dlc));
        }
        if frame.data[0] != REPLAY_ENCODER_POSITION_REGISTER {
            return Err(ReplayProtocolError::UnexpectedRegister(frame.data[0]));
        }
        let degrees =
            f32::from_le_bytes([frame.data[2], frame.data[3], frame.data[4], frame.data[5]]);
        Ok(f64::from(degrees).to_radians())
    }
}

pub fn is_replay_product_serial(value: &str) -> bool {
    value.trim().to_ascii_uppercase().starts_with("PB")
}

pub fn active_encoder_ids(arm_active: bool, e2_active: bool) -> Vec<u8> {
    let mut encoder_ids = Vec::with_capacity(REPLAY_ENCODER_MAX_ID as usize);
    if arm_active {
        encoder_ids.extend(REPLAY_ENCODER_MIN_ID..REPLAY_ENCODER_MAX_ID);
    }
    if e2_active {
        encoder_ids.push(REPLAY_ENCODER_MAX_ID);
    }
    encoder_ids
}

#[derive(Clone, Debug, PartialEq)]
pub struct ReplaySnapshot {
    pub required_encoder_ids: Vec<u8>,
    pub positions_rad: Vec<f64>,
    pub timestamp_micros: u128,
}

#[derive(Clone, Debug, Default, PartialEq)]
pub struct ReplayDiscoveredInstance {
    pub interface: String,
    pub board_id: Option<u32>,
    pub firmware_version: Option<String>,
    pub pcba_sn: Option<String>,
    pub product_sn: String,
}

#[derive(Debug, Default)]
pub struct ReplayProbeResult {
    pub instances: Vec<ReplayDiscoveredInstance>,
    pub warnings: Vec<WarningEvent>,
}

#[derive(Clone, Debug, Eq, PartialEq)]
pub struct ReplayProductSerialMatch {
    pub interface: String,
    pub product_sn: String,
}

#[derive(Debug, Default)]
pub struct ReplayProductSerialProbeResult {
    pub matches: Vec<ReplayProductSerialMatch>,
    pub warnings: Vec<WarningEvent>,
}

#[derive(Debug, Error)]
pub enum ReplayCanError {
    #[error("socket CAN error: {0}")]
    Io(#[from] SocketCanIoError),
    #[error("request error: {0}")]
    Request(#[from] RequestError),
    #[error("Replay poll error: {0}")]
    Poll(#[from] ReplayPollError),
    #[error("Replay protocol error: {0}")]
    Protocol(#[from] ReplayProtocolError),
    #[error("Replay CAN send did not complete within {0:?}")]
    SendTimeout(Duration),
}

#[derive(Debug)]
pub struct ReplayCanDevice {
    io: SocketCanIo,
}

impl ReplayCanDevice {
    pub fn open(interface: impl Into<String>) -> Result<Self, ReplayCanError> {
        Ok(Self {
            io: SocketCanIo::open(interface)?,
        })
    }

    pub fn interface(&self) -> &str {
        self.io.interface()
    }

    pub async fn poll_snapshot(
        &self,
        required_encoder_ids: Vec<u8>,
        timeout: Duration,
    ) -> Result<Option<ReplaySnapshot>, ReplayCanError> {
        let _ = self.io.drain_pending(256);
        let mut cycle = ReplayPollCycle::new(required_encoder_ids, Instant::now())?;
        for frame in cycle.request_frames()? {
            match tokio::time::timeout(timeout, self.io.send(&frame)).await {
                Ok(result) => result?,
                Err(_) => return Err(ReplayCanError::SendTimeout(timeout)),
            }
        }

        let deadline = tokio::time::Instant::now() + timeout;
        let receive = tokio::time::timeout_at(deadline, async {
            loop {
                let frame = self.io.recv().await?;
                if let Some(snapshot) = cycle.ingest(&frame, unix_timestamp_micros())? {
                    return Ok::<ReplaySnapshot, ReplayCanError>(snapshot);
                }
            }
        })
        .await;

        match receive {
            Ok(result) => result.map(Some),
            Err(_) => {
                let _ = self.io.drain_pending(256);
                Ok(None)
            }
        }
    }
}

pub async fn probe_replay_all(timeout: Duration) -> Result<ReplayProbeResult, ReplayCanError> {
    let interfaces = SocketCanIo::candidate_interfaces().map_err(SocketCanIoError::from)?;
    let mut result = ReplayProbeResult::default();
    for interface in interfaces {
        match probe_replay_interface(timeout, &interface).await {
            Ok((instance, warnings)) => {
                result.warnings.extend(warnings);
                if let Some(instance) = instance {
                    result.instances.push(instance);
                }
            }
            Err(error) => result.warnings.push(interface_warning(&interface, error)),
        }
    }
    Ok(result)
}

pub async fn probe_replay_product_serials(
    timeout: Duration,
) -> Result<ReplayProductSerialProbeResult, ReplayCanError> {
    let interfaces = SocketCanIo::candidate_interfaces().map_err(SocketCanIoError::from)?;
    let mut result = ReplayProductSerialProbeResult::default();
    for interface in interfaces {
        match probe_replay_product_serial_on_interface(timeout, &interface).await {
            Ok((product_sn, warnings)) => {
                result.warnings.extend(warnings);
                if let Some(product_sn) = product_sn.filter(|sn| is_replay_product_serial(sn)) {
                    result.matches.push(ReplayProductSerialMatch {
                        interface,
                        product_sn: product_sn.trim().to_owned(),
                    });
                }
            }
            Err(error) => result.warnings.push(interface_warning(&interface, error)),
        }
    }
    Ok(result)
}

async fn probe_replay_interface(
    timeout: Duration,
    interface: &str,
) -> Result<(Option<ReplayDiscoveredInstance>, Vec<WarningEvent>), ReplayCanError> {
    let io = SocketCanIo::open(interface.to_owned())?;
    let service = RequestService::new(timeout);
    let mut protocol = ReplayBaseBoardProtocol::new();
    let mut warnings = Vec::new();

    let product_sn = request_board_value(&service, &io, &mut protocol, "product_sn").await?;
    warnings.extend(product_sn.1);
    let Some(product_sn) = product_sn.0.and_then(param_string) else {
        return Ok((None, warnings));
    };
    let product_sn = product_sn.trim().to_owned();
    if !is_replay_product_serial(&product_sn) {
        return Ok((None, warnings));
    }

    let board_id = request_board_value(&service, &io, &mut protocol, "board_id").await?;
    let firmware_version =
        request_board_value(&service, &io, &mut protocol, "firmware_version").await?;
    let pcba_sn = request_board_value(&service, &io, &mut protocol, "pcba_sn").await?;
    warnings.extend(board_id.1);
    warnings.extend(firmware_version.1);
    warnings.extend(pcba_sn.1);

    Ok((
        Some(ReplayDiscoveredInstance {
            interface: interface.to_owned(),
            board_id: board_id.0.and_then(param_u32),
            firmware_version: firmware_version.0.map(|value| value.to_string()),
            pcba_sn: pcba_sn.0.and_then(param_string),
            product_sn,
        }),
        warnings,
    ))
}

async fn probe_replay_product_serial_on_interface(
    timeout: Duration,
    interface: &str,
) -> Result<(Option<String>, Vec<WarningEvent>), ReplayCanError> {
    let io = SocketCanIo::open(interface.to_owned())?;
    let service = RequestService::new(timeout);
    let mut protocol = ReplayBaseBoardProtocol::new();
    let (value, warnings) =
        request_board_value(&service, &io, &mut protocol, "product_sn").await?;
    Ok((value.and_then(param_string), warnings))
}

async fn request_board_value(
    service: &RequestService,
    io: &SocketCanIo,
    protocol: &mut ReplayBaseBoardProtocol,
    name: &str,
) -> Result<(Option<ParamValue>, Vec<WarningEvent>), ReplayCanError> {
    let frames = protocol
        .generate_param_get(name)
        .map_err(|error| ReplayProtocolError::InvalidFrame(error.to_string()))?;
    let outcome = service
        .exchange(io, &frames, |frame| {
            matching_param_response(protocol.inspect(frame), name)
        })
        .await?;
    Ok((param_value(&outcome, name), outcome.warnings))
}

fn param_value(outcome: &RequestOutcome, name: &str) -> Option<ParamValue> {
    outcome.decoded_frames.iter().find_map(|decoded| {
        let DecodedFrame::ParamResponse { values, .. } = decoded else {
            return None;
        };
        values.get(name).cloned()
    })
}

fn param_string(value: ParamValue) -> Option<String> {
    match value {
        ParamValue::String(value) => Some(value),
        _ => None,
    }
}

fn param_u32(value: ParamValue) -> Option<u32> {
    match value {
        ParamValue::U32(value) => Some(value),
        _ => None,
    }
}

#[cfg(test)]
mod request_tests {
    use super::{ReplayBaseBoardProtocol, param_value};
    use crate::request_service::RequestOutcome;
    use crate::types::{
        DecodedFrame, FrameKind, ParamValue, ProtocolNode, ProtocolNodeKind,
    };
    use std::collections::BTreeMap;

    #[test]
    fn replay_extraction_uses_requested_parameter_name() {
        let values = BTreeMap::from([
            ("board_id".to_owned(), ParamValue::U32(42)),
            (
                "product_sn".to_owned(),
                ParamValue::String("PB11C02532000180".to_owned()),
            ),
        ]);
        let outcome = RequestOutcome {
            raw_frames: Vec::new(),
            decoded_frames: vec![DecodedFrame::ParamResponse {
                node: ProtocolNode {
                    kind: ProtocolNodeKind::ReplayBaseBoard,
                    id: ReplayBaseBoardProtocol::BOARD_ID,
                },
                kind: FrameKind::GetParamResp,
                values,
            }],
            warnings: Vec::new(),
        };

        assert_eq!(
            param_value(&outcome, "product_sn"),
            Some(ParamValue::String("PB11C02532000180".to_owned()))
        );
        assert_eq!(
            param_value(&outcome, "missing"),
            None,
            "missing requested parameter must not fall back to another value"
        );
    }
}

fn interface_warning(interface: &str, error: ReplayCanError) -> WarningEvent {
    use crate::warnings::WarningKind;

    WarningEvent::new(
        WarningKind::InterfaceUnavailable,
        format!("skipped interface while probing AIRBOT Replay: {error}"),
    )
    .with_interface(interface.to_owned())
}

fn unix_timestamp_micros() -> u128 {
    SystemTime::now()
        .duration_since(UNIX_EPOCH)
        .unwrap_or_default()
        .as_micros()
}

#[derive(Clone, Debug, Error, Eq, PartialEq)]
pub enum ReplayPollError {
    #[error("Replay poll requires at least one encoder")]
    EmptyRequiredSet,
    #[error("Replay poll contains invalid encoder ID {0}")]
    InvalidEncoderId(u8),
    #[error("Replay poll contains duplicate required encoder ID {0}")]
    DuplicateRequiredEncoder(u8),
    #[error("received encoder {0} outside the active Replay poll set")]
    UnexpectedEncoder(u8),
    #[error("received duplicate Replay encoder {0} in one poll cycle")]
    DuplicateEncoder(u8),
    #[error(transparent)]
    Protocol(#[from] ReplayProtocolError),
}

#[derive(Debug)]
pub struct ReplayPollCycle {
    required_encoder_ids: Vec<u8>,
    positions_rad: BTreeMap<u8, f64>,
    started_at: Instant,
    completed_at_micros: Option<u128>,
}

impl ReplayPollCycle {
    pub fn new(
        mut required_encoder_ids: Vec<u8>,
        started_at: Instant,
    ) -> Result<Self, ReplayPollError> {
        if required_encoder_ids.is_empty() {
            return Err(ReplayPollError::EmptyRequiredSet);
        }
        let mut unique = BTreeSet::new();
        for encoder_id in &required_encoder_ids {
            if !(REPLAY_ENCODER_MIN_ID..=REPLAY_ENCODER_MAX_ID).contains(encoder_id) {
                return Err(ReplayPollError::InvalidEncoderId(*encoder_id));
            }
            if !unique.insert(*encoder_id) {
                return Err(ReplayPollError::DuplicateRequiredEncoder(*encoder_id));
            }
        }
        required_encoder_ids.sort_unstable();
        Ok(Self {
            required_encoder_ids,
            positions_rad: BTreeMap::new(),
            started_at,
            completed_at_micros: None,
        })
    }

    pub fn request_frames(&self) -> Result<Vec<RawCanFrame>, ReplayPollError> {
        self.required_encoder_ids
            .iter()
            .map(|encoder_id| {
                ReplayEncoderProtocol::new(*encoder_id)?
                    .position_request()
                    .map_err(ReplayPollError::from)
            })
            .collect()
    }

    pub fn ingest(
        &mut self,
        frame: &RawCanFrame,
        received_at_micros: u128,
    ) -> Result<Option<ReplaySnapshot>, ReplayPollError> {
        let Some(raw_encoder_id) = frame.can_id.checked_sub(REPLAY_PARAM_RESPONSE_BIAS) else {
            return Err(ReplayProtocolError::UnexpectedCanId {
                expected: REPLAY_PARAM_RESPONSE_BIAS + u32::from(self.required_encoder_ids[0]),
                actual: frame.can_id,
            }
            .into());
        };
        let encoder_id = u8::try_from(raw_encoder_id).map_err(|_| {
            ReplayProtocolError::UnexpectedCanId {
                expected: REPLAY_PARAM_RESPONSE_BIAS + u32::from(self.required_encoder_ids[0]),
                actual: frame.can_id,
            }
        })?;
        if !self.required_encoder_ids.contains(&encoder_id) {
            return Err(ReplayPollError::UnexpectedEncoder(encoder_id));
        }
        if self.positions_rad.contains_key(&encoder_id) {
            return Err(ReplayPollError::DuplicateEncoder(encoder_id));
        }
        let position_rad = ReplayEncoderProtocol::new(encoder_id)?.decode_position(frame)?;
        self.positions_rad.insert(encoder_id, position_rad);

        if self.positions_rad.len() == self.required_encoder_ids.len() {
            self.completed_at_micros = Some(received_at_micros);
            Ok(self.finish_if_complete())
        } else {
            Ok(None)
        }
    }

    pub fn finish_if_complete(&self) -> Option<ReplaySnapshot> {
        if self.positions_rad.len() != self.required_encoder_ids.len() {
            return None;
        }
        Some(ReplaySnapshot {
            required_encoder_ids: self.required_encoder_ids.clone(),
            positions_rad: self
                .required_encoder_ids
                .iter()
                .map(|encoder_id| self.positions_rad[encoder_id])
                .collect(),
            timestamp_micros: self.completed_at_micros?,
        })
    }

    pub fn is_expired(&self, now: Instant, timeout: Duration) -> bool {
        now.saturating_duration_since(self.started_at) >= timeout
    }
}

#[derive(Clone, Debug)]
pub struct ReplayLossWatchdog {
    timeout: Duration,
    active: bool,
    last_complete_or_activation: Option<Instant>,
}

impl ReplayLossWatchdog {
    pub fn new(timeout: Duration) -> Self {
        Self {
            timeout,
            active: false,
            last_complete_or_activation: None,
        }
    }

    pub fn set_active(&mut self, active: bool, now: Instant) {
        if active && !self.active {
            self.last_complete_or_activation = Some(now);
        }
        self.active = active;
        if !active {
            self.last_complete_or_activation = None;
        }
    }

    pub fn observe_complete(&mut self, now: Instant) {
        if self.active {
            self.last_complete_or_activation = Some(now);
        }
    }

    pub fn expired(&self, now: Instant) -> bool {
        self.active
            && self
                .last_complete_or_activation
                .is_some_and(|last| now.saturating_duration_since(last) >= self.timeout)
    }
}
