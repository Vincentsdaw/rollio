use crate::can::socketcan_io::{SocketCanIo, SocketCanIoError};
use crate::protocol::ProtocolError;
use crate::protocol::board::BoardProtocol;
use crate::protocol::board::play_base::PlayBaseBoardProtocol;
use crate::protocol::board::play_end::PlayEndBoardProtocol;
use crate::protocol::motor::MotorProtocol;
use crate::protocol::motor::dm::DmProtocol;
use crate::protocol::motor::od::OdProtocol;
use crate::replay::is_replay_product_serial;
use crate::request_service::{
    RequestError, RequestOutcome, RequestService, matching_param_response,
};
use crate::types::{DecodedFrame, DiscoveredInstance, MotorSoftwareVersion, ParamValue};
use crate::warnings::{WarningEvent, WarningKind};
use std::collections::BTreeMap;
use std::time::Duration;
use thiserror::Error;

#[derive(Debug, Error)]
pub enum ProbeError {
    #[error("I/O error: {0}")]
    IoStd(#[from] std::io::Error),
    #[error("socket CAN error: {0}")]
    Io(#[from] SocketCanIoError),
    #[error("request error: {0}")]
    Request(#[from] RequestError),
    #[error("protocol error: {0}")]
    Protocol(#[from] ProtocolError),
}

#[derive(Debug, Default)]
pub struct ProbeResult {
    pub instances: Vec<DiscoveredInstance>,
    pub warnings: Vec<WarningEvent>,
}

#[derive(Clone, Debug, Eq, PartialEq)]
pub struct ProductSerialMatch {
    pub interface: String,
    pub product_sn: String,
}

#[derive(Debug, Default)]
pub struct ProductSerialProbeResult {
    pub matches: Vec<ProductSerialMatch>,
    pub warnings: Vec<WarningEvent>,
}

#[derive(Clone, Copy, Debug, Eq, PartialEq)]
enum MotorProbeProtocol {
    Od,
    Dm,
}

#[derive(Clone, Copy, Debug, Eq, PartialEq)]
struct MotorProbeTarget {
    joint_id: u16,
    protocol: MotorProbeProtocol,
}

pub async fn probe_all(timeout: Duration) -> Result<ProbeResult, ProbeError> {
    let interfaces = SocketCanIo::candidate_interfaces()?;
    let mut result = ProbeResult::default();

    for interface in interfaces {
        match probe_interface(timeout, &interface).await {
            Ok((instance, warnings)) => {
                result.warnings.extend(warnings);
                if let Some(instance) = instance {
                    result.instances.push(instance);
                }
            }
            Err(err) => {
                // A failure while probing one interface (for example a
                // wired-but-unanswered CAN header whose TX queue never drains, or
                // an interface that disappeared mid-scan) must not abort discovery
                // of the remaining interfaces — most importantly the one carrying
                // the real device.
                result.warnings.push(
                    WarningEvent::new(
                        WarningKind::InterfaceUnavailable,
                        format!("skipped interface while probing: {err}"),
                    )
                    .with_interface(interface.clone()),
                );
            }
        }
    }

    Ok(result)
}

/// Scan every candidate SocketCAN interface and read only the AIRBOT base
/// board product serial. Unlike [`probe_all`], this does not query firmware,
/// end-effector, or motor metadata, so it is suitable for runtime identity
/// resolution immediately before opening the control client.
pub async fn probe_product_serials(
    timeout: Duration,
) -> Result<ProductSerialProbeResult, ProbeError> {
    let interfaces = SocketCanIo::candidate_interfaces()?;
    let mut result = ProductSerialProbeResult::default();

    for interface in interfaces {
        match probe_product_serial_on_interface(timeout, &interface).await {
            Ok((product_sn, warnings)) => {
                result.warnings.extend(warnings);
                if let Some(matched) = product_serial_match(&interface, product_sn) {
                    result.matches.push(matched);
                }
            }
            Err(error) => result.warnings.push(
                WarningEvent::new(
                    WarningKind::InterfaceUnavailable,
                    format!("skipped interface while reading product SN: {error}"),
                )
                .with_interface(interface),
            ),
        }
    }
    Ok(result)
}

async fn probe_product_serial_on_interface(
    timeout: Duration,
    interface: &str,
) -> Result<(Option<String>, Vec<WarningEvent>), ProbeError> {
    let io = SocketCanIo::open(interface.to_owned())?;
    let service = RequestService::new(timeout);
    let mut base = PlayBaseBoardProtocol::new();
    request_string(&service, &io, &mut base, "product_sn").await
}

fn product_serial_match(
    interface: &str,
    product_sn: Option<String>,
) -> Option<ProductSerialMatch> {
    let product_sn = product_sn?.trim().to_owned();
    if product_sn.is_empty() || is_replay_product_serial(&product_sn) {
        return None;
    }
    Some(ProductSerialMatch {
        interface: interface.to_owned(),
        product_sn,
    })
}

async fn probe_interface(
    timeout: Duration,
    interface: &str,
) -> Result<(Option<DiscoveredInstance>, Vec<WarningEvent>), ProbeError> {
    let io = SocketCanIo::open(interface.to_owned())?;
    let service = RequestService::new(timeout);
    let mut base = PlayBaseBoardProtocol::new();
    let mut end = PlayEndBoardProtocol::new();

    let identify = request_string(&service, &io, &mut base, "pcba_name").await?;
    let product_sn = request_string(&service, &io, &mut base, "product_sn").await?;
    let pcba_sn = request_string(&service, &io, &mut base, "pcba_sn").await?;
    let eef_type = request_u32(&service, &io, &mut end, "eef_type").await?;

    let mut warnings = Vec::new();
    warnings.extend(identify.1);
    warnings.extend(product_sn.1);
    warnings.extend(pcba_sn.1);
    warnings.extend(eef_type.1);

    let identified_as = identify.0;
    let product_sn = product_sn.0;
    let pcba_sn = pcba_sn.0;
    let mounted_eef = eef_type.0.map(map_eef_type);

    if product_sn
        .as_deref()
        .is_some_and(is_replay_product_serial)
    {
        return Ok((None, warnings));
    }

    let looks_like_airbot = identified_as
        .as_deref()
        .map(|value| {
            let normalized = value.to_ascii_lowercase();
            normalized.contains("arm-") || normalized.contains("airbot")
        })
        .unwrap_or(false);

    if !(looks_like_airbot || product_sn.is_some() || mounted_eef.is_some()) {
        return Ok((None, warnings));
    }

    let base_board_software_version =
        request_string(&service, &io, &mut base, "firmware_version").await?;
    let end_board_software_version =
        request_string(&service, &io, &mut end, "firmware_version").await?;
    let motor_software_versions =
        probe_motor_software_versions(&service, &io, mounted_eef.as_deref()).await?;

    warnings.extend(base_board_software_version.1);
    warnings.extend(end_board_software_version.1);
    warnings.extend(motor_software_versions.1);

    let base_board_software_version = base_board_software_version.0;
    let end_board_software_version = end_board_software_version.0;
    let motor_software_versions = motor_software_versions.0;

    let mut metadata = BTreeMap::new();
    if let Some(value) = identified_as.clone() {
        metadata.insert("identified_as".to_owned(), value);
    }
    if let Some(value) = mounted_eef.clone() {
        metadata.insert("mounted_eef".to_owned(), value);
    }
    if let Some(value) = base_board_software_version.clone() {
        metadata.insert("base_board_software_version".to_owned(), value);
    }
    if let Some(value) = end_board_software_version.clone() {
        metadata.insert("end_board_software_version".to_owned(), value);
    }

    let instance = DiscoveredInstance {
        interface: interface.to_owned(),
        identified_as,
        product_sn,
        pcba_sn,
        mounted_eef,
        base_board_software_version,
        end_board_software_version,
        motor_software_versions,
        metadata,
    };

    Ok((Some(instance), warnings))
}

async fn request_string<P: BoardProtocol>(
    service: &RequestService,
    io: &SocketCanIo,
    protocol: &mut P,
    name: &str,
) -> Result<(Option<String>, Vec<WarningEvent>), ProbeError> {
    let frames = protocol.generate_param_get(name)?;
    let outcome = service
        .exchange(io, &frames, |frame| {
            matching_param_response(protocol.inspect(frame), name)
        })
        .await?;
    Ok((extract_display_value(&outcome, name), outcome.warnings))
}

async fn request_motor_string<P: MotorProtocol>(
    service: &RequestService,
    io: &SocketCanIo,
    protocol: &mut P,
    name: &str,
) -> Result<(Option<String>, Vec<WarningEvent>), ProbeError> {
    let frames = protocol.generate_param_get(name)?;
    let outcome = service
        .exchange(io, &frames, |frame| {
            matching_param_response(protocol.inspect(frame), name)
        })
        .await?;
    Ok((extract_display_value(&outcome, name), outcome.warnings))
}

async fn request_u32<P: BoardProtocol>(
    service: &RequestService,
    io: &SocketCanIo,
    protocol: &mut P,
    name: &str,
) -> Result<(Option<u32>, Vec<WarningEvent>), ProbeError> {
    let frames = protocol.generate_param_get(name)?;
    let outcome = service
        .exchange(io, &frames, |frame| {
            matching_param_response(protocol.inspect(frame), name)
        })
        .await?;
    Ok((extract_u32(&outcome, name), outcome.warnings))
}

async fn probe_motor_software_versions(
    service: &RequestService,
    io: &SocketCanIo,
    mounted_eef: Option<&str>,
) -> Result<(Vec<MotorSoftwareVersion>, Vec<WarningEvent>), ProbeError> {
    let mut versions = Vec::new();
    let mut warnings = Vec::new();

    for target in motor_probe_targets(mounted_eef) {
        let (software_version, new_warnings) = match target.protocol {
            MotorProbeProtocol::Od => {
                let mut protocol = OdProtocol::new(target.joint_id);
                request_motor_string(service, io, &mut protocol, "fw_version").await?
            }
            MotorProbeProtocol::Dm => {
                let mut protocol = DmProtocol::new(target.joint_id);
                request_motor_string(service, io, &mut protocol, "fw_version").await?
            }
        };
        warnings.extend(new_warnings);
        versions.push(MotorSoftwareVersion {
            joint_id: target.joint_id,
            software_version,
        });
    }

    Ok((versions, warnings))
}

fn motor_probe_targets(mounted_eef: Option<&str>) -> Vec<MotorProbeTarget> {
    let mut targets = (1_u16..=3_u16)
        .map(|joint_id| MotorProbeTarget {
            joint_id,
            protocol: MotorProbeProtocol::Od,
        })
        .chain((4_u16..=6_u16).map(|joint_id| MotorProbeTarget {
            joint_id,
            protocol: MotorProbeProtocol::Dm,
        }))
        .collect::<Vec<_>>();

    match mounted_eef {
        Some("E2B") => targets.push(MotorProbeTarget {
            joint_id: 7,
            protocol: MotorProbeProtocol::Od,
        }),
        Some("G2") => targets.push(MotorProbeTarget {
            joint_id: 7,
            protocol: MotorProbeProtocol::Dm,
        }),
        Some("GT") => targets.push(MotorProbeTarget {
            joint_id: 9,
            protocol: MotorProbeProtocol::Od,
        }),
        _ => {}
    }

    targets
}

fn extract_display_value(outcome: &RequestOutcome, name: &str) -> Option<String> {
    outcome
        .decoded_frames
        .iter()
        .find_map(|decoded| match decoded {
            DecodedFrame::ParamResponse { values, .. } => match values.get(name) {
                None | Some(ParamValue::Empty) => None,
                Some(value) => Some(value.to_string()),
            },
            _ => None,
        })
}

fn extract_u32(outcome: &RequestOutcome, name: &str) -> Option<u32> {
    outcome
        .decoded_frames
        .iter()
        .find_map(|decoded| match decoded {
            DecodedFrame::ParamResponse { values, .. } => match values.get(name) {
                Some(ParamValue::U32(value)) => Some(*value),
                _ => None,
            },
            _ => None,
        })
}

fn map_eef_type(value: u32) -> String {
    match value {
        0x00 => "none".to_owned(),
        0x02 => "E2B".to_owned(),
        0x03 => "G2".to_owned(),
        _ => format!("unknown_{value:02X}"),
    }
}

#[cfg(test)]
mod tests {
    use super::{
        MotorProbeProtocol, MotorProbeTarget, extract_display_value, motor_probe_targets,
        product_serial_match,
    };
    use crate::protocol::board::BoardProtocol;
    use crate::protocol::board::play_base::PlayBaseBoardProtocol;
    use crate::request_service::{RequestOutcome, matching_param_response};
    use crate::types::{
        DecodedFrame, FrameKind, ParamValue, ProtocolNode, ProtocolNodeKind, RawCanFrame,
    };
    use std::collections::BTreeMap;

    fn board_string_segment(param_id: u8, index: u8, bytes: [u8; 4]) -> RawCanFrame {
        RawCanFrame::new(
            0x100,
            &[
                param_id, index, bytes[0], bytes[1], bytes[2], bytes[3],
            ],
        )
        .expect("valid board string response")
    }

    #[test]
    fn extract_display_value_handles_strings() {
        let mut values = BTreeMap::new();
        values.insert(
            "firmware_version".to_owned(),
            ParamValue::String("1.2.3".to_owned()),
        );
        let outcome = RequestOutcome {
            raw_frames: Vec::new(),
            decoded_frames: vec![DecodedFrame::ParamResponse {
                node: ProtocolNode {
                    kind: ProtocolNodeKind::PlayBaseBoard,
                    id: 0x100,
                },
                kind: FrameKind::GetParamResp,
                values,
            }],
            warnings: Vec::new(),
        };

        assert_eq!(
            extract_display_value(&outcome, "firmware_version").as_deref(),
            Some("1.2.3")
        );
    }

    #[test]
    fn extract_display_value_formats_bytes4() {
        let mut values = BTreeMap::new();
        values.insert(
            "firmware_version".to_owned(),
            ParamValue::Bytes4([0x01, 0x02, 0x03, 0x04]),
        );
        let outcome = RequestOutcome {
            raw_frames: Vec::new(),
            decoded_frames: vec![DecodedFrame::ParamResponse {
                node: ProtocolNode {
                    kind: ProtocolNodeKind::PlayBaseBoard,
                    id: 0x100,
                },
                kind: FrameKind::GetParamResp,
                values,
            }],
            warnings: Vec::new(),
        };

        assert_eq!(
            extract_display_value(&outcome, "firmware_version").as_deref(),
            Some("01 02 03 04")
        );
    }

    #[test]
    fn matching_response_ignores_competing_requests_and_unrelated_replies() {
        let mut protocol = PlayBaseBoardProtocol::new();
        let competing_request = protocol
            .generate_param_get("product_sn")
            .expect("known parameter")
            .remove(0);
        assert!(
            matching_param_response(protocol.inspect(&competing_request), "product_sn").is_none(),
            "another socket's outbound request must not complete this request"
        );

        for (index, bytes) in [*b"DZ23", *b"LS00", *b"2617", *b"1617"]
            .into_iter()
            .enumerate()
        {
            let frame = board_string_segment(0x03, (index + 1) as u8, bytes);
            assert!(
                matching_param_response(protocol.inspect(&frame), "product_sn").is_none(),
                "a complete pcba_sn response must not satisfy product_sn"
            );
        }

        let mut matched = None;
        for (index, bytes) in [*b"PZ25", *b"C024", *b"0200", *b"0244"]
            .into_iter()
            .enumerate()
        {
            let frame = board_string_segment(0x04, (index + 1) as u8, bytes);
            let decoded = matching_param_response(protocol.inspect(&frame), "product_sn");
            if index < 3 {
                assert!(decoded.is_none(), "partial serial must not complete");
            } else {
                matched = decoded;
            }
        }

        let DecodedFrame::ParamResponse { values, .. } =
            matched.expect("fourth product_sn segment completes request")
        else {
            panic!("expected product_sn response");
        };
        assert_eq!(
            values.get("product_sn"),
            Some(&ParamValue::String("PZ25C02402000244".to_owned()))
        );
    }

    #[test]
    fn matching_response_accepts_interleaved_duplicate_serial_replies() {
        let mut protocol = PlayBaseBoardProtocol::new();
        let mut matched = Vec::new();

        for (index, bytes) in [*b"PZ25", *b"C024", *b"0200", *b"0244"]
            .into_iter()
            .enumerate()
        {
            for _ in 0..2 {
                let frame = board_string_segment(0x04, (index + 1) as u8, bytes);
                if let Some(decoded) =
                    matching_param_response(protocol.inspect(&frame), "product_sn")
                {
                    matched.push(decoded);
                }
            }
        }

        assert_eq!(matched.len(), 1);
        let DecodedFrame::ParamResponse { values, .. } = &matched[0] else {
            panic!("expected product_sn response");
        };
        assert_eq!(
            values.get("product_sn"),
            Some(&ParamValue::String("PZ25C02402000244".to_owned()))
        );
    }

    #[test]
    fn motor_probe_targets_include_arm_motors_and_eef_motor_when_present() {
        let targets = motor_probe_targets(Some("G2"));

        assert_eq!(targets.len(), 7);
        assert_eq!(
            targets[0],
            MotorProbeTarget {
                joint_id: 1,
                protocol: MotorProbeProtocol::Od,
            }
        );
        assert_eq!(
            targets[6],
            MotorProbeTarget {
                joint_id: 7,
                protocol: MotorProbeProtocol::Dm,
            }
        );
    }

    #[test]
    fn product_serial_match_trims_and_rejects_blank_serials() {
        let matched = product_serial_match("can2", Some("  PZ123  ".to_owned()))
            .expect("non-empty serial should match");
        assert_eq!(matched.interface, "can2");
        assert_eq!(matched.product_sn, "PZ123");
        assert!(
            product_serial_match("can4", Some("PB11C02532000180".to_owned())).is_none(),
            "AIRBOT Replay serials must not be claimed by AIRBOT Play discovery"
        );
        assert!(product_serial_match("can3", Some("  ".to_owned())).is_none());
        assert!(product_serial_match("can3", None).is_none());
    }
}
