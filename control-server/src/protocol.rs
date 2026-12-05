//! WebSocket protocol for the control plane.
//!
//! The control server exchanges only JSON text messages with the UI:
//! - Inbound (UI → server): `{"type":"command","action":"...", ...}`
//!   - `setup_*` actions are forwarded verbatim onto the iceoryx2
//!     `SetupCommandMessage` service.
//!   - `episode_*` actions are translated into [`EpisodeCommand`].
//! - Outbound (server → UI): forwarded JSON state snapshots/events that
//!   originate on iceoryx2 (`setup_state`, `episode_status`, `episode_ready`,
//!   `episode_stored`, `episode_kept`, `episode_discarded`, `backpressure`).

use rollio_types::messages::{
    BackpressureEvent, DataloopConfigRequest, EpisodeCommand, EpisodeExtraParams,
    EpisodeExtraParamsRequest, EpisodeReady, EpisodeStatus, EpisodeStored,
};
use serde::{Deserialize, Serialize};
use serde_json::json;

#[derive(Debug, Deserialize)]
pub struct Command {
    #[serde(rename = "type")]
    pub msg_type: String,
    pub action: String,
}

pub fn decode_command(text: &str) -> Option<Command> {
    let cmd: Command = serde_json::from_str(text).ok()?;
    if cmd.msg_type == "command" {
        Some(cmd)
    } else {
        None
    }
}

pub fn decode_episode_command(action: &str) -> Option<EpisodeCommand> {
    match action {
        "episode_trigger" => Some(EpisodeCommand::Trigger),
        "episode_abort" => Some(EpisodeCommand::Abort),
        _ => None,
    }
}

pub fn decode_episode_extra_params_request(text: &str) -> Option<EpisodeExtraParamsRequest> {
    let value: serde_json::Value = serde_json::from_str(text).ok()?;
    let action = value.get("action")?.as_str()?;
    let request = match action {
        "episode_extra_params_get" => json!({ "action": "get" }),
        "episode_extra_params_replace" => {
            let base_revision = value.get("base_revision")?.as_u64()?;
            let params_value = value.get("params")?.clone();
            let params: EpisodeExtraParams = serde_json::from_value(params_value).ok()?;
            json!({
                "action": "replace",
                "base_revision": base_revision,
                "params": params,
            })
        }
        _ => return None,
    };
    EpisodeExtraParamsRequest::try_new(&request.to_string()).ok()
}

pub fn decode_dataloop_config_request(text: &str) -> Option<DataloopConfigRequest> {
    let value: serde_json::Value = serde_json::from_str(text).ok()?;
    let action = value.get("action")?.as_str()?;
    let request = match action {
        "dataloop_config_get" => json!({ "action": "get" }),
        "dataloop_config_check" => {
            let mut request = json!({ "action": "check" });
            if let Some(host) = value.get("host").and_then(|value| value.as_str()) {
                request["host"] = json!(host);
            }
            if let Some(project_id) = value.get("project_id").and_then(|value| value.as_str()) {
                request["project_id"] = json!(project_id);
            }
            if let Some(access_key) = value.get("access_key").and_then(|value| value.as_str()) {
                request["access_key"] = json!(access_key);
            }
            if let Some(clear_access_key) = value
                .get("clear_access_key")
                .and_then(|value| value.as_bool())
            {
                request["clear_access_key"] = json!(clear_access_key);
            }
            request
        }
        "dataloop_config_replace" => {
            let base_revision = value.get("base_revision")?.as_u64()?;
            let host = value.get("host")?.as_str()?;
            let project_id = value.get("project_id")?.as_str()?;
            let access_key = value.get("access_key").and_then(|value| value.as_str());
            let clear_access_key = value
                .get("clear_access_key")
                .and_then(|value| value.as_bool())
                .unwrap_or(false);
            let mut request = json!({
                "action": "replace",
                "base_revision": base_revision,
                "host": host,
                "project_id": project_id,
                "clear_access_key": clear_access_key,
            });
            if let Some(access_key) = access_key {
                request["access_key"] = json!(access_key);
            }
            request
        }
        _ => return None,
    };
    DataloopConfigRequest::try_new(&request.to_string()).ok()
}

#[derive(Serialize)]
struct EpisodeStatusJson {
    #[serde(rename = "type")]
    msg_type: &'static str,
    state: &'static str,
    episode_count: u32,
    elapsed_ms: u64,
}

pub fn encode_episode_status(status: &EpisodeStatus) -> String {
    serde_json::to_string(&EpisodeStatusJson {
        msg_type: "episode_status",
        state: status.state.as_str(),
        episode_count: status.episode_count,
        elapsed_ms: status.elapsed_ms,
    })
    .unwrap_or_default()
}

#[derive(Serialize)]
struct EpisodeReadyJson {
    #[serde(rename = "type")]
    msg_type: &'static str,
    episode_index: u32,
}

pub fn encode_episode_ready(event: &EpisodeReady) -> String {
    serde_json::to_string(&EpisodeReadyJson {
        msg_type: "episode_ready",
        episode_index: event.episode_index,
    })
    .unwrap_or_default()
}

#[derive(Serialize)]
struct EpisodeStoredJson<'a> {
    #[serde(rename = "type")]
    msg_type: &'static str,
    episode_index: u32,
    dataset_episode_index: u32,
    output_path: &'a str,
}

pub fn encode_episode_stored(event: &EpisodeStored) -> String {
    serde_json::to_string(&EpisodeStoredJson {
        msg_type: "episode_stored",
        episode_index: event.episode_index,
        dataset_episode_index: event.dataset_episode_index,
        output_path: event.output_path.as_str(),
    })
    .unwrap_or_default()
}

#[derive(Serialize)]
struct EpisodeOutcomeJson {
    #[serde(rename = "type")]
    msg_type: &'static str,
    episode_index: u32,
}

/// `ControlEvent::EpisodeKeep` → the episode the operator chose to save.
/// Distinct from `episode_stored`, which only fires once storage finishes.
pub fn encode_episode_kept(episode_index: u32) -> String {
    serde_json::to_string(&EpisodeOutcomeJson {
        msg_type: "episode_kept",
        episode_index,
    })
    .unwrap_or_default()
}

/// `ControlEvent::EpisodeDiscard` → the episode the operator aborted. This is
/// the only signal the UI gets for a discard; no `episode_stored` follows.
pub fn encode_episode_discarded(episode_index: u32) -> String {
    serde_json::to_string(&EpisodeOutcomeJson {
        msg_type: "episode_discarded",
        episode_index,
    })
    .unwrap_or_default()
}

#[derive(Serialize)]
struct BackpressureJson<'a> {
    #[serde(rename = "type")]
    msg_type: &'static str,
    process_id: &'a str,
    queue_name: &'a str,
}

pub fn encode_backpressure(event: &BackpressureEvent) -> String {
    serde_json::to_string(&BackpressureJson {
        msg_type: "backpressure",
        process_id: event.process_id.as_str(),
        queue_name: event.queue_name.as_str(),
    })
    .unwrap_or_default()
}

#[cfg(test)]
mod tests {
    use super::*;
    use rollio_types::messages::{EpisodeState, FixedString256, FixedString64};

    #[test]
    fn decode_setup_command_passes_through() {
        let cmd = decode_command(
            r#"{"type":"command","action":"setup_toggle_identify","name":"camera_top"}"#,
        )
        .expect("setup command should decode");
        assert_eq!(cmd.action, "setup_toggle_identify");
    }

    #[test]
    fn decode_episode_command_recognizes_trigger_and_abort() {
        assert_eq!(
            decode_episode_command("episode_trigger"),
            Some(EpisodeCommand::Trigger)
        );
        assert_eq!(
            decode_episode_command("episode_abort"),
            Some(EpisodeCommand::Abort)
        );
        assert_eq!(decode_episode_command("episode_start"), None);
        assert_eq!(decode_episode_command("setup_next_step"), None);
    }

    #[test]
    fn decode_episode_extra_params_preserves_scalar_values() {
        let request = decode_episode_extra_params_request(
            r#"{"type":"command","action":"episode_extra_params_replace","base_revision":3,"params":{"person_id":1,"scene":"bin"}} "#,
        )
        .expect("extra params request should decode");
        let value: serde_json::Value =
            serde_json::from_str(request.as_str()).expect("request should be json");
        assert_eq!(value["action"], "replace");
        assert_eq!(value["base_revision"], 3);
        assert_eq!(value["params"]["person_id"], 1);
        assert_eq!(value["params"]["scene"], "bin");
    }

    #[test]
    fn decode_dataloop_config_replace_omits_missing_secret() {
        let request = decode_dataloop_config_request(
            r#"{"type":"command","action":"dataloop_config_replace","base_revision":3,"host":"https://dl.example","project_id":"p1","clear_access_key":false}"#,
        )
        .expect("dataloop config request should decode");
        let value: serde_json::Value =
            serde_json::from_str(request.as_str()).expect("request should be json");
        assert_eq!(value["action"], "replace");
        assert_eq!(value["base_revision"], 3);
        assert_eq!(value["host"], "https://dl.example");
        assert_eq!(value["project_id"], "p1");
        assert_eq!(value.get("access_key"), None);
    }

    #[test]
    fn decode_dataloop_config_check_preserves_transient_fields() {
        let request = decode_dataloop_config_request(
            r#"{"type":"command","action":"dataloop_config_check","host":"https://draft.example","project_id":"draft","access_key":"secret"}"#,
        )
        .expect("dataloop config check should decode");
        let value: serde_json::Value =
            serde_json::from_str(request.as_str()).expect("request should be json");
        assert_eq!(value["action"], "check");
        assert_eq!(value["host"], "https://draft.example");
        assert_eq!(value["project_id"], "draft");
        assert_eq!(value["access_key"], "secret");
    }

    #[test]
    fn encode_episode_status_uses_expected_json_shape() {
        let json = encode_episode_status(&EpisodeStatus {
            state: EpisodeState::Recording,
            episode_count: 3,
            elapsed_ms: 1_234,
        });
        let value: serde_json::Value =
            serde_json::from_str(&json).expect("episode status should be valid JSON");
        assert_eq!(value["type"], "episode_status");
        assert_eq!(value["state"], "recording");
        assert_eq!(value["episode_count"], 3);
        assert_eq!(value["elapsed_ms"], 1_234);
    }

    #[test]
    fn encode_episode_ready_uses_expected_json_shape() {
        let json = encode_episode_ready(&EpisodeReady {
            episode_index: 7,
            staging_dir: FixedString256::new("/dev/shm/rollio/episode_000007"),
        });
        let value: serde_json::Value =
            serde_json::from_str(&json).expect("episode ready should be valid JSON");
        assert_eq!(value["type"], "episode_ready");
        assert_eq!(value["episode_index"], 7);
        assert_eq!(value.get("staging_dir"), None);
    }

    #[test]
    fn encode_episode_stored_uses_expected_json_shape() {
        let json = encode_episode_stored(&EpisodeStored {
            episode_index: 7,
            dataset_episode_index: 3,
            output_path: FixedString256::new("/data/output/episode_000007"),
        });
        let value: serde_json::Value =
            serde_json::from_str(&json).expect("episode stored should be valid JSON");
        assert_eq!(value["type"], "episode_stored");
        assert_eq!(value["episode_index"], 7);
        assert_eq!(value["dataset_episode_index"], 3);
        assert_eq!(value["output_path"], "/data/output/episode_000007");
    }

    #[test]
    fn encode_episode_kept_uses_expected_json_shape() {
        let value: serde_json::Value =
            serde_json::from_str(&encode_episode_kept(7)).expect("episode kept should be JSON");
        assert_eq!(value["type"], "episode_kept");
        assert_eq!(value["episode_index"], 7);
    }

    #[test]
    fn encode_episode_discarded_uses_expected_json_shape() {
        let value: serde_json::Value = serde_json::from_str(&encode_episode_discarded(7))
            .expect("episode discarded should be JSON");
        assert_eq!(value["type"], "episode_discarded");
        assert_eq!(value["episode_index"], 7);
    }

    #[test]
    fn encode_backpressure_uses_expected_json_shape() {
        let event = BackpressureEvent {
            process_id: FixedString64::new("encoder.camera_top.color"),
            queue_name: FixedString64::new("frame_queue"),
        };
        let json = encode_backpressure(&event);
        let value: serde_json::Value =
            serde_json::from_str(&json).expect("backpressure should be valid JSON");
        assert_eq!(value["type"], "backpressure");
        assert_eq!(value["process_id"], "encoder.camera_top.color");
        assert_eq!(value["queue_name"], "frame_queue");
    }
}
