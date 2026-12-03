//! iceoryx2 transport for the control server.
//!
//! Owns one iceoryx2 [`Node`] plus per-role publishers/subscribers. The poll
//! loop drains each subscriber and pushes JSON snapshots into the broadcast
//! channel; outgoing UI commands are pushed onto the matching publisher.

use iceoryx2::node::NodeWaitFailure;
use iceoryx2::prelude::*;
use rollio_bus::{
    BACKPRESSURE_MAX_NODES, BACKPRESSURE_MAX_PUBLISHERS, BACKPRESSURE_MAX_SUBSCRIBERS,
    BACKPRESSURE_SERVICE, CONTROL_EVENTS_MAX_NODES, CONTROL_EVENTS_MAX_PUBLISHERS,
    CONTROL_EVENTS_MAX_SUBSCRIBERS, CONTROL_EVENTS_SERVICE, DATALOOP_CONFIG_MAX_CLIENTS,
    DATALOOP_CONFIG_MAX_NODES, DATALOOP_CONFIG_MAX_SERVERS, DATALOOP_CONFIG_SERVICE,
    EPISODE_COMMAND_SERVICE, EPISODE_EXTRA_PARAMS_MAX_CLIENTS, EPISODE_EXTRA_PARAMS_MAX_NODES,
    EPISODE_EXTRA_PARAMS_MAX_SERVERS, EPISODE_EXTRA_PARAMS_SERVICE, EPISODE_LIFECYCLE_MAX_NODES,
    EPISODE_LIFECYCLE_MAX_PUBLISHERS, EPISODE_LIFECYCLE_MAX_SUBSCRIBERS, EPISODE_READY_SERVICE,
    EPISODE_STATUS_SERVICE, EPISODE_STORED_SERVICE, SETUP_COMMAND_SERVICE, SETUP_STATE_SERVICE,
    STATE_BUFFER, STATE_MAX_NODES, STATE_MAX_PUBLISHERS, STATE_MAX_SUBSCRIBERS,
    TELEOP_STATUS_SERVICE,
};
use rollio_types::messages::{
    BackpressureEvent, ControlEvent, DataloopConfigRequest, DataloopConfigResponse, EpisodeCommand,
    EpisodeExtraParamsRequest, EpisodeExtraParamsResponse, EpisodeReady, EpisodeStatus,
    EpisodeStored, SetupCommandMessage, SetupStateMessage, TeleopStatusMessage,
};
use std::error::Error;
use std::sync::atomic::{AtomicBool, Ordering};
use std::sync::mpsc;
use std::sync::Arc;
use std::time::Duration;

use crate::protocol;
use crate::{
    update_latest_snapshot, ControlServerRole, LatestSnapshots, OutboundMessage, UiCommand,
};

pub fn run_poll_loop(
    role: ControlServerRole,
    dataloop_config_enabled: bool,
    command_rx: mpsc::Receiver<UiCommand>,
    outbound_tx: tokio::sync::broadcast::Sender<OutboundMessage>,
    latest_snapshot: LatestSnapshots,
    shutdown: Arc<AtomicBool>,
) -> Result<(), Box<dyn Error>> {
    let node = NodeBuilder::new()
        .signal_handling_mode(SignalHandlingMode::Disabled)
        .create::<ipc::Service>()?;

    // The control server subscribes to CONTROL_EVENTS_SERVICE only in the
    // Collect role, and only to forward the EpisodeKeep/EpisodeDiscard outcome
    // to the UI so it can tell "saved" from "discarded" (discard produces no
    // episode_stored, so without this the UI sees nothing). It deliberately
    // ignores ControlEvent::Shutdown on that bus: that signal stops the
    // *preview runtime* (visualizer + identify-target device) on every identify
    // swap, and acting on it would tear the long-lived control plane down with
    // each swap (root cause of the 8d351b debug session). Lifecycle stays owned
    // by SIGTERM/SIGINT in `lib.rs`.
    let mut role_io = RoleIo::new(&node, role, dataloop_config_enabled)?;

    log::info!("control server iceoryx2 poll loop started ({role:?})");

    while !shutdown.load(Ordering::Relaxed) {
        for cmd in command_rx.try_iter() {
            if let Some(json) = role_io.publish_command(cmd, &node)? {
                update_latest_snapshot(&latest_snapshot, &json);
                let _ = outbound_tx.send(OutboundMessage::new(json));
            }
        }

        role_io.poll_once(&outbound_tx, &latest_snapshot)?;

        match node.wait(Duration::from_millis(2)) {
            Ok(()) => {}
            Err(NodeWaitFailure::Interrupt | NodeWaitFailure::TerminationRequest) => {
                log::info!("control server poll loop interrupted by shutdown signal");
                break;
            }
        }
    }

    log::info!("control server iceoryx2 poll loop stopped");
    Ok(())
}

// Setup holds two IPC ports; Collect holds seven (subscribers + clients). The
// size gap is inherent to the role split, and there is exactly one RoleIo per
// process lifetime — boxing the ports would add noise for no real benefit.
#[allow(clippy::large_enum_variant)]
enum RoleIo {
    Setup {
        state_subscriber:
            iceoryx2::port::subscriber::Subscriber<ipc::Service, SetupStateMessage, ()>,
        command_publisher:
            iceoryx2::port::publisher::Publisher<ipc::Service, SetupCommandMessage, ()>,
    },
    Collect {
        teleop_subscriber:
            iceoryx2::port::subscriber::Subscriber<ipc::Service, TeleopStatusMessage, ()>,
        status_subscriber: iceoryx2::port::subscriber::Subscriber<ipc::Service, EpisodeStatus, ()>,
        ready_subscriber: iceoryx2::port::subscriber::Subscriber<ipc::Service, EpisodeReady, ()>,
        stored_subscriber: iceoryx2::port::subscriber::Subscriber<ipc::Service, EpisodeStored, ()>,
        backpressure_subscriber:
            iceoryx2::port::subscriber::Subscriber<ipc::Service, BackpressureEvent, ()>,
        control_events_subscriber:
            iceoryx2::port::subscriber::Subscriber<ipc::Service, ControlEvent, ()>,
        command_publisher: iceoryx2::port::publisher::Publisher<ipc::Service, EpisodeCommand, ()>,
        extra_params_client: iceoryx2::port::client::Client<
            ipc::Service,
            EpisodeExtraParamsRequest,
            (),
            EpisodeExtraParamsResponse,
            (),
        >,
        dataloop_config_client: Option<
            iceoryx2::port::client::Client<
                ipc::Service,
                DataloopConfigRequest,
                (),
                DataloopConfigResponse,
                (),
            >,
        >,
    },
}

impl RoleIo {
    fn new(
        node: &Node<ipc::Service>,
        role: ControlServerRole,
        dataloop_config_enabled: bool,
    ) -> Result<Self, Box<dyn Error>> {
        match role {
            ControlServerRole::Setup => {
                let state_service_name: ServiceName = SETUP_STATE_SERVICE.try_into()?;
                let state_service = node
                    .service_builder(&state_service_name)
                    .publish_subscribe::<SetupStateMessage>()
                    .open_or_create()?;
                let state_subscriber = state_service.subscriber_builder().create()?;

                let command_service_name: ServiceName = SETUP_COMMAND_SERVICE.try_into()?;
                let command_service = node
                    .service_builder(&command_service_name)
                    .publish_subscribe::<SetupCommandMessage>()
                    .open_or_create()?;
                let command_publisher = command_service.publisher_builder().create()?;

                Ok(Self::Setup {
                    state_subscriber,
                    command_publisher,
                })
            }
            ControlServerRole::Collect => {
                let teleop_name: ServiceName = TELEOP_STATUS_SERVICE.try_into()?;
                let teleop_subscriber = node
                    .service_builder(&teleop_name)
                    .publish_subscribe::<TeleopStatusMessage>()
                    .subscriber_max_buffer_size(STATE_BUFFER)
                    .max_publishers(STATE_MAX_PUBLISHERS)
                    .max_subscribers(STATE_MAX_SUBSCRIBERS)
                    .max_nodes(STATE_MAX_NODES)
                    .open_or_create()?
                    .subscriber_builder()
                    .create()?;
                let status_service_name: ServiceName = EPISODE_STATUS_SERVICE.try_into()?;
                let status_service = node
                    .service_builder(&status_service_name)
                    .publish_subscribe::<EpisodeStatus>()
                    .open_or_create()?;
                let status_subscriber = status_service.subscriber_builder().create()?;

                let ready_service_name: ServiceName = EPISODE_READY_SERVICE.try_into()?;
                let ready_service = node
                    .service_builder(&ready_service_name)
                    .publish_subscribe::<EpisodeReady>()
                    .max_publishers(EPISODE_LIFECYCLE_MAX_PUBLISHERS)
                    .max_subscribers(EPISODE_LIFECYCLE_MAX_SUBSCRIBERS)
                    .max_nodes(EPISODE_LIFECYCLE_MAX_NODES)
                    .open_or_create()?;
                let ready_subscriber = ready_service.subscriber_builder().create()?;

                let stored_service_name: ServiceName = EPISODE_STORED_SERVICE.try_into()?;
                let stored_service = node
                    .service_builder(&stored_service_name)
                    .publish_subscribe::<EpisodeStored>()
                    .max_publishers(EPISODE_LIFECYCLE_MAX_PUBLISHERS)
                    .max_subscribers(EPISODE_LIFECYCLE_MAX_SUBSCRIBERS)
                    .max_nodes(EPISODE_LIFECYCLE_MAX_NODES)
                    .open_or_create()?;
                let stored_subscriber = stored_service.subscriber_builder().create()?;

                let backpressure_service_name: ServiceName = BACKPRESSURE_SERVICE.try_into()?;
                let backpressure_service = node
                    .service_builder(&backpressure_service_name)
                    .publish_subscribe::<BackpressureEvent>()
                    .max_publishers(BACKPRESSURE_MAX_PUBLISHERS)
                    .max_subscribers(BACKPRESSURE_MAX_SUBSCRIBERS)
                    .max_nodes(BACKPRESSURE_MAX_NODES)
                    .open_or_create()?;
                let backpressure_subscriber = backpressure_service.subscriber_builder().create()?;

                // Subscribe to the fan-out control bus purely to relay the
                // episode outcome (kept vs discarded) to the UI. Capacity caps
                // must match every other opener (controller/visualizer), or
                // `open_or_create` rejects the mismatch. Shutdown events are
                // ignored in `poll_once` — see the note in `run_poll_loop`.
                let control_events_service_name: ServiceName = CONTROL_EVENTS_SERVICE.try_into()?;
                let control_events_service = node
                    .service_builder(&control_events_service_name)
                    .publish_subscribe::<ControlEvent>()
                    .max_publishers(CONTROL_EVENTS_MAX_PUBLISHERS)
                    .max_subscribers(CONTROL_EVENTS_MAX_SUBSCRIBERS)
                    .max_nodes(CONTROL_EVENTS_MAX_NODES)
                    .open_or_create()?;
                let control_events_subscriber =
                    control_events_service.subscriber_builder().create()?;

                let command_service_name: ServiceName = EPISODE_COMMAND_SERVICE.try_into()?;
                let command_service = node
                    .service_builder(&command_service_name)
                    .publish_subscribe::<EpisodeCommand>()
                    .open_or_create()?;
                let command_publisher = command_service.publisher_builder().create()?;

                let extra_params_service_name: ServiceName =
                    EPISODE_EXTRA_PARAMS_SERVICE.try_into()?;
                let extra_params_service = node
                    .service_builder(&extra_params_service_name)
                    .request_response::<EpisodeExtraParamsRequest, EpisodeExtraParamsResponse>()
                    .max_clients(EPISODE_EXTRA_PARAMS_MAX_CLIENTS)
                    .max_servers(EPISODE_EXTRA_PARAMS_MAX_SERVERS)
                    .max_nodes(EPISODE_EXTRA_PARAMS_MAX_NODES)
                    .max_active_requests_per_client(1)
                    .max_response_buffer_size(1)
                    .open_or_create()?;
                let extra_params_client = extra_params_service.client_builder().create()?;

                let dataloop_config_client = if dataloop_config_enabled {
                    let dataloop_config_service_name: ServiceName =
                        DATALOOP_CONFIG_SERVICE.try_into()?;
                    let dataloop_config_service = node
                        .service_builder(&dataloop_config_service_name)
                        .request_response::<DataloopConfigRequest, DataloopConfigResponse>()
                        .max_clients(DATALOOP_CONFIG_MAX_CLIENTS)
                        .max_servers(DATALOOP_CONFIG_MAX_SERVERS)
                        .max_nodes(DATALOOP_CONFIG_MAX_NODES)
                        .max_active_requests_per_client(1)
                        .max_response_buffer_size(1)
                        .open_or_create()?;
                    Some(dataloop_config_service.client_builder().create()?)
                } else {
                    None
                };

                Ok(Self::Collect {
                    teleop_subscriber,
                    status_subscriber,
                    ready_subscriber,
                    stored_subscriber,
                    backpressure_subscriber,
                    control_events_subscriber,
                    command_publisher,
                    extra_params_client,
                    dataloop_config_client,
                })
            }
        }
    }

    fn publish_command(
        &self,
        command: UiCommand,
        node: &Node<ipc::Service>,
    ) -> Result<Option<String>, Box<dyn Error>> {
        match (self, command) {
            (
                Self::Setup {
                    command_publisher, ..
                },
                UiCommand::Setup(payload),
            ) => {
                command_publisher.send_copy(SetupCommandMessage::new(&payload))?;
                Ok(None)
            }
            (
                Self::Collect {
                    command_publisher, ..
                },
                UiCommand::Episode(cmd),
            ) => {
                command_publisher.send_copy(cmd)?;
                Ok(None)
            }
            (
                Self::Collect {
                    extra_params_client,
                    ..
                },
                UiCommand::EpisodeExtraParams(request),
            ) => {
                let response = send_extra_params_request(node, extra_params_client, request)?;
                Ok(Some(response.as_str().to_owned()))
            }
            (
                Self::Collect {
                    dataloop_config_client,
                    ..
                },
                UiCommand::DataloopConfig(request),
            ) => {
                let Some(client) = dataloop_config_client else {
                    return Ok(Some(dataloop_config_disabled_state()));
                };
                let response = send_dataloop_config_request(node, client, request)?;
                Ok(Some(response.as_str().to_owned()))
            }
            (Self::Setup { .. }, UiCommand::Episode(_)) => {
                log::debug!("ignoring episode command in setup-mode control server");
                Ok(None)
            }
            (Self::Collect { .. }, UiCommand::Setup(_)) => {
                log::debug!("ignoring setup command in collect-mode control server");
                Ok(None)
            }
            (Self::Setup { .. }, UiCommand::EpisodeExtraParams(_)) => {
                log::debug!("ignoring episode extra params command in setup-mode control server");
                Ok(None)
            }
            (Self::Setup { .. }, UiCommand::DataloopConfig(_)) => {
                log::debug!("reporting disabled dataloop config in setup-mode control server");
                Ok(Some(dataloop_config_disabled_state()))
            }
        }
    }

    fn poll_once(
        &mut self,
        outbound_tx: &tokio::sync::broadcast::Sender<OutboundMessage>,
        latest_snapshot: &LatestSnapshots,
    ) -> Result<(), Box<dyn Error>> {
        match self {
            Self::Setup {
                state_subscriber, ..
            } => {
                let mut latest: Option<String> = None;
                while let Some(sample) = state_subscriber.receive()? {
                    latest = Some(sample.payload().as_str().to_owned());
                }
                if let Some(json) = latest {
                    update_latest_snapshot(latest_snapshot, &json);
                    let _ = outbound_tx.send(OutboundMessage::new(json));
                }
            }
            Self::Collect {
                teleop_subscriber,
                status_subscriber,
                ready_subscriber,
                stored_subscriber,
                backpressure_subscriber,
                control_events_subscriber,
                ..
            } => {
                // Heartbeat snapshots are not cached: a reconnect waits for fresh coordinator data.
                while let Some(sample) = teleop_subscriber.receive()? {
                    let _ = outbound_tx
                        .send(OutboundMessage::new(sample.payload().as_str().to_owned()));
                }
                while let Some(sample) = ready_subscriber.receive()? {
                    let json = protocol::encode_episode_ready(sample.payload());
                    let _ = outbound_tx.send(OutboundMessage::new(json));
                }

                while let Some(sample) = stored_subscriber.receive()? {
                    let json = protocol::encode_episode_stored(sample.payload());
                    let _ = outbound_tx.send(OutboundMessage::new(json));
                }

                let mut latest_status: Option<EpisodeStatus> = None;
                while let Some(sample) = status_subscriber.receive()? {
                    latest_status = Some(*sample.payload());
                }
                if let Some(status) = latest_status {
                    let json = protocol::encode_episode_status(&status);
                    update_latest_snapshot(latest_snapshot, &json);
                    let _ = outbound_tx.send(OutboundMessage::new(json));
                }

                while let Some(sample) = backpressure_subscriber.receive()? {
                    let json = protocol::encode_backpressure(sample.payload());
                    let _ = outbound_tx.send(OutboundMessage::new(json));
                }

                // Relay only the episode outcome; every other ControlEvent
                // (Shutdown, RecordingStart/Stop, ModeSwitch) is intentionally
                // dropped here — the UI tracks recording state via episode_status.
                while let Some(sample) = control_events_subscriber.receive()? {
                    let json = match sample.payload() {
                        ControlEvent::EpisodeKeep { episode_index } => {
                            log::info!(
                                "relaying EpisodeKeep{{episode_index={episode_index}}} -> episode_kept"
                            );
                            Some(protocol::encode_episode_kept(*episode_index))
                        }
                        ControlEvent::EpisodeDiscard { episode_index } => {
                            log::info!(
                                "relaying EpisodeDiscard{{episode_index={episode_index}}} -> episode_discarded"
                            );
                            Some(protocol::encode_episode_discarded(*episode_index))
                        }
                        _ => None,
                    };
                    if let Some(json) = json {
                        let _ = outbound_tx.send(OutboundMessage::new(json));
                    }
                }
            }
        }
        Ok(())
    }
}

fn send_extra_params_request(
    node: &Node<ipc::Service>,
    client: &iceoryx2::port::client::Client<
        ipc::Service,
        EpisodeExtraParamsRequest,
        (),
        EpisodeExtraParamsResponse,
        (),
    >,
    request: EpisodeExtraParamsRequest,
) -> Result<EpisodeExtraParamsResponse, Box<dyn Error>> {
    let pending = match client.send_copy(request) {
        Ok(pending) => pending,
        Err(error) => {
            return Ok(extra_params_error_response(&format!(
                "failed to send episode extra params request: {error}"
            )));
        }
    };
    if pending.number_of_server_connections() == 0 {
        return Ok(extra_params_error_response(
            "controller episode extra params service is not connected",
        ));
    }

    let started_at = std::time::Instant::now();
    loop {
        match pending.receive() {
            Ok(Some(response)) => return Ok(*response),
            Ok(None) => {}
            Err(error) => {
                return Ok(extra_params_error_response(&format!(
                    "failed to receive episode extra params response: {error}"
                )));
            }
        }

        if started_at.elapsed() > Duration::from_secs(2) {
            return Ok(extra_params_error_response(
                "timed out waiting for episode extra params response",
            ));
        }

        match node.wait(Duration::from_millis(2)) {
            Ok(()) => {}
            Err(NodeWaitFailure::Interrupt | NodeWaitFailure::TerminationRequest) => {
                return Ok(extra_params_error_response(
                    "interrupted while waiting for episode extra params response",
                ));
            }
        }
    }
}

fn extra_params_error_response(message: &str) -> EpisodeExtraParamsResponse {
    let json = serde_json::json!({
        "ok": false,
        "type": "episode_extra_params_error",
        "message": message,
    })
    .to_string();
    EpisodeExtraParamsResponse::try_new(&json).unwrap_or_default()
}

fn send_dataloop_config_request(
    node: &Node<ipc::Service>,
    client: &iceoryx2::port::client::Client<
        ipc::Service,
        DataloopConfigRequest,
        (),
        DataloopConfigResponse,
        (),
    >,
    request: DataloopConfigRequest,
) -> Result<DataloopConfigResponse, Box<dyn Error>> {
    let pending = match client.send_copy(request) {
        Ok(pending) => pending,
        Err(error) => {
            return Ok(dataloop_config_error_response(&format!(
                "failed to send dataloop config request: {error}"
            )));
        }
    };
    if pending.number_of_server_connections() == 0 {
        return Ok(dataloop_config_error_response(
            "dataloop config service is not connected",
        ));
    }

    let started_at = std::time::Instant::now();
    loop {
        match pending.receive() {
            Ok(Some(response)) => return Ok(*response),
            Ok(None) => {}
            Err(error) => {
                return Ok(dataloop_config_error_response(&format!(
                    "failed to receive dataloop config response: {error}"
                )));
            }
        }

        if started_at.elapsed() > Duration::from_secs(5) {
            return Ok(dataloop_config_error_response(
                "timed out waiting for dataloop config response",
            ));
        }

        match node.wait(Duration::from_millis(2)) {
            Ok(()) => {}
            Err(NodeWaitFailure::Interrupt | NodeWaitFailure::TerminationRequest) => {
                return Ok(dataloop_config_error_response(
                    "interrupted while waiting for dataloop config response",
                ));
            }
        }
    }
}

fn dataloop_config_error_response(message: &str) -> DataloopConfigResponse {
    let json = serde_json::json!({
        "type": "dataloop_config_error",
        "enabled": true,
        "message": message,
    })
    .to_string();
    DataloopConfigResponse::try_new(&json).unwrap_or_default()
}

fn dataloop_config_disabled_state() -> String {
    serde_json::json!({
        "type": "dataloop_config_state",
        "enabled": false,
        "revision": 0,
        "host": "",
        "project_id": "",
        "access_key_present": false,
        "access_key_hint": null,
        "network_status": "disabled",
        "auth_status": "disabled",
        "persisted": false,
    })
    .to_string()
}

#[cfg(test)]
mod teleop_status_tests {
    use super::*;
    use std::sync::Mutex;

    #[test]
    fn forwards_read_only_teleop_snapshots_without_caching_stale_modes() {
        // Separate IPC namespace: cannot observe or command a running robot session.
        let mut config = Config::default();
        config.global.prefix = format!("rollio-ui-test-{}-", std::process::id())
            .as_str().try_into()
            .unwrap();
        let node = NodeBuilder::new()
            .config(&config)
            .signal_handling_mode(SignalHandlingMode::Disabled)
            .create::<ipc::Service>()
            .unwrap();
        let mut io = RoleIo::new(&node, ControlServerRole::Collect, false).unwrap();
        let name: ServiceName = TELEOP_STATUS_SERVICE.try_into().unwrap();
        let service = node
            .service_builder(&name)
            .publish_subscribe::<TeleopStatusMessage>()
            .subscriber_max_buffer_size(STATE_BUFFER)
            .max_publishers(STATE_MAX_PUBLISHERS)
            .max_subscribers(STATE_MAX_SUBSCRIBERS)
            .max_nodes(STATE_MAX_NODES)
            .open_or_create()
            .unwrap();
        let publisher = service
            .publisher_builder()
            .backpressure_strategy(BackpressureStrategy::DiscardData)
            .create()
            .unwrap();
        let payload = r#"{"type":"teleop_status","group_id":"dual","following_permitted":false}"#;
        publisher
            .send_copy(TeleopStatusMessage::try_new(payload).unwrap())
            .unwrap();
        let (tx, mut rx) = tokio::sync::broadcast::channel(8);
        let latest = Arc::new(Mutex::new(Vec::new()));
        io.poll_once(&tx, &latest).unwrap();
        assert_eq!(rx.try_recv().unwrap().text.as_str(), payload);
        assert!(latest.lock().unwrap().is_empty());
    }
}
