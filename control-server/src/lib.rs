//! Library entry points for the rollio control server.
//!
//! Exposes [`run`] so the binary and integration tests can drive the same
//! lifecycle. The server hosts a WebSocket on `0.0.0.0:<port>` and bridges
//! it to iceoryx2.

pub mod ipc;
pub mod protocol;
pub mod websocket;

use std::net::SocketAddr;
use std::sync::atomic::{AtomicBool, Ordering};
use std::sync::mpsc;
use std::sync::{Arc, Mutex};

use rollio_types::messages::{DataloopConfigRequest, EpisodeCommand, EpisodeExtraParamsRequest};
use serde::{Deserialize, Serialize};
use tokio::sync::broadcast;

/// Direction-of-traffic role for the control server.
#[derive(Debug, Clone, Copy, PartialEq, Eq, Serialize, Deserialize)]
#[serde(rename_all = "kebab-case")]
pub enum ControlServerRole {
    /// Setup wizard: forwards `setup_command` and `setup_state`.
    Setup,
    /// Collect session: forwards `episode_command`, `episode_status`,
    /// `episode_ready`, `episode_stored`, `episode_kept`, `episode_discarded`,
    /// and `backpressure`.
    Collect,
}

/// Inline TOML configuration accepted by the binary.
#[derive(Debug, Clone, Serialize, Deserialize)]
pub struct ControlServerConfig {
    pub port: u16,
    pub role: ControlServerRole,
    #[serde(default)]
    pub dataloop_config_enabled: bool,
}

/// One outbound JSON snapshot, broadcast to all connected clients.
#[derive(Debug, Clone)]
pub struct OutboundMessage {
    pub text: Arc<String>,
}

impl OutboundMessage {
    pub fn new(text: String) -> Self {
        Self {
            text: Arc::new(text),
        }
    }
}

pub type LatestSnapshots = Arc<Mutex<Vec<String>>>;

fn control_websocket_addr(config: &ControlServerConfig) -> SocketAddr {
    ([0, 0, 0, 0], config.port).into()
}

pub fn update_latest_snapshot(latest: &LatestSnapshots, json: &str) {
    let Some(message_type) = serde_json::from_str::<serde_json::Value>(json)
        .ok()
        .and_then(|value| {
            value
                .get("type")
                .and_then(|message_type| message_type.as_str())
                .map(str::to_owned)
        })
    else {
        return;
    };

    if let Ok(mut snapshots) = latest.lock() {
        if let Some(slot) = snapshots.iter_mut().find(|snapshot| {
            serde_json::from_str::<serde_json::Value>(snapshot)
                .ok()
                .and_then(|value| {
                    value
                        .get("type")
                        .and_then(|candidate| candidate.as_str())
                        .map(|candidate| candidate == message_type)
                })
                .unwrap_or(false)
        }) {
            *slot = json.to_owned();
        } else {
            snapshots.push(json.to_owned());
        }
    }
}

/// A command from a UI client, queued for republication on iceoryx2.
#[derive(Debug, Clone)]
pub enum UiCommand {
    /// Raw JSON of a `setup_*` command to forward verbatim.
    Setup(String),
    /// A typed episode command.
    Episode(EpisodeCommand),
    /// JSON-backed request for controller-owned episode extra params.
    EpisodeExtraParams(EpisodeExtraParamsRequest),
    /// JSON-backed request for storage-owned Dataloop config.
    DataloopConfig(DataloopConfigRequest),
}

/// Run the control server until shutdown is requested.
pub async fn run(config: ControlServerConfig) -> Result<(), Box<dyn std::error::Error>> {
    let shutdown = Arc::new(AtomicBool::new(false));
    let (outbound_tx, _) = broadcast::channel::<OutboundMessage>(64);
    let (command_tx, command_rx) = mpsc::channel::<UiCommand>();
    let latest_snapshot: LatestSnapshots = Arc::new(Mutex::new(Vec::new()));

    let ws_addr = control_websocket_addr(&config);
    let ws_outbound_tx = outbound_tx.clone();
    let ws_command_tx = command_tx.clone();
    let ws_latest_snapshot = latest_snapshot.clone();
    tokio::spawn(async move {
        websocket::run_server(ws_addr, ws_outbound_tx, ws_command_tx, ws_latest_snapshot).await;
    });

    let role = config.role;
    let dataloop_config_enabled = config.dataloop_config_enabled;
    let ipc_outbound_tx = outbound_tx.clone();
    let ipc_latest_snapshot = latest_snapshot.clone();
    let ipc_shutdown = shutdown.clone();
    let ipc_handle = std::thread::Builder::new()
        .name("rollio-control-server-ipc".into())
        .spawn(move || {
            if let Err(e) = ipc::run_poll_loop(
                role,
                dataloop_config_enabled,
                command_rx,
                ipc_outbound_tx,
                ipc_latest_snapshot,
                ipc_shutdown,
            ) {
                log::error!("control server IPC poll loop failed: {e}");
            }
        })?;

    // The control server's lifecycle equals the entire setup/collect session.
    // Although the Collect-role IPC loop subscribes to control/events to relay
    // episode keep/discard outcomes, it intentionally does NOT act on
    // ControlEvent::Shutdown — that signal stops per-swap preview runtimes.
    // Instead we exit when the controller sends SIGINT or SIGTERM.
    let mut sigterm = tokio::signal::unix::signal(tokio::signal::unix::SignalKind::terminate())?;
    tokio::select! {
        result = tokio::signal::ctrl_c() => {
            if let Err(e) = result {
                log::warn!("control server failed to install Ctrl+C handler: {e}");
            }
            log::info!("control server received Ctrl+C");
        }
        _ = sigterm.recv() => {
            log::info!("control server received SIGTERM");
        }
    }

    shutdown.store(true, Ordering::Relaxed);
    if let Err(e) = ipc_handle.join() {
        log::warn!("control server IPC thread join failed: {e:?}");
    }
    Ok(())
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn both_roles_bind_control_websocket_to_all_ipv4_interfaces() {
        for role in [ControlServerRole::Setup, ControlServerRole::Collect] {
            let config = ControlServerConfig {
                port: 4242,
                role,
                dataloop_config_enabled: false,
            };
            assert_eq!(control_websocket_addr(&config), ([0, 0, 0, 0], 4242).into());
        }
    }
}
