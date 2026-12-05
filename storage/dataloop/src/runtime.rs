use clap::Args;
use iceoryx2::prelude::*;
use rollio_bus::{
    CONTROL_EVENTS_MAX_NODES, CONTROL_EVENTS_MAX_PUBLISHERS, CONTROL_EVENTS_MAX_SUBSCRIBERS,
    CONTROL_EVENTS_SERVICE, DATALOOP_CONFIG_MAX_CLIENTS, DATALOOP_CONFIG_MAX_NODES,
    DATALOOP_CONFIG_MAX_SERVERS, DATALOOP_CONFIG_SERVICE, EPISODE_LIFECYCLE_MAX_NODES,
    EPISODE_LIFECYCLE_MAX_PUBLISHERS, EPISODE_LIFECYCLE_MAX_SUBSCRIBERS, EPISODE_READY_SERVICE,
    EPISODE_STORED_SERVICE,
};
use rollio_types::config::{StorageBackend, StorageRuntimeConfig};
use rollio_types::messages::{
    ControlEvent, DataloopConfigRequest, DataloopConfigResponse, EpisodeReady, EpisodeStored,
    FixedString256,
};
use serde::{Deserialize, Serialize};
use serde_json::json;
use std::error::Error;
use std::fs::{self, OpenOptions};
use std::io::{self, Write};
use std::net::{TcpStream, ToSocketAddrs};
use std::path::{Path, PathBuf};
use std::sync::{mpsc, Arc, Mutex};
use std::thread;
use std::time::{Duration, Instant};

use crate::ffi::DataloopClient;

const DEFAULT_SPILL_DIR: &str = "/var/lib/rollio/upload-spool";
const SPILL_DRAIN_IDLE_INTERVAL: Duration = Duration::from_millis(500);
const SPILL_DRAIN_RETRY_INTERVAL: Duration = Duration::from_secs(10);

#[derive(Debug, Args)]
pub struct RunArgs {
    #[arg(long, value_name = "PATH", conflicts_with = "config_inline")]
    pub config: Option<PathBuf>,
    #[arg(long, value_name = "TOML", conflicts_with = "config")]
    pub config_inline: Option<String>,
}

#[derive(Debug, Clone)]
struct EpisodeReadyRequest {
    episode_index: u32,
    staging_dir: PathBuf,
}

enum WorkerCommand {
    Store(EpisodeReadyRequest),
    Shutdown,
}

enum WorkerEvent {
    Stored {
        episode_index: u32,
        output_path: String,
    },
    Error(String),
    ShutdownComplete,
}

type SharedDataloopConfigState = Arc<Mutex<DataloopConfigState>>;
type DataloopConfigServer = iceoryx2::port::server::Server<
    ipc::Service,
    DataloopConfigRequest,
    (),
    DataloopConfigResponse,
    (),
>;

#[derive(Debug, Clone)]
struct DataloopSettingsSnapshot {
    revision: u64,
    host: String,
    project_id: String,
    access_key: Option<String>,
}

#[derive(Debug, Clone, Serialize, Deserialize)]
struct PersistedDataloopConfig {
    revision: u64,
    host: String,
    project_id: String,
    access_key: Option<String>,
}

#[derive(Debug)]
struct DataloopConfigState {
    path: PathBuf,
    revision: u64,
    host: String,
    project_id: String,
    access_key: Option<String>,
    network_status: String,
    network_message: Option<String>,
    auth_status: String,
    auth_message: Option<String>,
    persisted: bool,
}

#[derive(Debug, Clone)]
struct HealthCheckResult {
    status: String,
    message: Option<String>,
}

pub fn run(args: RunArgs) -> Result<(), Box<dyn Error>> {
    let config = load_runtime_config(&args)?;
    run_with_config(config)
}

fn load_runtime_config(args: &RunArgs) -> Result<StorageRuntimeConfig, Box<dyn Error>> {
    match (&args.config, &args.config_inline) {
        (Some(path), None) => Ok(StorageRuntimeConfig::from_file(path)?),
        (None, Some(inline)) => Ok(inline.parse::<StorageRuntimeConfig>()?),
        (None, None) => Err("rollio-storage-dataloop requires --config or --config-inline".into()),
        (Some(_), Some(_)) => {
            Err("rollio-storage-dataloop config flags are mutually exclusive".into())
        }
    }
}

fn non_empty(value: Option<&str>) -> Option<String> {
    value
        .map(str::trim)
        .filter(|value| !value.is_empty())
        .map(str::to_owned)
}

fn env_non_empty(name: &str) -> Option<String> {
    std::env::var(name)
        .ok()
        .as_deref()
        .and_then(|value| non_empty(Some(value)))
}

pub fn run_with_config(config: StorageRuntimeConfig) -> Result<(), Box<dyn Error>> {
    if config.backend != StorageBackend::Dataloop {
        return Err("rollio-storage-dataloop only supports backend=dataloop".into());
    }

    let node = NodeBuilder::new()
        .signal_handling_mode(SignalHandlingMode::Disabled)
        .create::<ipc::Service>()?;

    let control_subscriber = create_control_subscriber(&node)?;
    let episode_ready_subscriber = create_episode_ready_subscriber(&node)?;
    let stored_publisher = create_episode_stored_publisher(&node)?;
    let dataloop_config_server = create_dataloop_config_server(&node)?;
    let dataloop_config_state = Arc::new(Mutex::new(DataloopConfigState::load(&config)?));

    // Kick off an initial network+auth check in a background thread so the
    // first `dataloop_config_get` response carries real status instead of
    // "unknown" — operators no longer have to click "Check" after every
    // page refresh. Runs off the main loop because both checks can take a
    // couple of seconds (TCP connect + HTTPS query).
    {
        let state_for_initial_check = Arc::clone(&dataloop_config_state);
        thread::Builder::new()
            .name("rollio-storage-dataloop-initial-check".into())
            .spawn(move || {
                let snapshot = match state_for_initial_check.lock() {
                    Ok(s) => s.snapshot(),
                    Err(_) => return,
                };
                let network = check_network(&snapshot);
                let auth = check_auth(&snapshot);
                if let Ok(mut state) = state_for_initial_check.lock() {
                    if state.revision == snapshot.revision {
                        state.network_status = network.status;
                        state.network_message = network.message;
                        state.auth_status = auth.status;
                        state.auth_message = auth.message;
                    }
                }
            })
            .map_err(|e| io::Error::other(format!("failed to spawn initial check: {e}")))?;
    }

    let spill_dir = PathBuf::from(
        config
            .spill_dir
            .clone()
            .unwrap_or_else(|| DEFAULT_SPILL_DIR.into()),
    );

    let (command_tx, command_rx) = mpsc::channel::<WorkerCommand>();
    let (event_tx, event_rx) = mpsc::channel::<WorkerEvent>();
    let worker_state = Arc::clone(&dataloop_config_state);
    let worker = thread::Builder::new()
        .name("rollio-storage-dataloop-worker".into())
        .spawn(move || {
            if let Err(e) = worker_main(worker_state, spill_dir, command_rx, &event_tx) {
                let _ = event_tx.send(WorkerEvent::Error(e.to_string()));
            }
        })
        .map_err(|e| io::Error::other(format!("failed to spawn worker: {e}")))?;

    // PLACEHOLDER_RUNTIME_MAIN_LOOP

    let mut shutdown_sent = false;
    let mut shutdown_complete = false;
    while !shutdown_complete {
        while let Ok(event) = event_rx.try_recv() {
            match event {
                WorkerEvent::Stored {
                    episode_index,
                    output_path,
                } => {
                    stored_publisher.send_copy(EpisodeStored {
                        episode_index,
                        dataset_episode_index: episode_index,
                        output_path: FixedString256::new(&output_path),
                    })?;
                }
                WorkerEvent::Error(message) => {
                    let _ = command_tx.send(WorkerCommand::Shutdown);
                    let _ = worker.join();
                    return Err(message.into());
                }
                WorkerEvent::ShutdownComplete => shutdown_complete = true,
            }
        }

        while let Some(sample) = control_subscriber.receive()? {
            if matches!(*sample.payload(), ControlEvent::Shutdown) && !shutdown_sent {
                command_tx.send(WorkerCommand::Shutdown)?;
                shutdown_sent = true;
            }
        }

        handle_dataloop_config_requests(&dataloop_config_server, &dataloop_config_state)?;

        while let Some(sample) = episode_ready_subscriber.receive()? {
            let request = EpisodeReadyRequest {
                episode_index: sample.payload().episode_index,
                staging_dir: PathBuf::from(sample.payload().staging_dir.as_str()),
            };
            command_tx.send(WorkerCommand::Store(request))?;
        }

        thread::sleep(Duration::from_millis(2));
    }

    worker
        .join()
        .map_err(|_| io::Error::other("rollio-storage-dataloop worker panicked"))?;
    Ok(())
}

// PLACEHOLDER_RUNTIME_IPC

fn create_control_subscriber(
    node: &Node<ipc::Service>,
) -> Result<iceoryx2::port::subscriber::Subscriber<ipc::Service, ControlEvent, ()>, Box<dyn Error>>
{
    let service_name: ServiceName = CONTROL_EVENTS_SERVICE.try_into()?;
    let service = node
        .service_builder(&service_name)
        .publish_subscribe::<ControlEvent>()
        .max_publishers(CONTROL_EVENTS_MAX_PUBLISHERS)
        .max_subscribers(CONTROL_EVENTS_MAX_SUBSCRIBERS)
        .max_nodes(CONTROL_EVENTS_MAX_NODES)
        .open_or_create()?;
    Ok(service.subscriber_builder().create()?)
}

fn create_episode_ready_subscriber(
    node: &Node<ipc::Service>,
) -> Result<iceoryx2::port::subscriber::Subscriber<ipc::Service, EpisodeReady, ()>, Box<dyn Error>>
{
    let service_name: ServiceName = EPISODE_READY_SERVICE.try_into()?;
    let service = node
        .service_builder(&service_name)
        .publish_subscribe::<EpisodeReady>()
        .max_publishers(EPISODE_LIFECYCLE_MAX_PUBLISHERS)
        .max_subscribers(EPISODE_LIFECYCLE_MAX_SUBSCRIBERS)
        .max_nodes(EPISODE_LIFECYCLE_MAX_NODES)
        .open_or_create()?;
    Ok(service.subscriber_builder().create()?)
}

fn create_episode_stored_publisher(
    node: &Node<ipc::Service>,
) -> Result<iceoryx2::port::publisher::Publisher<ipc::Service, EpisodeStored, ()>, Box<dyn Error>> {
    let service_name: ServiceName = EPISODE_STORED_SERVICE.try_into()?;
    let service = node
        .service_builder(&service_name)
        .publish_subscribe::<EpisodeStored>()
        .max_publishers(EPISODE_LIFECYCLE_MAX_PUBLISHERS)
        .max_subscribers(EPISODE_LIFECYCLE_MAX_SUBSCRIBERS)
        .max_nodes(EPISODE_LIFECYCLE_MAX_NODES)
        .open_or_create()?;
    Ok(service.publisher_builder().create()?)
}

fn create_dataloop_config_server(
    node: &Node<ipc::Service>,
) -> Result<DataloopConfigServer, Box<dyn Error>> {
    let service_name: ServiceName = DATALOOP_CONFIG_SERVICE.try_into()?;
    let service = node
        .service_builder(&service_name)
        .request_response::<DataloopConfigRequest, DataloopConfigResponse>()
        .max_clients(DATALOOP_CONFIG_MAX_CLIENTS)
        .max_servers(DATALOOP_CONFIG_MAX_SERVERS)
        .max_nodes(DATALOOP_CONFIG_MAX_NODES)
        .max_active_requests_per_client(1)
        .max_response_buffer_size(1)
        .open_or_create()?;
    Ok(service.server_builder().create()?)
}

fn handle_dataloop_config_requests(
    server: &DataloopConfigServer,
    state: &SharedDataloopConfigState,
) -> Result<(), Box<dyn Error>> {
    while let Some(active_request) = server.receive()? {
        let request = *active_request.payload();
        let response = handle_dataloop_config_request(state, &request);
        active_request
            .loan_uninit()?
            .write_payload(response)
            .send()?;
    }
    Ok(())
}

fn handle_dataloop_config_request(
    state: &SharedDataloopConfigState,
    request: &DataloopConfigRequest,
) -> DataloopConfigResponse {
    let response_json = match handle_dataloop_config_request_inner(state, request) {
        Ok(json) => json,
        Err(error) => encode_dataloop_config_error(state, &error.to_string()),
    };
    DataloopConfigResponse::try_new(&response_json).unwrap_or_else(|error| {
        let fallback = json!({
            "type": "dataloop_config_error",
            "enabled": true,
            "message": error,
        })
        .to_string();
        DataloopConfigResponse::try_new(&fallback).unwrap_or_default()
    })
}

fn handle_dataloop_config_request_inner(
    state: &SharedDataloopConfigState,
    request: &DataloopConfigRequest,
) -> Result<String, Box<dyn Error>> {
    let value: serde_json::Value = serde_json::from_str(request.as_str())?;
    let action = value
        .get("action")
        .and_then(|value| value.as_str())
        .ok_or("dataloop config request missing action")?;
    match action {
        "get" => Ok(state
            .lock()
            .map_err(|_| "dataloop config mutex poisoned")?
            .encode_state_json()),
        "replace" => {
            let mut state = state.lock().map_err(|_| "dataloop config mutex poisoned")?;
            state.replace_from_json(&value)
        }
        "check" => {
            let (snapshot, transient) = state
                .lock()
                .map_err(|_| "dataloop config mutex poisoned")?
                .check_snapshot_from_json(&value)?;
            let network = check_network(&snapshot);
            let auth = check_auth(&snapshot);
            let mut state = state.lock().map_err(|_| "dataloop config mutex poisoned")?;
            if state.revision == snapshot.revision {
                if transient {
                    return Ok(state.encode_state_json_with_health(&network, &auth));
                }
                state.network_status = network.status;
                state.network_message = network.message;
                state.auth_status = auth.status;
                state.auth_message = auth.message;
            }
            Ok(state.encode_state_json())
        }
        _ => Err(format!("unsupported dataloop config action \"{action}\"").into()),
    }
}

fn encode_dataloop_config_error(state: &SharedDataloopConfigState, message: &str) -> String {
    if let Ok(state) = state.lock() {
        state.encode_error_json(message)
    } else {
        json!({
            "type": "dataloop_config_error",
            "enabled": true,
            "message": message,
        })
        .to_string()
    }
}

impl DataloopConfigState {
    fn load(config: &StorageRuntimeConfig) -> Result<Self, Box<dyn Error>> {
        let root = std::env::var_os("ROLLIO_STATE_DIR")
            .map(PathBuf::from)
            .unwrap_or(std::env::current_dir()?);
        Self::load_with_root(config, &root)
    }

    fn load_with_root(config: &StorageRuntimeConfig, root: &Path) -> Result<Self, Box<dyn Error>> {
        let path = dataloop_config_sidecar_path(root, config);
        if path.exists() {
            let persisted: PersistedDataloopConfig = serde_json::from_slice(&fs::read(&path)?)?;
            return Ok(Self {
                path,
                revision: persisted.revision,
                host: persisted.host,
                project_id: persisted.project_id,
                access_key: persisted.access_key,
                network_status: "unknown".into(),
                network_message: None,
                auth_status: "unknown".into(),
                auth_message: None,
                persisted: true,
            });
        }

        Ok(Self {
            path,
            revision: 0,
            host: non_empty(config.endpoint.as_deref())
                .or_else(|| env_non_empty("DATALOOP_BASE_URL"))
                .unwrap_or_default(),
            project_id: non_empty(config.dataloop_project_id.as_deref())
                .or_else(|| env_non_empty("DATALOOP_PROJECT_ID"))
                .or_else(|| env_non_empty("PROJECT_ID"))
                .unwrap_or_default(),
            access_key: non_empty(config.dataloop_token.as_deref())
                .or_else(|| env_non_empty("DATALOOP_TOKEN")),
            network_status: "unknown".into(),
            network_message: None,
            auth_status: "unknown".into(),
            auth_message: None,
            persisted: false,
        })
    }

    fn snapshot(&self) -> DataloopSettingsSnapshot {
        DataloopSettingsSnapshot {
            revision: self.revision,
            host: self.host.clone(),
            project_id: self.project_id.clone(),
            access_key: self.access_key.clone(),
        }
    }

    fn check_snapshot_from_json(
        &self,
        value: &serde_json::Value,
    ) -> Result<(DataloopSettingsSnapshot, bool), Box<dyn Error>> {
        let mut snapshot = self.snapshot();
        let mut transient = false;

        if let Some(host) = value.get("host") {
            snapshot.host = host
                .as_str()
                .ok_or("dataloop config check host must be a string")?
                .trim()
                .to_owned();
            transient = true;
        }
        if let Some(project_id) = value.get("project_id") {
            snapshot.project_id = project_id
                .as_str()
                .ok_or("dataloop config check project_id must be a string")?
                .trim()
                .to_owned();
            transient = true;
        }

        let clear_access_key = value
            .get("clear_access_key")
            .and_then(|value| value.as_bool())
            .unwrap_or(false);
        let access_key = value
            .get("access_key")
            .map(|value| {
                value
                    .as_str()
                    .ok_or("dataloop config check access_key must be a string")
                    .map(str::trim)
                    .map(str::to_owned)
            })
            .transpose()?
            .filter(|value| !value.is_empty());
        if clear_access_key && access_key.is_some() {
            return Err("dataloop config cannot set and clear access key in one request".into());
        }
        if clear_access_key {
            snapshot.access_key = None;
            transient = true;
        } else if access_key.is_some() {
            snapshot.access_key = access_key;
            transient = true;
        }

        Ok((snapshot, transient))
    }

    fn replace_from_json(&mut self, value: &serde_json::Value) -> Result<String, Box<dyn Error>> {
        let base_revision = value
            .get("base_revision")
            .and_then(|value| value.as_u64())
            .ok_or("dataloop config replace missing base_revision")?;
        if base_revision != self.revision {
            return Ok(self.encode_error_json("dataloop config revision conflict"));
        }

        let host = value
            .get("host")
            .and_then(|value| value.as_str())
            .ok_or("dataloop config replace missing host")?
            .trim()
            .to_owned();
        let project_id = value
            .get("project_id")
            .and_then(|value| value.as_str())
            .ok_or("dataloop config replace missing project_id")?
            .trim()
            .to_owned();
        let clear_access_key = value
            .get("clear_access_key")
            .and_then(|value| value.as_bool())
            .unwrap_or(false);
        let access_key = value
            .get("access_key")
            .and_then(|value| value.as_str())
            .map(str::trim)
            .filter(|value| !value.is_empty())
            .map(str::to_owned);
        if clear_access_key && access_key.is_some() {
            return Ok(self.encode_error_json(
                "dataloop config cannot set and clear access key in one request",
            ));
        }

        self.revision = self.revision.saturating_add(1);
        self.host = host;
        self.project_id = project_id;
        if clear_access_key {
            self.access_key = None;
        } else if let Some(access_key) = access_key {
            self.access_key = Some(access_key);
        }
        self.network_status = "unknown".into();
        self.network_message = None;
        self.auth_status = "unknown".into();
        self.auth_message = None;
        self.persist()?;
        Ok(self.encode_state_json())
    }

    fn persist(&mut self) -> Result<(), Box<dyn Error>> {
        if let Some(parent) = self.path.parent() {
            fs::create_dir_all(parent)?;
        }
        let persisted = PersistedDataloopConfig {
            revision: self.revision,
            host: self.host.clone(),
            project_id: self.project_id.clone(),
            access_key: self.access_key.clone(),
        };
        let mut options = OpenOptions::new();
        options.create(true).write(true).truncate(true);
        #[cfg(unix)]
        {
            use std::os::unix::fs::OpenOptionsExt;
            options.mode(0o600);
        }
        let mut file = options.open(&self.path)?;
        file.write_all(&serde_json::to_vec_pretty(&persisted)?)?;
        file.write_all(b"\n")?;
        #[cfg(unix)]
        {
            use std::os::unix::fs::PermissionsExt;
            fs::set_permissions(&self.path, fs::Permissions::from_mode(0o600))?;
        }
        self.persisted = true;
        Ok(())
    }

    fn encode_state_json(&self) -> String {
        json!({
            "type": "dataloop_config_state",
            "enabled": true,
            "revision": self.revision,
            "host": &self.host,
            "project_id": &self.project_id,
            "access_key_present": access_key_present(&self.access_key),
            "access_key_hint": access_key_hint(&self.access_key),
            "network_status": &self.network_status,
            "network_message": &self.network_message,
            "auth_status": &self.auth_status,
            "auth_message": &self.auth_message,
            "persisted": self.persisted,
        })
        .to_string()
    }

    fn encode_state_json_with_health(
        &self,
        network: &HealthCheckResult,
        auth: &HealthCheckResult,
    ) -> String {
        json!({
            "type": "dataloop_config_state",
            "enabled": true,
            "revision": self.revision,
            "host": &self.host,
            "project_id": &self.project_id,
            "access_key_present": access_key_present(&self.access_key),
            "access_key_hint": access_key_hint(&self.access_key),
            "network_status": &network.status,
            "network_message": &network.message,
            "auth_status": &auth.status,
            "auth_message": &auth.message,
            "persisted": self.persisted,
        })
        .to_string()
    }

    fn encode_error_json(&self, message: &str) -> String {
        json!({
            "type": "dataloop_config_error",
            "enabled": true,
            "message": message,
            "revision": self.revision,
            "host": &self.host,
            "project_id": &self.project_id,
            "access_key_present": access_key_present(&self.access_key),
            "access_key_hint": access_key_hint(&self.access_key),
            "network_status": &self.network_status,
            "network_message": &self.network_message,
            "auth_status": &self.auth_status,
            "auth_message": &self.auth_message,
            "persisted": self.persisted,
        })
        .to_string()
    }
}

fn dataloop_config_sidecar_path(root: &Path, config: &StorageRuntimeConfig) -> PathBuf {
    let state_id = config
        .state_id
        .as_deref()
        .and_then(|value| non_empty(Some(value)))
        .unwrap_or_else(|| config.process_id.clone());
    root.join("dataloop-config")
        .join(format!("{}.json", sanitize_state_id(&state_id)))
}

fn sanitize_state_id(value: &str) -> String {
    let mut out = String::with_capacity(value.len());
    for ch in value.chars() {
        if ch.is_ascii_alphanumeric() || matches!(ch, '_' | '-' | '.') {
            out.push(ch);
        } else {
            out.push('_');
        }
    }
    if out.is_empty() {
        "project".into()
    } else {
        out
    }
}

fn access_key_present(access_key: &Option<String>) -> bool {
    access_key.as_deref().is_some_and(|value| !value.is_empty())
}

fn access_key_hint(access_key: &Option<String>) -> Option<String> {
    let value = access_key.as_deref()?.trim();
    if value.is_empty() {
        return None;
    }
    let suffix: String = value
        .chars()
        .rev()
        .take(4)
        .collect::<Vec<_>>()
        .into_iter()
        .rev()
        .collect();
    Some(format!("****{suffix}"))
}

fn required_setting(value: &str, name: &str) -> Result<String, Box<dyn Error>> {
    non_empty(Some(value)).ok_or_else(|| format!("dataloop {name} is not configured").into())
}

fn required_secret(value: &Option<String>, name: &str) -> Result<String, Box<dyn Error>> {
    value
        .as_deref()
        .and_then(|value| non_empty(Some(value)))
        .ok_or_else(|| format!("dataloop {name} is not configured").into())
}

fn check_network(settings: &DataloopSettingsSnapshot) -> HealthCheckResult {
    let host = match required_setting(&settings.host, "host") {
        Ok(host) => host,
        Err(error) => {
            return HealthCheckResult {
                status: "missing".into(),
                message: Some(error.to_string()),
            }
        }
    };
    let target = match NetworkTarget::parse(&host) {
        Ok(target) => target,
        Err(error) => {
            return HealthCheckResult {
                status: "failed".into(),
                message: Some(error),
            }
        }
    };
    let addrs = match (target.host.as_str(), target.port).to_socket_addrs() {
        Ok(addrs) => addrs.collect::<Vec<_>>(),
        Err(error) => {
            return HealthCheckResult {
                status: "failed".into(),
                message: Some(format!("failed to resolve {}: {error}", target.host)),
            }
        }
    };
    for addr in addrs {
        if TcpStream::connect_timeout(&addr, Duration::from_secs(2)).is_ok() {
            return HealthCheckResult {
                status: "ok".into(),
                message: None,
            };
        }
    }
    HealthCheckResult {
        status: "failed".into(),
        message: Some(format!(
            "failed to connect to {}:{}",
            target.host, target.port
        )),
    }
}

fn check_auth(settings: &DataloopSettingsSnapshot) -> HealthCheckResult {
    let host = match required_setting(&settings.host, "host") {
        Ok(host) => host,
        Err(error) => {
            return HealthCheckResult {
                status: "missing".into(),
                message: Some(error.to_string()),
            }
        }
    };
    let project_id = match required_setting(&settings.project_id, "project ID") {
        Ok(project_id) => project_id,
        Err(error) => {
            return HealthCheckResult {
                status: "missing".into(),
                message: Some(error.to_string()),
            }
        }
    };
    let access_key = match required_secret(&settings.access_key, "access key") {
        Ok(access_key) => access_key,
        Err(error) => {
            return HealthCheckResult {
                status: "missing".into(),
                message: Some(error.to_string()),
            }
        }
    };

    let client = match DataloopClient::new(&host, &access_key) {
        Ok(client) => client,
        Err(error) => {
            return HealthCheckResult {
                status: "failed".into(),
                message: Some(format!("failed to create dataloop client: {error}")),
            }
        }
    };
    match client.query_episodes(&project_id, 1) {
        Ok(result) => HealthCheckResult {
            status: "ok".into(),
            message: Some(format!(
                "query returned {} of {} episodes",
                result.count, result.total_count
            )),
        },
        Err(error) => HealthCheckResult {
            status: "failed".into(),
            message: Some(format!("query_episodes failed: {error}")),
        },
    }
}

#[derive(Debug, Clone, PartialEq, Eq)]
struct NetworkTarget {
    host: String,
    port: u16,
}

impl NetworkTarget {
    fn parse(value: &str) -> Result<Self, String> {
        let trimmed = value.trim();
        if trimmed.is_empty() {
            return Err("dataloop host is empty".into());
        }
        let (scheme, rest) = match trimmed.split_once("://") {
            Some((scheme, rest)) => (Some(scheme.to_ascii_lowercase()), rest),
            None => (None, trimmed),
        };
        let default_port = match scheme.as_deref() {
            Some("http") => 80,
            Some("https") | None => 443,
            Some(other) => return Err(format!("unsupported URL scheme \"{other}\"")),
        };
        let authority = rest
            .split(['/', '?', '#'])
            .next()
            .unwrap_or_default()
            .rsplit('@')
            .next()
            .unwrap_or_default();
        if authority.is_empty() {
            return Err("dataloop host is missing an authority".into());
        }
        if let Some(after_open) = authority.strip_prefix('[') {
            let Some((host, after_host)) = after_open.split_once(']') else {
                return Err("invalid bracketed IPv6 host".into());
            };
            let port = if let Some(port) = after_host.strip_prefix(':') {
                parse_port(port)?
            } else {
                default_port
            };
            return Ok(Self {
                host: host.to_owned(),
                port,
            });
        }
        let colon_count = authority.matches(':').count();
        if colon_count == 1 {
            let (host, port) = authority
                .rsplit_once(':')
                .ok_or_else(|| "invalid host:port authority".to_string())?;
            if host.is_empty() {
                return Err("dataloop host is empty".into());
            }
            Ok(Self {
                host: host.to_owned(),
                port: parse_port(port)?,
            })
        } else {
            Ok(Self {
                host: authority.to_owned(),
                port: default_port,
            })
        }
    }
}

fn parse_port(value: &str) -> Result<u16, String> {
    value
        .parse::<u16>()
        .map_err(|_| format!("invalid port \"{value}\""))
}

// PLACEHOLDER_RUNTIME_WORKER

fn worker_main(
    state: SharedDataloopConfigState,
    spill_dir: PathBuf,
    receiver: mpsc::Receiver<WorkerCommand>,
    events: &mpsc::Sender<WorkerEvent>,
) -> Result<(), Box<dyn Error>> {
    let mut cached_client: Option<(DataloopClient, u64)> = None;
    let mut next_spill_retry = Instant::now();

    {
        let initial_settings = state
            .lock()
            .map_err(|_| "dataloop config mutex poisoned")?
            .snapshot();
        if let Some(client) = build_dataloop_client(&initial_settings) {
            cached_client = Some((client, initial_settings.revision));
        }
    }

    loop {
        match receiver.recv_timeout(SPILL_DRAIN_IDLE_INTERVAL) {
            Ok(WorkerCommand::Store(request)) => {
                handle_store_request(&state, &spill_dir, &mut cached_client, request, events)?;
            }
            Ok(WorkerCommand::Shutdown) | Err(mpsc::RecvTimeoutError::Disconnected) => {
                let _ = events.send(WorkerEvent::ShutdownComplete);
                return Ok(());
            }
            Err(mpsc::RecvTimeoutError::Timeout) => {
                if Instant::now() >= next_spill_retry {
                    match drain_one_spilled_episode(&state, &spill_dir, &mut cached_client)? {
                        SpillDrainResult::Failed | SpillDrainResult::ClientUnavailable => {
                            next_spill_retry = Instant::now() + SPILL_DRAIN_RETRY_INTERVAL;
                        }
                        SpillDrainResult::NoWork | SpillDrainResult::Uploaded => {
                            next_spill_retry = Instant::now();
                        }
                    }
                }
            }
        }
    }
}

fn handle_store_request(
    state: &SharedDataloopConfigState,
    spill_dir: &Path,
    cached_client: &mut Option<(DataloopClient, u64)>,
    request: EpisodeReadyRequest,
    events: &mpsc::Sender<WorkerEvent>,
) -> Result<(), Box<dyn Error>> {
    let settings = state
        .lock()
        .map_err(|_| "dataloop config mutex poisoned")?
        .snapshot();
    let upload_result = match dataloop_client_for_settings(&settings, cached_client) {
        Some(client) => upload_episode(client, &settings, &request),
        None => Err("dataloop client not initialized (missing host/project_id/access_key)".into()),
    };

    match upload_result {
        Ok(episode_id) => {
            let _ = events.send(WorkerEvent::Stored {
                episode_index: request.episode_index,
                output_path: episode_id,
            });
        }
        Err(error) => {
            eprintln!(
                "rollio-storage-dataloop: upload of episode {} failed ({error}); spilling to {}",
                request.episode_index,
                spill_dir.display()
            );
            match spill_episode(&request, spill_dir) {
                Ok(spill_path) => {
                    let _ = events.send(WorkerEvent::Stored {
                        episode_index: request.episode_index,
                        output_path: spill_path,
                    });
                }
                Err(spill_error) => {
                    let fatal: Box<dyn Error> = format!(
                        "episode {} upload failed ({error}) and spill failed ({spill_error})",
                        request.episode_index
                    )
                    .into();
                    let _ = events.send(WorkerEvent::Error(fatal.to_string()));
                    return Err(fatal);
                }
            }
        }
    }

    Ok(())
}

fn dataloop_client_for_settings<'a>(
    settings: &DataloopSettingsSnapshot,
    cached_client: &'a mut Option<(DataloopClient, u64)>,
) -> Option<&'a DataloopClient> {
    let needs_rebuild = match cached_client {
        Some((_, revision)) => *revision != settings.revision,
        None => true,
    };
    if needs_rebuild {
        *cached_client = build_dataloop_client(settings).map(|client| (client, settings.revision));
    }
    cached_client.as_ref().map(|(client, _)| client)
}

fn drain_one_spilled_episode(
    state: &SharedDataloopConfigState,
    spill_dir: &Path,
    cached_client: &mut Option<(DataloopClient, u64)>,
) -> Result<SpillDrainResult, Box<dyn Error>> {
    let Some(episode_dir) = collect_episode_dirs(spill_dir)?.into_iter().next() else {
        return Ok(SpillDrainResult::NoWork);
    };

    let settings = state
        .lock()
        .map_err(|_| "dataloop config mutex poisoned")?
        .snapshot();
    let Some(client) = dataloop_client_for_settings(&settings, cached_client) else {
        return Ok(SpillDrainResult::ClientUnavailable);
    };

    match upload_spilled_episode_dir(client, &settings, &episode_dir) {
        Ok(episode_id) => {
            eprintln!(
                "rollio-storage-dataloop: uploaded spilled {} -> {episode_id}; removing",
                episode_dir.display()
            );
            if let Err(error) = fs::remove_dir_all(&episode_dir) {
                eprintln!(
                    "rollio-storage-dataloop: failed to remove uploaded spill dir {} ({error})",
                    episode_dir.display()
                );
            }
            Ok(SpillDrainResult::Uploaded)
        }
        Err(error) => {
            eprintln!(
                "rollio-storage-dataloop: upload of spilled {} failed ({error}); leaving for retry",
                episode_dir.display()
            );
            Ok(SpillDrainResult::Failed)
        }
    }
}

#[derive(Debug, Clone, Copy, PartialEq, Eq)]
enum SpillDrainResult {
    NoWork,
    ClientUnavailable,
    Uploaded,
    Failed,
}

fn build_dataloop_client(settings: &DataloopSettingsSnapshot) -> Option<DataloopClient> {
    let host = non_empty(Some(&settings.host))?;
    let access_key = settings
        .access_key
        .as_deref()
        .and_then(|v| non_empty(Some(v)))?;
    DataloopClient::new(&host, &access_key).ok()
}

// PLACEHOLDER_RUNTIME_UPLOAD

fn upload_episode(
    client: &DataloopClient,
    settings: &DataloopSettingsSnapshot,
    request: &EpisodeReadyRequest,
) -> Result<String, Box<dyn Error>> {
    let _base_url = required_setting(&settings.host, "host")?;
    let project_id = required_setting(&settings.project_id, "project ID")?;
    let _access_key = required_secret(&settings.access_key, "access key")?;

    let files = collect_files(&request.staging_dir)?;
    if files.is_empty() {
        return Err(format!("staging dir is empty: {}", request.staging_dir.display()).into());
    }

    let tags_json = format!(
        r#"{{"episode_index":"{}","source":"rollio"}}"#,
        request.episode_index
    );

    let episode_id = upload_files_to_dataloop(client, &project_id, &tags_json, &files)?;
    fs::remove_dir_all(&request.staging_dir).ok();
    Ok(episode_id)
}

fn upload_spilled_episode_dir(
    client: &DataloopClient,
    settings: &DataloopSettingsSnapshot,
    episode_dir: &Path,
) -> Result<String, Box<dyn Error>> {
    let _base_url = required_setting(&settings.host, "host")?;
    let project_id = required_setting(&settings.project_id, "project ID")?;
    let _access_key = required_secret(&settings.access_key, "access key")?;

    let files = collect_files(episode_dir)?;
    if files.is_empty() {
        return Err(format!("spilled episode dir is empty: {}", episode_dir.display()).into());
    }

    let tags_json = format!(
        r#"{{"source":"rollio","spill_dir":"{}"}}"#,
        episode_dir
            .file_name()
            .and_then(|name| name.to_str())
            .unwrap_or("episode")
    );

    upload_files_to_dataloop(client, &project_id, &tags_json, &files)
}

fn upload_files_to_dataloop(
    client: &DataloopClient,
    project_id: &str,
    tags_json: &str,
    files: &[PathBuf],
) -> Result<String, Box<dyn Error>> {
    let anchor = &files[0];
    let result = client
        .create_episode(anchor, project_id, tags_json)
        .map_err(|e| io::Error::other(format!("create_episode failed: {e}")))?;

    if files.len() > 1 {
        let metadata = client
            .get_episode(&result.episode_id)
            .map_err(|e| io::Error::other(format!("get_episode failed: {e}")))?;

        let remaining: Vec<&Path> = files[1..].iter().map(|p| p.as_path()).collect();
        let upload_result = client
            .upload_to_episode(&remaining, &metadata.episode_path, &metadata.bucket)
            .map_err(|e| io::Error::other(format!("upload_to_episode failed: {e}")))?;

        if upload_result.failed > 0 {
            return Err(format!("upload_to_episode: {} files failed", upload_result.failed).into());
        }
    }

    Ok(result.episode_id)
}

fn collect_episode_dirs(spill_dir: &Path) -> Result<Vec<PathBuf>, Box<dyn Error>> {
    if !spill_dir.exists() {
        return Ok(Vec::new());
    }
    let mut dirs = Vec::new();
    for entry in fs::read_dir(spill_dir)? {
        let path = entry?.path();
        if path.is_dir() && fs::read_dir(&path)?.next().is_some() {
            dirs.push(path);
        }
    }
    dirs.sort();
    Ok(dirs)
}

fn collect_files(dir: &Path) -> Result<Vec<PathBuf>, Box<dyn Error>> {
    let mut files = Vec::new();
    collect_files_recursive(dir, &mut files)?;
    files.sort();
    Ok(files)
}

fn collect_files_recursive(dir: &Path, out: &mut Vec<PathBuf>) -> Result<(), Box<dyn Error>> {
    for entry in fs::read_dir(dir)? {
        let entry = entry?;
        let path = entry.path();
        if path.is_dir() {
            collect_files_recursive(&path, out)?;
        } else {
            out.push(path);
        }
    }
    Ok(())
}

/// Move a failed-upload episode out of the (RAM-backed) staging dir into the
/// persistent spill dir as `episode_<idx>/`, so storage can retry it later and
/// `/dev/shm` is freed. Returns the spill path on success.
fn spill_episode(
    request: &EpisodeReadyRequest,
    spill_dir: &Path,
) -> Result<String, Box<dyn Error>> {
    let dest = spill_dir.join(format!("episode_{:06}", request.episode_index));
    if dest.exists() {
        fs::remove_dir_all(&dest).ok();
    }
    if let Some(parent) = dest.parent() {
        fs::create_dir_all(parent)?;
    }
    move_path(&request.staging_dir, &dest)?;
    Ok(dest.to_string_lossy().into_owned())
}

/// Move `src` to `dst`, preferring an atomic `rename` and falling back to a
/// recursive copy + delete across filesystems. Mirrors the helper in
/// `storage/local`.
fn move_path(src: &Path, dst: &Path) -> io::Result<()> {
    match fs::rename(src, dst) {
        Ok(()) => Ok(()),
        // Cross-device link: the spill dir lives on a different filesystem
        // than the staging dir (e.g. /dev/shm -> /var/lib). Copy then delete.
        Err(e) if e.raw_os_error() == Some(libc_exdev()) => {
            copy_recursive(src, dst)?;
            if src.is_dir() {
                fs::remove_dir_all(src)?;
            } else {
                fs::remove_file(src)?;
            }
            Ok(())
        }
        Err(e) => Err(e),
    }
}

#[cfg(unix)]
fn libc_exdev() -> i32 {
    18 // EXDEV on Linux and BSDs
}

fn copy_recursive(src: &Path, dst: &Path) -> io::Result<()> {
    if src.is_dir() {
        fs::create_dir_all(dst)?;
        for entry in fs::read_dir(src)? {
            let entry = entry?;
            copy_recursive(&entry.path(), &dst.join(entry.file_name()))?;
        }
        Ok(())
    } else {
        fs::copy(src, dst).map(|_| ())
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    fn test_config(state_id: &str) -> StorageRuntimeConfig {
        StorageRuntimeConfig {
            process_id: "storage-dataloop".into(),
            backend: StorageBackend::Dataloop,
            state_id: Some(state_id.into()),
            output_path: None,
            endpoint: Some("https://dataloop.example".into()),
            queue_size: 2,
            dataloop_token: Some("secret-token-1234".into()),
            dataloop_project_id: Some("project-1".into()),
            spill_dir: None,
        }
    }

    #[test]
    fn spill_episode_moves_staging_dir_into_spill_root() {
        let staging_root = tempfile::tempdir().expect("staging tempdir");
        let spill_root = tempfile::tempdir().expect("spill tempdir");

        let staging_dir = staging_root.path().join("episode_000007");
        fs::create_dir_all(&staging_dir).expect("create staging dir");
        fs::write(staging_dir.join("episode.mcap"), b"payload").expect("write mcap");

        let request = EpisodeReadyRequest {
            episode_index: 7,
            staging_dir: staging_dir.clone(),
        };

        let spill_path = spill_episode(&request, spill_root.path()).expect("spill should succeed");

        let dest = spill_root.path().join("episode_000007");
        assert_eq!(spill_path, dest.to_string_lossy());
        assert!(
            dest.join("episode.mcap").exists(),
            "episode file should be moved into the spill dir"
        );
        assert_eq!(fs::read(dest.join("episode.mcap")).unwrap(), b"payload");
        assert!(
            !staging_dir.exists(),
            "staging dir should be removed after spill"
        );
    }

    #[test]
    fn collect_episode_dirs_returns_non_empty_spill_dirs() {
        let root = tempfile::tempdir().expect("tempdir");
        let ep = root.path().join("episode_000001");
        fs::create_dir_all(&ep).unwrap();
        fs::write(ep.join("episode.mcap"), b"x").unwrap();
        fs::create_dir_all(root.path().join("episode_000002")).unwrap();
        fs::write(root.path().join("note.txt"), b"not an episode dir").unwrap();

        let dirs = collect_episode_dirs(root.path()).expect("collect");
        assert_eq!(dirs, vec![ep]);
    }

    #[test]
    fn collect_episode_dirs_on_missing_dir_is_empty() {
        let root = tempfile::tempdir().expect("tempdir");
        let missing = root.path().join("missing");
        assert!(collect_episode_dirs(&missing).expect("collect").is_empty());
    }

    #[test]
    fn sidecar_replace_masks_secret_and_persists() {
        let root = tempfile::tempdir().expect("tempdir");
        let state = DataloopConfigState::load_with_root(&test_config("project one"), root.path())
            .expect("load");
        assert_eq!(state.host, "https://dataloop.example");
        assert_eq!(
            access_key_hint(&state.access_key).as_deref(),
            Some("****1234")
        );

        let request = DataloopConfigRequest::try_new(
            r#"{"action":"replace","base_revision":0,"host":"https://new.example","project_id":"p2","access_key":"new-secret-9999"}"#,
        )
        .expect("request");
        let response = handle_dataloop_config_request(&Arc::new(Mutex::new(state)), &request);
        let value: serde_json::Value = serde_json::from_str(response.as_str()).expect("json");
        assert_eq!(value["type"], "dataloop_config_state");
        assert_eq!(value["revision"], 1);
        assert_eq!(value["host"], "https://new.example");
        assert_eq!(value["project_id"], "p2");
        assert_eq!(value["access_key_present"], true);
        assert_eq!(value["access_key_hint"], "****9999");
        assert_eq!(value.get("access_key"), None);

        let reloaded =
            DataloopConfigState::load_with_root(&test_config("project one"), root.path())
                .expect("reload");
        assert_eq!(reloaded.revision, 1);
        assert_eq!(reloaded.host, "https://new.example");
        assert_eq!(reloaded.access_key.as_deref(), Some("new-secret-9999"));

        #[cfg(unix)]
        {
            use std::os::unix::fs::PermissionsExt;
            let mode = fs::metadata(&reloaded.path).unwrap().permissions().mode() & 0o777;
            assert_eq!(mode, 0o600);
        }
    }

    #[test]
    fn replace_rejects_stale_revision_with_current_values() {
        let root = tempfile::tempdir().expect("tempdir");
        let state = Arc::new(Mutex::new(
            DataloopConfigState::load_with_root(&test_config("conflict"), root.path())
                .expect("load"),
        ));
        let first = DataloopConfigRequest::try_new(
            r#"{"action":"replace","base_revision":0,"host":"https://a.example","project_id":"a"}"#,
        )
        .unwrap();
        handle_dataloop_config_request(&state, &first);

        let stale = DataloopConfigRequest::try_new(
            r#"{"action":"replace","base_revision":0,"host":"https://b.example","project_id":"b"}"#,
        )
        .unwrap();
        let response = handle_dataloop_config_request(&state, &stale);
        let value: serde_json::Value = serde_json::from_str(response.as_str()).expect("json");
        assert_eq!(value["type"], "dataloop_config_error");
        assert_eq!(value["revision"], 1);
        assert_eq!(value["host"], "https://a.example");
    }

    #[test]
    fn check_transient_fields_does_not_replace_or_persist_config() {
        let root = tempfile::tempdir().expect("tempdir");
        let state = Arc::new(Mutex::new(
            DataloopConfigState::load_with_root(&test_config("check only"), root.path())
                .expect("load"),
        ));
        let request = DataloopConfigRequest::try_new(
            r#"{"action":"check","host":"","project_id":"candidate","clear_access_key":true}"#,
        )
        .unwrap();

        let response = handle_dataloop_config_request(&state, &request);
        let value: serde_json::Value = serde_json::from_str(response.as_str()).expect("json");
        assert_eq!(value["type"], "dataloop_config_state");
        assert_eq!(value["revision"], 0);
        assert_eq!(value["host"], "https://dataloop.example");
        assert_eq!(value["project_id"], "project-1");
        assert_eq!(value["network_status"], "missing");
        assert_eq!(value["auth_status"], "missing");

        let state = state.lock().unwrap();
        assert_eq!(state.host, "https://dataloop.example");
        assert_eq!(state.project_id, "project-1");
        assert_eq!(state.access_key.as_deref(), Some("secret-token-1234"));
        assert_eq!(state.network_status, "unknown");
        assert_eq!(state.auth_status, "unknown");
        assert!(!state.path.exists());
    }

    #[test]
    fn network_target_parses_common_urls() {
        assert_eq!(
            NetworkTarget::parse("https://dl.example/api").unwrap(),
            NetworkTarget {
                host: "dl.example".into(),
                port: 443,
            }
        );
        assert_eq!(
            NetworkTarget::parse("http://localhost:8080").unwrap(),
            NetworkTarget {
                host: "localhost".into(),
                port: 8080,
            }
        );
        assert_eq!(
            NetworkTarget::parse("https://[::1]:8443/v1").unwrap(),
            NetworkTarget {
                host: "::1".into(),
                port: 8443,
            }
        );
    }
}
