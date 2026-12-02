use crate::process::{ChildSpec, ResolvedCommand};
use crate::runtime_paths::{
    default_device_executable_name, resolve_program, resolve_registered_program,
};
use rollio_types::config::{
    AssemblerRuntimeConfigV2, BinaryDeviceConfig, CollectionMode, DeviceChannelConfigV2,
    EncoderRuntimeConfigV2, ProjectConfig, StorageRuntimeConfig, TeleopControlGroupRuntimeConfigV2,
    TeleopRuntimeConfigV2,
};
use std::collections::HashSet;
use std::error::Error;
use std::ffi::OsString;
use std::net::TcpListener;
use std::path::{Component, Path, PathBuf};
use std::process::Command;

/// Resolve a user-facing path string from the project config against the
/// invocation cwd of the controller. Absolute paths are returned unchanged;
/// relative paths are joined onto `invocation_cwd` and lexically normalized
/// (collapsing `.` / `..`) so that downstream children — which we spawn with
/// a different cwd (`state_dir`) — see the path the user expected.
pub(crate) fn resolve_invocation_relative_path(value: &str, invocation_cwd: &Path) -> String {
    let path = Path::new(value);
    let joined = if path.is_absolute() {
        path.to_path_buf()
    } else {
        invocation_cwd.join(path)
    };
    normalize_lexical(&joined).to_string_lossy().into_owned()
}

fn normalize_lexical(path: &Path) -> PathBuf {
    let mut out = PathBuf::new();
    for component in path.components() {
        match component {
            Component::CurDir => {}
            Component::ParentDir => {
                if !out.pop() {
                    out.push(component.as_os_str());
                }
            }
            other => out.push(other.as_os_str()),
        }
    }
    if out.as_os_str().is_empty() {
        out.push(".");
    }
    out
}

fn reserve_all_interface_port() -> Result<u16, Box<dyn Error>> {
    let listener = TcpListener::bind(("0.0.0.0", 0))?;
    Ok(listener.local_addr()?.port())
}

pub(crate) fn build_collect_specs(
    config: &ProjectConfig,
    workspace_root: &Path,
    share_root: &Path,
    child_working_dir: &Path,
    current_exe_dir: &Path,
    invocation_cwd: &Path,
) -> Result<Vec<ChildSpec>, Box<dyn Error>> {
    let mut specs =
        build_preview_specs(config, workspace_root, child_working_dir, current_exe_dir)?;

    // The control server hosts the long-lived control plane WebSocket and
    // forwards episode commands / status / backpressure via iceoryx2. The
    // visualizer is now read-only.
    let control_port = reserve_all_interface_port()?;
    specs.push(build_control_server_spec(
        ControlServerRole::Collect,
        control_port,
        config.storage.backend == rollio_types::config::StorageBackend::Dataloop,
        workspace_root,
        child_working_dir,
        current_exe_dir,
    )?);

    // Encoders are now spawned by `build_preview_specs` (so the preview
    // tap is also alive in setup/identifying mode). Adding them again
    // here would double-spawn each encoder process and break iceoryx2
    // service negotiation.
    let embedded_config_toml = toml::to_string(config)?;
    let assembler_config = config.assembler_runtime_config_v2(embedded_config_toml);
    let mut assembler_spec = build_assembler_spec(
        &assembler_config,
        workspace_root,
        child_working_dir,
        current_exe_dir,
    )?;
    forward_runtime_env(&mut assembler_spec, config);
    specs.push(assembler_spec);

    let storage_config = config.storage_runtime_config();
    specs.push(build_storage_spec(
        &storage_config,
        config.episode.format,
        workspace_root,
        child_working_dir,
        current_exe_dir,
        invocation_cwd,
    )?);

    let mut ui_runtime_config = config.ui_runtime_config();
    if ui_runtime_config.control_websocket_url.is_none() {
        ui_runtime_config.control_websocket_url = Some(format!("ws://127.0.0.1:{control_port}"));
    }
    let web_bundle_dir = share_root.join("ui/web/dist");
    let web_index = web_bundle_dir.join("index.html");
    if !web_index.exists() {
        return Err(format!(
            "Web UI bundle not found at {}. Run `./build.py build` first, \
             or set ROLLIO_SHARE_DIR.",
            web_index.display()
        )
        .into());
    }

    ui_runtime_config
        .preview_websocket_url
        .as_ref()
        .ok_or("ui runtime config did not produce an upstream preview websocket url")?;
    ui_runtime_config
        .control_websocket_url
        .as_ref()
        .ok_or("ui runtime config did not produce an upstream control websocket url")?;
    eprintln!(
        "rollio: web ui available at {}",
        ui_browser_url(&ui_runtime_config.http_host, ui_runtime_config.http_port)
    );
    specs.push(ChildSpec {
        id: "ui".into(),
        command: ResolvedCommand {
            program: resolve_program(
                current_exe_dir.join("rollio-web-gateway"),
                "rollio-web-gateway",
            ),
            args: vec![
                OsString::from("--config-inline"),
                OsString::from(toml::to_string(&ui_runtime_config)?),
                OsString::from("--asset-dir"),
                web_bundle_dir.into_os_string(),
            ],
        },
        working_directory: child_working_dir.to_path_buf(),
        inherit_stdio: false,
        env: Vec::new(),
    });

    Ok(specs)
}

pub(crate) fn build_preview_specs(
    config: &ProjectConfig,
    workspace_root: &Path,
    child_working_dir: &Path,
    current_exe_dir: &Path,
) -> Result<Vec<ChildSpec>, Box<dyn Error>> {
    let mut specs = Vec::new();

    specs.push(build_visualizer_spec(
        config,
        workspace_root,
        child_working_dir,
        current_exe_dir,
    )?);

    for device in runtime_device_configs(&config.devices)? {
        specs.push(build_device_spec(
            &device,
            workspace_root,
            child_working_dir,
            current_exe_dir,
        )?);
    }

    // metadata-cora is spawned via the setup-selected cora device flow (P6);
    // the old singleton writer spawn was removed in P5.

    // The visualizer subscribes to each camera's preview tap, which is
    // published by the encoder process — not the camera driver itself.
    // The encoder is a no-op outside an active recording (no codec work),
    // but it still produces the always-on RGB24 preview tap. Spawning it
    // here means setup/identifying mode also gets live camera previews.
    for encoder_config in config.encoder_runtime_configs_v2() {
        specs.push(build_encoder_spec(
            &encoder_config,
            workspace_root,
            child_working_dir,
            current_exe_dir,
        )?);
    }

    if config.mode == CollectionMode::Teleop {
        for group_config in config.teleop_control_group_runtime_configs_v2() {
            specs.push(build_teleop_coordinator_spec(
                &group_config,
                workspace_root,
                child_working_dir,
                current_exe_dir,
            )?);
        }
        for teleop_config in config.teleop_runtime_configs_v2() {
            specs.push(build_teleop_spec(
                &teleop_config,
                workspace_root,
                child_working_dir,
                current_exe_dir,
            )?);
        }
    }

    for spec in &mut specs {
        forward_runtime_env(spec, config);
    }

    Ok(specs)
}

pub(crate) fn build_teleop_coordinator_spec(
    config: &TeleopControlGroupRuntimeConfigV2,
    _workspace_root: &Path,
    child_working_dir: &Path,
    current_exe_dir: &Path,
) -> Result<ChildSpec, Box<dyn Error>> {
    let inline_config = toml::to_string(config)?;
    Ok(ChildSpec {
        id: format!("teleop-coordinator-{}", config.group_id),
        command: ResolvedCommand {
            program: resolve_program(
                current_exe_dir.join("rollio-teleop-router"),
                "rollio-teleop-router",
            ),
            args: vec![
                OsString::from("coordinate"),
                OsString::from("--config-inline"),
                OsString::from(inline_config),
            ],
        },
        working_directory: child_working_dir.to_path_buf(),
        inherit_stdio: false,
        env: Vec::new(),
    })
}

/// Forward `[runtime]` flags to a child as env vars so the pipeline
/// processes don't need to re-parse the project TOML. Currently just
/// `advanced_pipeline_logs`; expand as more global toggles land.
fn forward_runtime_env(spec: &mut ChildSpec, config: &ProjectConfig) {
    if config.runtime.advanced_pipeline_logs {
        spec.env.push((
            OsString::from(rollio_types::config::RuntimeConfig::ENV_ADVANCED_PIPELINE_LOGS),
            OsString::from("1"),
        ));
    }
}

/// Sensors split one-process-per-topic: imu/tactile/gripper/button. Each
/// enabled channel becomes its own `BinaryDeviceConfig` (one process per
/// relayed topic). camera-cora is NOT here — it is a pass-through relay device
/// (one process per physical camera, see [`is_passthrough_cora_device`]).
fn is_split_cora_sensor_device(executable_name: &str) -> bool {
    matches!(
        executable_name,
        "rollio-device-imu-cora"
            | "rollio-device-tactile-cora"
            | "rollio-device-gripper-cora"
            | "rollio-device-button-cora"
    )
}

/// metadata-cora must be a SINGLE aggregating process: its latched
/// `RECORDING_METADATA` output (history=1) would be clobbered by a second
/// writer, so all selected metadata channels share one process.
fn is_aggregated_cora_device(executable_name: &str) -> bool {
    executable_name == "rollio-device-metadata-cora"
}

/// camera-cora: one process per physical camera, aggregating its 4 channels
/// (left/right × raw/h264). Unlike the split sensors it is not fanned out
/// per-topic, and unlike metadata-cora it is not globally aggregated — each
/// camera-cora device passes through untouched as its own relay process.
fn is_passthrough_cora_device(executable_name: &str) -> bool {
    executable_name == "rollio-device-camera-cora"
}

/// Every cora driver that consumes the iceoryx2 relay published by the single
/// `rollio-cora-bridge`: the split sensors (imu/tactile/gripper/button), the
/// aggregated metadata-cora, and the pass-through camera-cora. No cora driver
/// owns a DDS participant any more — they all consume the bridge relay. Single
/// source of truth for the relay-cora driver-name set; `cora_bridge` uses it to
/// decide whether a run needs the bridge.
pub(crate) fn is_relay_cora_executable(executable_name: &str) -> bool {
    is_split_cora_sensor_device(executable_name)
        || is_aggregated_cora_device(executable_name)
        || is_passthrough_cora_device(executable_name)
}

/// Resolve the executable name for a device: an explicit `executable`
/// override, else the driver's conventional default. Used wherever the
/// runtime needs to classify a device by its binary.
fn resolved_executable_name(device: &BinaryDeviceConfig) -> String {
    device
        .executable
        .clone()
        .unwrap_or_else(|| default_device_executable_name(&device.driver))
}

fn runtime_device_configs(
    devices: &[BinaryDeviceConfig],
) -> Result<Vec<BinaryDeviceConfig>, Box<dyn Error>> {
    let mut out: Vec<BinaryDeviceConfig> = Vec::with_capacity(devices.len());
    // Aggregate state for metadata-cora: index into `out` + dedup set for
    // channel_types within the single aggregated device.
    let mut metadata_aggregate: Option<(usize, HashSet<String>)> = None;
    // Dedup set for split-device process identities (`name`/`id`/`bus_root`),
    // shared across ALL source devices so two same-channel_type channels can
    // never silently clobber each other's bus_root.
    let mut split_identities: HashSet<String> = HashSet::new();

    for device in devices {
        let executable_name = resolved_executable_name(device);

        if is_split_cora_sensor_device(&executable_name) {
            for channel in device.channels.iter().filter(|channel| channel.enabled) {
                out.push(split_cora_channel_device(
                    device,
                    channel,
                    &mut split_identities,
                ));
            }
            continue;
        }

        if is_aggregated_cora_device(&executable_name) {
            match metadata_aggregate.as_mut() {
                Some((idx, used)) => {
                    let aggregate = &mut out[*idx];
                    append_aggregated_metadata_channels(aggregate, device, used);
                }
                None => {
                    let mut used = HashSet::new();
                    let mut aggregate = new_aggregated_metadata_device(device);
                    append_aggregated_metadata_channels(&mut aggregate, device, &mut used);
                    let idx = out.len();
                    out.push(aggregate);
                    metadata_aggregate = Some((idx, used));
                }
            }
            continue;
        }

        // Non-cora (and camera-cora) devices pass through untouched.
        out.push(device.clone());
    }

    // Invariant: at most one metadata-cora device in the output. The merge
    // above guarantees this for any number of metadata source devices; this
    // guard catches a regression should the merge logic ever change.
    let metadata_outputs = out
        .iter()
        .filter(|d| is_aggregated_cora_device(&resolved_executable_name(d)))
        .count();
    if metadata_outputs > 1 {
        return Err(format!(
            "runtime_device_configs produced {metadata_outputs} metadata-cora devices; \
             metadata-cora must be a single aggregating process"
        )
        .into());
    }

    Ok(out)
}

/// Build a one-channel device spec for a split cora sensor channel. The emitted
/// config gets a unique `name`/`id`/`bus_root` (process identity), while the
/// channel carries `rollio_bus_root`/`rollio_channel_type` pinned to the SOURCE
/// device's bus_root + original channel_type so the relay driver's bus binding
/// (and thus downstream recording service names) stay identical to the
/// un-split single-device case.
///
/// Intent: one process per enabled channel; the derived process identity
/// (`name`/`id`/`bus_root`) MUST stay unique across the WHOLE selection.
/// Discovery guarantees channel_type is unique within a source device, but a
/// hand-edited config could violate that, so the derived identity is run
/// through the shared `used` dedup set (a `_2`/`_3` suffix is appended on
/// collision) rather than silently sharing a bus_root.
fn split_cora_channel_device(
    device: &BinaryDeviceConfig,
    channel: &DeviceChannelConfigV2,
    used: &mut HashSet<String>,
) -> BinaryDeviceConfig {
    let unique_name = unique_dunder_identity(&device.name, &channel.channel_type, used);

    let mut split_channel = channel.clone();
    split_channel.extra.insert(
        "rollio_bus_root".into(),
        toml::Value::String(device.bus_root.clone()),
    );
    split_channel.extra.insert(
        "rollio_channel_type".into(),
        toml::Value::String(channel.channel_type.clone()),
    );

    let mut extra = device.extra.clone();
    extra.insert(
        "cora_participant_name".into(),
        toml::Value::String(format!("rollio_{}", unique_name.replace('-', "_"))),
    );

    BinaryDeviceConfig {
        name: unique_name.clone(),
        executable: device.executable.clone(),
        driver: device.driver.clone(),
        id: unique_name.clone(),
        bus_root: unique_name,
        dds_domain_id: device.dds_domain_id,
        dds_shm_segment_size: device.dds_shm_segment_size,
        dds_callback_threads: device.dds_callback_threads,
        channels: vec![split_channel],
        extra,
    }
}

fn new_aggregated_metadata_device(device: &BinaryDeviceConfig) -> BinaryDeviceConfig {
    let driver_id = device.driver.replace('-', "_");
    let name = format!("{driver_id}_aggregate");
    let mut extra = device.extra.clone();
    extra.insert(
        "cora_participant_name".into(),
        toml::Value::String(format!("rollio_{driver_id}_aggregate")),
    );
    BinaryDeviceConfig {
        name: name.clone(),
        executable: device.executable.clone(),
        driver: device.driver.clone(),
        id: format!("{driver_id}_aggregate"),
        bus_root: name,
        dds_domain_id: device.dds_domain_id,
        dds_shm_segment_size: device.dds_shm_segment_size,
        dds_callback_threads: device.dds_callback_threads,
        channels: Vec::new(),
        extra,
    }
}

fn append_aggregated_metadata_channels(
    aggregate: &mut BinaryDeviceConfig,
    device: &BinaryDeviceConfig,
    used: &mut HashSet<String>,
) {
    for channel in device.channels.iter().filter(|channel| channel.enabled) {
        let mut merged = channel.clone();
        // Keep cora_topic / channel_kind extra verbatim; only rewrite
        // channel_type to stay unique within the single aggregate device.
        merged.channel_type = unique_group_channel_type(&device.name, &channel.channel_type, used);
        aggregate.channels.push(merged);
    }
}

fn unique_group_channel_type(
    device_name: &str,
    channel_type: &str,
    used: &mut HashSet<String>,
) -> String {
    unique_dunder_identity(device_name, channel_type, used)
}

/// Derive a collision-free `{left}__{right}` identity (slashes/spaces folded to
/// `_`), threading `used` to append a `_2`/`_3` suffix when the base is already
/// taken. Shared by the metadata-aggregate channel_type dedup and the
/// split-device process-identity dedup so both stay unique under the same rule.
fn unique_dunder_identity(left: &str, right: &str, used: &mut HashSet<String>) -> String {
    let base = format!(
        "{}__{}",
        left.replace(['/', ' '], "_"),
        right.replace(['/', ' '], "_")
    );
    if used.insert(base.clone()) {
        return base;
    }
    for n in 2.. {
        let candidate = format!("{base}_{n}");
        if used.insert(candidate.clone()) {
            return candidate;
        }
    }
    unreachable!("unbounded suffix search must produce a unique identity")
}

pub(crate) fn build_visualizer_spec(
    config: &ProjectConfig,
    _workspace_root: &Path,
    child_working_dir: &Path,
    current_exe_dir: &Path,
) -> Result<ChildSpec, Box<dyn Error>> {
    let visualizer_config = toml::to_string(&config.visualizer_runtime_config_v2())?;
    Ok(ChildSpec {
        id: "visualizer".into(),
        command: ResolvedCommand {
            program: resolve_program(
                current_exe_dir.join("rollio-visualizer"),
                "rollio-visualizer",
            ),
            args: vec![
                OsString::from("--config-inline"),
                OsString::from(visualizer_config),
            ],
        },
        working_directory: child_working_dir.to_path_buf(),
        inherit_stdio: false,
        env: Vec::new(),
    })
}

/// Role that the control server plays in the lifecycle.
///
/// The control server forwards UI commands and state for either the setup
/// wizard or the collect session. Both roles share the same binary, but
/// subscribe to/publish on different iceoryx2 services.
#[derive(Debug, Clone, Copy)]
pub(crate) enum ControlServerRole {
    Setup,
    Collect,
}

impl ControlServerRole {
    fn as_toml_value(self) -> &'static str {
        match self {
            Self::Setup => "setup",
            Self::Collect => "collect",
        }
    }
}

pub(crate) fn build_control_server_spec(
    role: ControlServerRole,
    port: u16,
    dataloop_config_enabled: bool,
    _workspace_root: &Path,
    child_working_dir: &Path,
    current_exe_dir: &Path,
) -> Result<ChildSpec, Box<dyn Error>> {
    let inline_config = format!(
        "port = {port}\nrole = \"{}\"\ndataloop_config_enabled = {dataloop_config_enabled}\n",
        role.as_toml_value()
    );
    Ok(ChildSpec {
        id: "control-server".into(),
        command: ResolvedCommand {
            program: resolve_program(
                current_exe_dir.join("rollio-control-server"),
                "rollio-control-server",
            ),
            args: vec![
                OsString::from("--config-inline"),
                OsString::from(inline_config),
            ],
        },
        working_directory: child_working_dir.to_path_buf(),
        inherit_stdio: false,
        env: Vec::new(),
    })
}

pub(crate) fn build_device_spec(
    device: &BinaryDeviceConfig,
    workspace_root: &Path,
    child_working_dir: &Path,
    current_exe_dir: &Path,
) -> Result<ChildSpec, Box<dyn Error>> {
    let inline_config = toml::to_string(device)?;
    let executable_name = device
        .executable
        .clone()
        .unwrap_or_else(|| default_device_executable_name(&device.driver));
    let program = resolve_registered_program(&executable_name, workspace_root, current_exe_dir);
    let common_args = vec![
        OsString::from("run"),
        OsString::from("--config-inline"),
        OsString::from(inline_config),
    ];

    // No cora device owns a DDS participant any more: sensors, metadata and
    // camera all consume the bridge relay over iceoryx2. The single bridge is
    // the only DDS participant and resolves its own domain at spawn time (see
    // `cora_bridge`), so no per-device ROLLIO_DDS_DOMAIN_ID is injected here.
    let env: Vec<(OsString, OsString)> = Vec::new();

    Ok(ChildSpec {
        id: format!("device-{}", device.name),
        command: ResolvedCommand {
            program,
            args: common_args,
        },
        working_directory: child_working_dir.to_path_buf(),
        inherit_stdio: false,
        env,
    })
}

pub(crate) fn build_teleop_spec(
    config: &TeleopRuntimeConfigV2,
    _workspace_root: &Path,
    child_working_dir: &Path,
    current_exe_dir: &Path,
) -> Result<ChildSpec, Box<dyn Error>> {
    let inline_config = toml::to_string(config)?;

    Ok(ChildSpec {
        id: format!("teleop-{}", config.process_id),
        command: ResolvedCommand {
            program: resolve_program(
                current_exe_dir.join("rollio-teleop-router"),
                "rollio-teleop-router",
            ),
            args: vec![
                OsString::from("run"),
                OsString::from("--config-inline"),
                OsString::from(inline_config),
            ],
        },
        working_directory: child_working_dir.to_path_buf(),
        inherit_stdio: false,
        env: Vec::new(),
    })
}

pub(crate) fn build_encoder_spec(
    config: &EncoderRuntimeConfigV2,
    _workspace_root: &Path,
    child_working_dir: &Path,
    current_exe_dir: &Path,
) -> Result<ChildSpec, Box<dyn Error>> {
    let inline_config = toml::to_string(config)?;
    let binary = encoder_binary_for(config, current_exe_dir);
    Ok(ChildSpec {
        id: format!(
            "encoder-{}-{}",
            config.role.as_str(),
            config.channel_id.replace('/', "-")
        ),
        command: ResolvedCommand {
            program: resolve_program(current_exe_dir.join(binary), binary),
            args: vec![
                OsString::from("run"),
                OsString::from("--config-inline"),
                OsString::from(inline_config),
            ],
        },
        working_directory: child_working_dir.to_path_buf(),
        inherit_stdio: false,
        env: Vec::new(),
    })
}

/// Select the encoder binary based on the configured backend.
/// `HorizonX5` routes to the dedicated `rollio-encoder-x5` binary;
/// `Auto` checks whether the X5 binary is installed (it has higher
/// priority than the software backends); all other backends use the
/// default `rollio-encoder`.
fn encoder_binary_for(config: &EncoderRuntimeConfigV2, exe_dir: &Path) -> &'static str {
    use rollio_types::config::EncoderBackend;
    let backend = config
        .recording
        .as_ref()
        .map(|r| r.backend)
        .or_else(|| config.preview.as_ref().map(|p| p.backend))
        .unwrap_or_default();
    match backend {
        EncoderBackend::HorizonX5 => "rollio-encoder-x5",
        EncoderBackend::Auto => {
            let x5_path = exe_dir.join("rollio-encoder-x5");
            if x5_path.exists() && probe_encoder_has_backend(&x5_path, EncoderBackend::HorizonX5) {
                "rollio-encoder-x5"
            } else {
                "rollio-encoder"
            }
        }
        _ => "rollio-encoder",
    }
}

/// Run `<binary> probe --json` and check whether the given backend is
/// reported as available. Returns false on any failure (missing binary,
/// timeout, parse error, or backend not available).
fn probe_encoder_has_backend(binary: &Path, target: rollio_types::config::EncoderBackend) -> bool {
    use rollio_types::config::EncoderCapabilityReport;

    let output = match Command::new(binary)
        .args(["probe", "--json"])
        .stdin(std::process::Stdio::null())
        .stdout(std::process::Stdio::piped())
        .stderr(std::process::Stdio::null())
        .spawn()
    {
        Ok(child) => {
            // Give the probe 5 seconds — it should be near-instant (just a
            // dlopen check + codec enumeration).
            match child.wait_with_output() {
                Ok(o) => o,
                Err(_) => return false,
            }
        }
        Err(_) => return false,
    };

    if !output.status.success() {
        return false;
    }

    let report: EncoderCapabilityReport = match serde_json::from_slice(&output.stdout) {
        Ok(r) => r,
        Err(_) => return false,
    };

    report
        .codecs
        .iter()
        .any(|cap| cap.backend == target && cap.available)
}

pub(crate) fn build_assembler_spec(
    config: &AssemblerRuntimeConfigV2,
    _workspace_root: &Path,
    child_working_dir: &Path,
    current_exe_dir: &Path,
) -> Result<ChildSpec, Box<dyn Error>> {
    let inline_config = toml::to_string(config)?;
    let binary = assembler_binary_for(config.format)?;
    Ok(ChildSpec {
        id: "assembler".into(),
        command: ResolvedCommand {
            program: resolve_program(current_exe_dir.join(binary), binary),
            args: vec![
                OsString::from("run"),
                OsString::from("--config-inline"),
                OsString::from(inline_config),
            ],
        },
        working_directory: child_working_dir.to_path_buf(),
        inherit_stdio: false,
        env: Vec::new(),
    })
}

/// Pick the assembler binary for the project's chosen episode
/// format. Returns an error for formats with no implementation
/// (`LeRobotV3_0`).
pub(crate) fn assembler_binary_for(
    format: rollio_types::config::EpisodeFormat,
) -> Result<&'static str, Box<dyn Error>> {
    use rollio_types::config::EpisodeFormat;
    match format {
        EpisodeFormat::LeRobotV2_1 => Ok("rollio-episode-lerobot"),
        EpisodeFormat::Mcap => Ok("rollio-episode-mcap"),
        EpisodeFormat::LeRobotV3_0 => {
            Err("episode.format = lerobot-v3.0 is not implemented yet".into())
        }
    }
}

pub(crate) fn build_storage_spec(
    config: &StorageRuntimeConfig,
    format: rollio_types::config::EpisodeFormat,
    _workspace_root: &Path,
    child_working_dir: &Path,
    current_exe_dir: &Path,
    invocation_cwd: &Path,
) -> Result<ChildSpec, Box<dyn Error>> {
    let mut config = config.clone();
    if let Some(output_path) = config.output_path.as_ref() {
        config.output_path = Some(resolve_invocation_relative_path(
            output_path,
            invocation_cwd,
        ));
    }
    let binary = storage_binary_for(format, config.backend)?;
    let inline_config = toml::to_string(&config)?;
    Ok(ChildSpec {
        id: "storage".into(),
        command: ResolvedCommand {
            program: resolve_program(current_exe_dir.join(binary), binary),
            args: vec![
                OsString::from("run"),
                OsString::from("--config-inline"),
                OsString::from(inline_config),
            ],
        },
        working_directory: child_working_dir.to_path_buf(),
        inherit_stdio: false,
        env: Vec::new(),
    })
}

/// Pick the storage binary for the project's `(format, backend)` pair.
/// User-facing TOML only carries `backend`; the binary distinction
/// between the LeRobot data/tb5z035i/workspaceset-merger and the generic per-episode mover is
/// an internal concern of the controller.
pub(crate) fn storage_binary_for(
    format: rollio_types::config::EpisodeFormat,
    backend: rollio_types::config::StorageBackend,
) -> Result<&'static str, Box<dyn Error>> {
    use rollio_types::config::{EpisodeFormat, StorageBackend};
    match (format, backend) {
        (EpisodeFormat::LeRobotV2_1 | EpisodeFormat::LeRobotV3_0, StorageBackend::Local) => {
            Ok("rollio-storage-local-lerobot")
        }
        (EpisodeFormat::Mcap, StorageBackend::Local) => Ok("rollio-storage-local"),
        (_, StorageBackend::Http) => Err("storage.backend = http is not implemented yet".into()),
        (_, StorageBackend::Dataloop) => Ok("rollio-storage-dataloop"),
    }
}

pub(crate) fn ui_browser_url(host: &str, port: u16) -> String {
    if host.contains(':') && !(host.starts_with('[') && host.ends_with(']')) {
        format!("http://[{host}]:{port}")
    } else {
        format!("http://{host}:{port}")
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use rollio_types::config::{
        ChannelCommandDefaults, DeviceChannelConfigV2, DeviceType, DirectJointCompatibility,
        EpisodeFormat, RobotStateKind, SensorStateKind, StorageBackend, StorageRuntimeConfig,
    };

    #[test]
    fn ui_browser_url_preserves_the_bound_host() {
        assert_eq!(ui_browser_url("0.0.0.0", 3000), "http://0.0.0.0:3000");
        assert_eq!(ui_browser_url("::", 3000), "http://[::]:3000");
        assert_eq!(ui_browser_url("192.0.2.10", 3000), "http://192.0.2.10:3000");
    }

    #[test]
    fn resolve_invocation_relative_path_keeps_absolute_paths() {
        let resolved = resolve_invocation_relative_path("/tmp/output", Path::new("/home/user"));
        assert_eq!(resolved, "/tmp/output");
    }

    #[test]
    fn resolve_invocation_relative_path_joins_relative_against_cwd_and_normalizes() {
        let resolved = resolve_invocation_relative_path("./output", Path::new("/home/user/proj"));
        assert_eq!(resolved, "/home/user/proj/output");

        let nested =
            resolve_invocation_relative_path("data/runs/./latest", Path::new("/srv/rollio"));
        assert_eq!(nested, "/srv/rollio/data/runs/latest");

        let parent = resolve_invocation_relative_path("../shared", Path::new("/srv/rollio/run"));
        assert_eq!(parent, "/srv/rollio/shared");
    }

    #[test]
    fn build_storage_spec_resolves_relative_output_path_against_invocation_cwd() {
        let storage_config = StorageRuntimeConfig {
            process_id: "storage-local-lerobot".into(),
            backend: StorageBackend::Local,
            state_id: None,
            output_path: Some("./output".into()),
            endpoint: None,
            queue_size: 4,
            dataloop_token: None,
            dataloop_project_id: None,
            spill_dir: None,
        };
        let invocation_cwd = Path::new("/home/operator/session-2026-04-21");
        let spec = build_storage_spec(
            &storage_config,
            EpisodeFormat::LeRobotV2_1,
            Path::new("."),
            Path::new("/var/lib/rollio/state"),
            Path::new("."),
            invocation_cwd,
        )
        .expect("storage spec should build");

        let inline = spec.command.args[2].to_string_lossy();
        assert!(
            inline.contains("output_path = \"/home/operator/session-2026-04-21/output\""),
            "expected absolute output_path in inline config, got: {inline}"
        );
        assert!(
            !inline.contains("output_path = \"./output\""),
            "relative output_path should be replaced, got: {inline}"
        );
    }

    #[test]
    fn build_storage_spec_preserves_absolute_output_path() {
        let storage_config = StorageRuntimeConfig {
            process_id: "storage-local-lerobot".into(),
            backend: StorageBackend::Local,
            state_id: None,
            output_path: Some("/data/rollio/output".into()),
            endpoint: None,
            queue_size: 4,
            dataloop_token: None,
            dataloop_project_id: None,
            spill_dir: None,
        };
        let spec = build_storage_spec(
            &storage_config,
            EpisodeFormat::LeRobotV2_1,
            Path::new("."),
            Path::new("/var/lib/rollio/state"),
            Path::new("."),
            Path::new("/home/operator/anything"),
        )
        .expect("storage spec should build");

        let inline = spec.command.args[2].to_string_lossy();
        assert!(
            inline.contains("output_path = \"/data/rollio/output\""),
            "absolute output_path should be preserved, got: {inline}"
        );
    }

    #[test]
    fn build_storage_spec_picks_lerobot_binary_for_lerobot_format() {
        let storage_config = StorageRuntimeConfig {
            process_id: "storage-local-lerobot".into(),
            backend: StorageBackend::Local,
            state_id: None,
            output_path: Some("/tmp/out".into()),
            endpoint: None,
            queue_size: 4,
            dataloop_token: None,
            dataloop_project_id: None,
            spill_dir: None,
        };
        let spec = build_storage_spec(
            &storage_config,
            EpisodeFormat::LeRobotV2_1,
            Path::new("."),
            Path::new("/var/lib/rollio/state"),
            Path::new("."),
            Path::new("/home/operator"),
        )
        .expect("storage spec should build");
        let program = spec.command.program.to_string_lossy();
        assert!(
            program.contains("rollio-storage-local-lerobot"),
            "expected lerobot-specific binary, got: {program}"
        );
    }

    #[test]
    fn build_storage_spec_picks_generic_binary_for_mcap_format() {
        let storage_config = StorageRuntimeConfig {
            process_id: "storage-local".into(),
            backend: StorageBackend::Local,
            state_id: None,
            output_path: Some("/tmp/out".into()),
            endpoint: None,
            queue_size: 4,
            dataloop_token: None,
            dataloop_project_id: None,
            spill_dir: None,
        };
        let spec = build_storage_spec(
            &storage_config,
            EpisodeFormat::Mcap,
            Path::new("."),
            Path::new("/var/lib/rollio/state"),
            Path::new("."),
            Path::new("/home/operator"),
        )
        .expect("storage spec should build");
        let program = spec.command.program.to_string_lossy();
        assert!(
            program.ends_with("rollio-storage-local"),
            "expected generic mover binary, got: {program}",
        );
        assert!(
            !program.contains("rollio-storage-local-lerobot"),
            "MCAP must not spawn the lerobot-specific binary, got: {program}"
        );
    }

    #[test]
    fn build_storage_spec_rejects_http_backend() {
        let storage_config = StorageRuntimeConfig {
            process_id: "storage-http".into(),
            backend: StorageBackend::Http,
            state_id: None,
            output_path: None,
            endpoint: Some("https://example.com/upload".into()),
            queue_size: 4,
            dataloop_token: None,
            dataloop_project_id: None,
            spill_dir: None,
        };
        let err = build_storage_spec(
            &storage_config,
            EpisodeFormat::Mcap,
            Path::new("."),
            Path::new("/var/lib/rollio/state"),
            Path::new("."),
            Path::new("/home/operator"),
        )
        .expect_err("http backend should be rejected with a clear message");
        assert!(format!("{err}").contains("http"));
    }

    #[test]
    fn runtime_device_configs_splits_cora_sensor_driver_per_topic() {
        // Three imu channels (here: three source devices) must yield three
        // separate device specs — one process per topic.
        let devices = vec![
            cora_imu_device("imu_head", "imu_head", "/robot/imu/head/data"),
            cora_imu_device(
                "imu_left_wrist",
                "imu_left_wrist",
                "/robot/imu/left_wrist/data",
            ),
            cora_imu_device(
                "imu_right_wrist",
                "imu_right_wrist",
                "/robot/imu/right_wrist/data",
            ),
        ];

        let runtime_devices = runtime_device_configs(&devices).expect("runtime_device_configs ok");

        assert_eq!(runtime_devices.len(), 3);
        for device in &runtime_devices {
            assert_eq!(device.driver, "imu-cora");
            assert_eq!(device.channels.len(), 1);
        }

        // Distinct cora_topic preserved on each split device.
        let mut topics: Vec<&str> = runtime_devices
            .iter()
            .map(|d| {
                d.channels[0]
                    .extra
                    .get("cora_topic")
                    .and_then(toml::Value::as_str)
                    .expect("cora_topic preserved")
            })
            .collect();
        topics.sort_unstable();
        assert_eq!(
            topics,
            vec![
                "/robot/imu/head/data",
                "/robot/imu/left_wrist/data",
                "/robot/imu/right_wrist/data",
            ]
        );

        // Distinct process identities (name/id/bus_root).
        let mut names: Vec<&str> = runtime_devices.iter().map(|d| d.name.as_str()).collect();
        names.sort_unstable();
        names.dedup();
        assert_eq!(names.len(), 3);

        // The bus binding the relay driver reads must resolve to the original
        // device's bus_root + channel_type so recording service names are
        // identical to the un-split single-device case.
        let head = runtime_devices
            .iter()
            .find(|d| {
                d.channels[0]
                    .extra
                    .get("cora_topic")
                    .and_then(toml::Value::as_str)
                    == Some("/robot/imu/head/data")
            })
            .expect("head split device");
        assert_eq!(
            head.channels[0]
                .extra
                .get("rollio_bus_root")
                .and_then(toml::Value::as_str),
            Some("imu_head")
        );
        assert_eq!(
            head.channels[0]
                .extra
                .get("rollio_channel_type")
                .and_then(toml::Value::as_str),
            Some("imu")
        );
    }

    #[test]
    fn runtime_device_configs_splits_single_multichannel_device_per_topic() {
        // Real input shape: one BinaryDeviceConfig carrying N enabled channels.
        // Each enabled channel must become its own one-process-per-topic spec.
        let devices = vec![cora_imu_device_multi(
            "imu",
            "imu",
            &[
                ("imu_head", "/robot/imu/head/data", true),
                ("imu_left_wrist", "/robot/imu/left_wrist/data", true),
                ("imu_right_wrist", "/robot/imu/right_wrist/data", true),
            ],
        )];

        let runtime_devices = runtime_device_configs(&devices).expect("runtime_device_configs ok");

        assert_eq!(runtime_devices.len(), 3);
        for device in &runtime_devices {
            assert_eq!(device.driver, "imu-cora");
            assert_eq!(device.channels.len(), 1);
            // All three split from the same source device, so the publish bus
            // root pins to that source's bus_root (recording name unchanged).
            assert_eq!(
                device.channels[0]
                    .extra
                    .get("rollio_bus_root")
                    .and_then(toml::Value::as_str),
                Some("imu")
            );
        }

        let mut topics: Vec<&str> = runtime_devices
            .iter()
            .map(|d| {
                d.channels[0]
                    .extra
                    .get("cora_topic")
                    .and_then(toml::Value::as_str)
                    .expect("cora_topic preserved")
            })
            .collect();
        topics.sort_unstable();
        assert_eq!(
            topics,
            vec![
                "/robot/imu/head/data",
                "/robot/imu/left_wrist/data",
                "/robot/imu/right_wrist/data",
            ]
        );

        // Distinct process identities so the three topics never collide.
        let mut names: Vec<&str> = runtime_devices.iter().map(|d| d.name.as_str()).collect();
        names.sort_unstable();
        names.dedup();
        assert_eq!(names.len(), 3);
    }

    #[test]
    fn runtime_device_configs_dedups_split_identity_on_same_channel_type() {
        // Invariant violation: a single source device carrying two enabled
        // channels with the SAME channel_type (e.g. a hand-edited config).
        // The split must still yield two DISTINCT process identities/bus_roots
        // (a `_2` suffix), never silently sharing a bus_root.
        let devices = vec![cora_imu_device_multi(
            "imu",
            "imu",
            &[
                ("imu", "/robot/imu/a/data", true),
                ("imu", "/robot/imu/b/data", true),
            ],
        )];

        let runtime_devices = runtime_device_configs(&devices).expect("runtime_device_configs ok");

        assert_eq!(runtime_devices.len(), 2);
        let mut bus_roots: Vec<&str> = runtime_devices
            .iter()
            .map(|d| d.bus_root.as_str())
            .collect();
        bus_roots.sort_unstable();
        assert_eq!(bus_roots, vec!["imu__imu", "imu__imu_2"]);
        // name/id/bus_root agree per device and are distinct across devices.
        for d in &runtime_devices {
            assert_eq!(d.name, d.bus_root);
            assert_eq!(d.id, d.bus_root);
        }
        let mut names: Vec<&str> = runtime_devices.iter().map(|d| d.name.as_str()).collect();
        names.sort_unstable();
        names.dedup();
        assert_eq!(names.len(), 2, "split identities must be distinct");
    }

    #[test]
    fn runtime_device_configs_drops_disabled_channels_on_split() {
        // A disabled channel must produce no process (matches un-split semantics:
        // disabled channels are never spawned).
        let devices = vec![cora_imu_device_multi(
            "imu",
            "imu",
            &[
                ("imu_head", "/robot/imu/head/data", true),
                ("imu_left_wrist", "/robot/imu/left_wrist/data", false),
            ],
        )];

        let runtime_devices = runtime_device_configs(&devices).expect("runtime_device_configs ok");

        assert_eq!(runtime_devices.len(), 1);
        assert_eq!(runtime_devices[0].channels.len(), 1);
        assert_eq!(
            runtime_devices[0].channels[0]
                .extra
                .get("cora_topic")
                .and_then(toml::Value::as_str),
            Some("/robot/imu/head/data")
        );
    }

    #[test]
    fn runtime_device_configs_splits_cora_gripper_driver_per_topic() {
        let devices = vec![
            cora_gripper_device(
                "left_gripper",
                "left_gripper",
                "/robot/left_gripper/joint_states",
                "left_finger_joint",
            ),
            cora_gripper_device(
                "right_gripper",
                "right_gripper",
                "/robot/right_gripper/joint_states",
                "right_finger_joint",
            ),
        ];

        let runtime_devices = runtime_device_configs(&devices).expect("runtime_device_configs ok");

        assert_eq!(runtime_devices.len(), 2);
        for device in &runtime_devices {
            assert_eq!(device.driver, "gripper-cora");
            assert_eq!(
                device.executable.as_deref(),
                Some("rollio-device-gripper-cora")
            );
            assert_eq!(device.channels.len(), 1);
            // joint_name extra preserved per channel.
            assert!(device.channels[0].extra.contains_key("joint_name"));
        }

        let mut names: Vec<&str> = runtime_devices.iter().map(|d| d.name.as_str()).collect();
        names.sort_unstable();
        names.dedup();
        assert_eq!(names.len(), 2);
    }

    #[test]
    fn runtime_device_configs_splits_cora_buttons_per_topic() {
        let devices = vec![
            cora_button_device("button_a", "button_a", "/robot/button/a"),
            cora_button_device("button_b", "button_b", "/robot/button/b"),
        ];

        let runtime_devices = runtime_device_configs(&devices).expect("runtime_device_configs ok");

        assert_eq!(runtime_devices.len(), 2);
        for device in &runtime_devices {
            assert_eq!(device.driver, "button-cora");
            assert_eq!(device.channels.len(), 1);
        }
        let mut topics: Vec<&str> = runtime_devices
            .iter()
            .map(|d| {
                d.channels[0]
                    .extra
                    .get("cora_topic")
                    .and_then(toml::Value::as_str)
                    .expect("cora_topic preserved")
            })
            .collect();
        topics.sort_unstable();
        assert_eq!(topics, vec!["/robot/button/a", "/robot/button/b"]);
    }

    #[test]
    fn runtime_device_configs_aggregates_metadata_cora_into_single_process() {
        // Two metadata source devices, each carrying one channel, must merge
        // into ONE aggregating process carrying both channels — the latched
        // RECORDING_METADATA output tolerates only a single writer.
        let devices = vec![
            cora_metadata_device(
                "meta_camera_info",
                "meta_camera_info",
                "/robot/camera/head/left/camera_info",
                "camera_info",
            ),
            cora_metadata_device(
                "meta_tf_static",
                "meta_tf_static",
                "/tf_static",
                "tf_static",
            ),
        ];

        let runtime_devices = runtime_device_configs(&devices).expect("runtime_device_configs ok");

        assert_eq!(runtime_devices.len(), 1);
        let aggregate = &runtime_devices[0];
        assert_eq!(aggregate.driver, "metadata-cora");
        assert_eq!(aggregate.channels.len(), 2);
        // channel_types unique within the aggregate device.
        assert_ne!(
            aggregate.channels[0].channel_type,
            aggregate.channels[1].channel_type
        );
        let mut kinds: Vec<&str> = aggregate
            .channels
            .iter()
            .map(|c| {
                c.extra
                    .get("channel_kind")
                    .and_then(toml::Value::as_str)
                    .expect("channel_kind preserved")
            })
            .collect();
        kinds.sort_unstable();
        assert_eq!(kinds, vec!["camera_info", "tf_static"]);
        let mut topics: Vec<&str> = aggregate
            .channels
            .iter()
            .map(|c| {
                c.extra
                    .get("cora_topic")
                    .and_then(toml::Value::as_str)
                    .expect("cora_topic preserved")
            })
            .collect();
        topics.sort_unstable();
        assert_eq!(
            topics,
            vec!["/robot/camera/head/left/camera_info", "/tf_static"]
        );
    }

    #[test]
    fn runtime_device_configs_passes_through_non_cora_devices() {
        let devices = vec![cora_imu_device(
            "imu_head",
            "imu_head",
            "/robot/imu/head/data",
        )];
        // Re-tag as a plainly non-cora driver to assert pass-through.
        let mut non_cora = devices[0].clone();
        non_cora.executable = Some("rollio-device-realsense".into());
        non_cora.driver = "realsense".into();
        non_cora.name = "rs_head".into();

        let runtime_devices = runtime_device_configs(std::slice::from_ref(&non_cora))
            .expect("runtime_device_configs ok");

        assert_eq!(runtime_devices.len(), 1);
        let out = &runtime_devices[0];
        assert_eq!(out.name, non_cora.name);
        assert_eq!(out.executable, non_cora.executable);
        assert_eq!(out.driver, non_cora.driver);
        assert_eq!(out.id, non_cora.id);
        assert_eq!(out.bus_root, non_cora.bus_root);
        assert_eq!(out.channels.len(), non_cora.channels.len());
        assert_eq!(
            out.channels[0].channel_type,
            non_cora.channels[0].channel_type
        );
    }

    fn cora_imu_device(name: &str, bus_root: &str, topic: &str) -> BinaryDeviceConfig {
        let device_extra = toml::Table::new();

        let mut channel_extra = toml::Table::new();
        channel_extra.insert("cora_topic".into(), toml::Value::String(topic.to_owned()));

        BinaryDeviceConfig {
            name: name.to_owned(),
            executable: Some("rollio-device-imu-cora".into()),
            driver: "imu-cora".into(),
            id: name.to_owned(),
            bus_root: bus_root.to_owned(),
            dds_domain_id: None,
            dds_shm_segment_size: None,
            dds_callback_threads: None,
            channels: vec![DeviceChannelConfigV2 {
                channel_type: "imu".into(),
                kind: DeviceType::Sensor,
                enabled: true,
                name: Some("imu".into()),
                channel_label: None,
                mode: None,
                dof: None,
                publish_states: Vec::new(),
                recorded_states: Some(Vec::new()),
                control_frequency_hz: None,
                profile: None,
                preview_enabled: false,
                record_enabled: true,
                convert_to_bgr8: false,
                passthrough_idr_synthesis: false,
                record: None,
                preview_settings: None,
                command_defaults: ChannelCommandDefaults::default(),
                value_limits: Vec::new(),
                motion_limits: Default::default(),
                direct_joint_compatibility: DirectJointCompatibility::default(),
                supported_commands: Vec::new(),
                publish_sensors: vec![SensorStateKind::ImuAccelGyro],
                sample_rate_hz: None,
                sensor_shape_hints: Default::default(),
                extra: channel_extra,
            }],
            extra: device_extra,
        }
    }

    /// Build a single imu-cora `BinaryDeviceConfig` carrying N channels — the
    /// real input shape (one DDS-owning source device whose discovered topics
    /// each become an enabled channel). Each `(channel_type, topic, enabled)`
    /// triple produces one channel; distinct `channel_type` keeps the per-
    /// channel `name`/identity distinct after the split.
    fn cora_imu_device_multi(
        name: &str,
        bus_root: &str,
        channels: &[(&str, &str, bool)],
    ) -> BinaryDeviceConfig {
        let built = channels
            .iter()
            .map(|(channel_type, topic, enabled)| {
                let mut channel_extra = toml::Table::new();
                channel_extra.insert(
                    "cora_topic".into(),
                    toml::Value::String((*topic).to_owned()),
                );
                DeviceChannelConfigV2 {
                    channel_type: (*channel_type).to_owned(),
                    kind: DeviceType::Sensor,
                    enabled: *enabled,
                    name: Some((*channel_type).to_owned()),
                    channel_label: None,
                    mode: None,
                    dof: None,
                    publish_states: Vec::new(),
                    recorded_states: Some(Vec::new()),
                    control_frequency_hz: None,
                    profile: None,
                    preview_enabled: false,
                    record_enabled: true,
                    convert_to_bgr8: false,
                    record: None,
                    preview_settings: None,
                    command_defaults: ChannelCommandDefaults::default(),
                    value_limits: Vec::new(),
                    motion_limits: Default::default(),
                    passthrough_idr_synthesis: false,
                    direct_joint_compatibility: DirectJointCompatibility::default(),
                    supported_commands: Vec::new(),
                    publish_sensors: vec![SensorStateKind::ImuAccelGyro],
                    sample_rate_hz: None,
                    sensor_shape_hints: Default::default(),
                    extra: channel_extra,
                }
            })
            .collect();

        BinaryDeviceConfig {
            name: name.to_owned(),
            executable: Some("rollio-device-imu-cora".into()),
            driver: "imu-cora".into(),
            id: name.to_owned(),
            bus_root: bus_root.to_owned(),
            dds_domain_id: None,
            dds_shm_segment_size: None,
            dds_callback_threads: None,
            channels: built,
            extra: toml::Table::new(),
        }
    }

    fn cora_gripper_device(
        name: &str,
        bus_root: &str,
        topic: &str,
        joint_name: &str,
    ) -> BinaryDeviceConfig {
        let device_extra = toml::Table::new();

        let mut channel_extra = toml::Table::new();
        channel_extra.insert("cora_topic".into(), toml::Value::String(topic.to_owned()));
        channel_extra.insert(
            "joint_name".into(),
            toml::Value::String(joint_name.to_owned()),
        );

        BinaryDeviceConfig {
            name: name.to_owned(),
            executable: Some("rollio-device-gripper-cora".into()),
            driver: "gripper-cora".into(),
            id: name.to_owned(),
            bus_root: bus_root.to_owned(),
            dds_domain_id: None,
            dds_shm_segment_size: None,
            dds_callback_threads: None,
            channels: vec![DeviceChannelConfigV2 {
                channel_type: "gripper".into(),
                kind: DeviceType::Robot,
                enabled: true,
                name: Some("gripper".into()),
                channel_label: None,
                mode: None,
                dof: Some(1),
                publish_states: vec![RobotStateKind::JointPosition],
                recorded_states: Some(Vec::new()),
                control_frequency_hz: None,
                profile: None,
                preview_enabled: false,
                record_enabled: true,
                convert_to_bgr8: false,
                passthrough_idr_synthesis: false,
                record: None,
                preview_settings: None,
                command_defaults: ChannelCommandDefaults::default(),
                value_limits: Vec::new(),
                motion_limits: Default::default(),
                direct_joint_compatibility: DirectJointCompatibility::default(),
                supported_commands: Vec::new(),
                publish_sensors: Vec::new(),
                sample_rate_hz: None,
                sensor_shape_hints: Default::default(),
                extra: channel_extra,
            }],
            extra: device_extra,
        }
    }

    fn cora_single_channel_sensor_device(
        name: &str,
        bus_root: &str,
        executable: &str,
        driver: &str,
        channel_type: &str,
        channel_extra: toml::Table,
    ) -> BinaryDeviceConfig {
        BinaryDeviceConfig {
            name: name.to_owned(),
            executable: Some(executable.to_owned()),
            driver: driver.to_owned(),
            id: name.to_owned(),
            bus_root: bus_root.to_owned(),
            dds_domain_id: None,
            dds_shm_segment_size: None,
            dds_callback_threads: None,
            channels: vec![DeviceChannelConfigV2 {
                channel_type: channel_type.to_owned(),
                kind: DeviceType::Sensor,
                enabled: true,
                name: Some(channel_type.to_owned()),
                channel_label: None,
                mode: None,
                dof: None,
                publish_states: Vec::new(),
                recorded_states: Some(Vec::new()),
                control_frequency_hz: None,
                profile: None,
                preview_enabled: false,
                record_enabled: true,
                convert_to_bgr8: false,
                record: None,
                preview_settings: None,
                command_defaults: ChannelCommandDefaults::default(),
                value_limits: Vec::new(),
                motion_limits: Default::default(),
                passthrough_idr_synthesis: false,
                direct_joint_compatibility: DirectJointCompatibility::default(),
                supported_commands: Vec::new(),
                publish_sensors: Vec::new(),
                sample_rate_hz: None,
                sensor_shape_hints: Default::default(),
                extra: channel_extra,
            }],
            extra: toml::Table::new(),
        }
    }

    fn cora_button_device(name: &str, bus_root: &str, topic: &str) -> BinaryDeviceConfig {
        let mut channel_extra = toml::Table::new();
        channel_extra.insert("cora_topic".into(), toml::Value::String(topic.to_owned()));
        cora_single_channel_sensor_device(
            name,
            bus_root,
            "rollio-device-button-cora",
            "button-cora",
            "button",
            channel_extra,
        )
    }

    fn cora_metadata_device(
        name: &str,
        bus_root: &str,
        topic: &str,
        channel_kind: &str,
    ) -> BinaryDeviceConfig {
        let mut channel_extra = toml::Table::new();
        channel_extra.insert("cora_topic".into(), toml::Value::String(topic.to_owned()));
        channel_extra.insert(
            "channel_kind".into(),
            toml::Value::String(channel_kind.to_owned()),
        );
        cora_single_channel_sensor_device(
            name,
            bus_root,
            "rollio-device-metadata-cora",
            "metadata-cora",
            channel_kind,
            channel_extra,
        )
    }
}
