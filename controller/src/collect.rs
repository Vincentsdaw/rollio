use crate::cli::CollectArgs;
use crate::episode::EpisodeLifecycle;
use crate::episode_extra::{EpisodeExtraParamSnapshot, EpisodeExtraParamsState};
use crate::episode_progress::EpisodeProgress;
use crate::process::{
    poll_children_once, spawn_child, terminate_children, ChildSpec, ManagedChild, ShutdownTrigger,
};
use crate::runtime_paths::{
    current_executable_dir, resolve_log_dir, resolve_share_root, resolve_state_dir, workspace_root,
};
#[cfg(test)]
pub(crate) use crate::runtime_plan::{build_collect_specs, build_preview_specs, build_teleop_spec};
use iceoryx2::node::NodeWaitFailure;
use iceoryx2::prelude::*;
use rollio_bus::{
    BACKPRESSURE_MAX_NODES, BACKPRESSURE_MAX_PUBLISHERS, BACKPRESSURE_MAX_SUBSCRIBERS,
    BACKPRESSURE_SERVICE, CONTROL_EVENTS_MAX_NODES, CONTROL_EVENTS_MAX_PUBLISHERS,
    CONTROL_EVENTS_MAX_SUBSCRIBERS, CONTROL_EVENTS_SERVICE, EPISODE_COMMAND_SERVICE,
    EPISODE_DROPPED_SERVICE, EPISODE_EXTRA_PARAMS_MAX_CLIENTS, EPISODE_EXTRA_PARAMS_MAX_NODES,
    EPISODE_EXTRA_PARAMS_MAX_SERVERS, EPISODE_EXTRA_PARAMS_PREPARE_SERVICE,
    EPISODE_EXTRA_PARAMS_SERVICE, EPISODE_LIFECYCLE_MAX_NODES, EPISODE_LIFECYCLE_MAX_PUBLISHERS,
    EPISODE_LIFECYCLE_MAX_SUBSCRIBERS, EPISODE_STATUS_SERVICE, EPISODE_STORED_SERVICE,
};
use rollio_types::config::{EpisodeFormat, ProjectConfig, StorageBackend};
use rollio_types::messages::{
    BackpressureEvent, ControlEvent, EpisodeCommand, EpisodeDropped, EpisodeExtraParamsRequest,
    EpisodeExtraParamsResponse, EpisodeState, EpisodeStatus, EpisodeStored, TeleopGate,
};
use signal_hook::consts::signal::{SIGINT, SIGTERM};
use std::error::Error;
#[cfg(test)]
use std::ffi::OsString;
use std::path::{Path, PathBuf};
use std::process::Command;
use std::sync::atomic::AtomicBool;
use std::sync::Arc;
use std::thread;
use std::time::{Duration, Instant};

const DATALOOP_LIBRARY_SONAME: &str = "libdataloop.so.2";
const DATALOOP_RUNTIME_MISSING_WARNING: &str =
    "rollio: warning: storage.backend=dataloop selected but libdataloop.so.2 was not found \
     in the dynamic linker path. Install the libdataloop runtime package before collecting \
     with dataloop; rollio-storage-dataloop will fail to start without it.";

pub fn run(args: CollectArgs) -> Result<(), Box<dyn Error>> {
    let mut config = args.load_project_config()?;
    warn_if_optional_storage_runtime_missing(&config);
    let workspace_root = workspace_root()?;
    let share_root = resolve_share_root()?;
    let state_dir = resolve_state_dir()?;
    let current_exe_dir = current_executable_dir()?;
    // Capture the cwd of the user's `rollio` invocation up front so that
    // relative paths in the config (e.g. storage `output_path = "./output"`)
    // resolve to ${PWD}/output instead of being silently re-rooted under the
    // children's working directory (`state_dir`, typically
    // `~/.local/state/rollio`). We must read this before any chdir-like
    // operation runs.
    let invocation_cwd = std::env::current_dir()?;
    // Persisted configs no longer carry value_limits; refresh them from a
    // fresh `query --json` per device before runtime children are spawned.
    // The visualizer treats absent limits as a hard error, so any failure
    // here aborts the run with a clear driver/path message.
    crate::device_query::refresh_value_limits_from_devices(
        &mut config,
        &workspace_root,
        state_dir.as_path(),
        &current_exe_dir,
    )?;
    if args.check_resume {
        match crate::dataset_resume::probe_resume(&config, &invocation_cwd)? {
            Some(hint) => println!(
                "stored episodes: {}, next dataset index: {}",
                hint.prior_stored_episode_count, hint.next_dataset_index
            ),
            None => println!("no prior episodes"),
        }
        return Ok(());
    }
    run_with_config(
        config,
        workspace_root,
        share_root,
        state_dir,
        current_exe_dir,
        invocation_cwd,
        args.episode_prompt,
    )
}

fn run_with_config(
    config: ProjectConfig,
    workspace_root: std::path::PathBuf,
    share_root: std::path::PathBuf,
    state_dir: std::path::PathBuf,
    current_exe_dir: std::path::PathBuf,
    invocation_cwd: std::path::PathBuf,
    episode_prompt: Option<String>,
) -> Result<(), Box<dyn Error>> {
    let workspace_root = workspace_root.as_path();
    let share_root = share_root.as_path();
    let child_working_dir = state_dir.as_path();
    let current_exe_dir = current_exe_dir.as_path();
    let invocation_cwd = invocation_cwd.as_path();
    // Reject incompatible output before opening IPC or starting hardware processes.
    let resume_hint = crate::dataset_resume::probe_resume(&config, invocation_cwd)?;
    let mut extra_params = EpisodeExtraParamsState::load(&config, child_working_dir)?;
    if let Some(prompt) = episode_prompt {
        extra_params.set_session_prompt(prompt)?;
    }
    let poll_interval = Duration::from_millis(config.controller.child_poll_interval_ms);
    let shutdown_timeout =
        Duration::from_millis(config.controller.shutdown_timeout_ms).max(Duration::from_secs(30));
    // Logs land alongside the user's invocation cwd by default (overridable
    // via `ROLLIO_LOG_DIR`) so they are easy to find next to the config /
    // recorded dataset, instead of being hidden under `~/.local/state/rollio`.
    let log_dir = resolve_log_dir(invocation_cwd)?;

    let shutdown_requested = Arc::new(AtomicBool::new(false));
    signal_hook::flag::register(SIGINT, Arc::clone(&shutdown_requested))?;
    signal_hook::flag::register(SIGTERM, Arc::clone(&shutdown_requested))?;

    purge_stale_iceoryx2_state();

    let controller_ipc = ControllerIpc::new(&config)?;
    let specs = crate::runtime_plan::build_collect_specs(
        &config,
        workspace_root,
        share_root,
        child_working_dir,
        current_exe_dir,
        invocation_cwd,
    )?;

    // Lazy-spawn the single cora bridge BEFORE any cora device child, but only
    // when the selected config actually contains a relay-based cora device
    // (imu/tactile/gripper/button/metadata-cora). Those children
    // `relay_subscribe` to the bridge at startup and cannot work without it, so
    // a failure to bring the bridge up is a HARD error here (unlike setup
    // discovery, where cora probes degrade to empty). The handle lives for the
    // rest of this scope; its `Drop` SIGTERMs the bridge alongside
    // `terminate_children` on every exit path. `camera-cora` is excluded: it
    // owns its own DDS participant and never touches the relay.
    let mut cora_bridge = crate::cora_bridge::CoraBridgeHandle::new();
    let publish_episode_state = config.cora_bridge.publish_episode_state;
    if crate::cora_bridge::config_has_relay_cora_device(&config) || publish_episode_state {
        cora_bridge
            .ensure_started(
                workspace_root,
                current_exe_dir,
                &log_dir,
                publish_episode_state,
            )
            .map_err(|error| -> Box<dyn Error> {
                format!("cora device selected but bridge failed to start: {error}").into()
            })?;
    }

    let mut children = spawn_collect_children(
        &specs,
        &log_dir,
        shutdown_timeout,
        poll_interval,
        &controller_ipc,
    )?;

    let mut lifecycle = EpisodeLifecycle::default();
    if let Some(hint) = resume_hint {
        eprintln!(
            "rollio: resuming dataset at dataset_episode={} ({} episodes already on disk)",
            hint.next_dataset_index, hint.prior_stored_episode_count
        );
        lifecycle
            .resume_from_prior_recordings(hint.next_recording_index, hint.prior_stored_episode_count);
    }
    controller_ipc.publish_status(lifecycle.status(Instant::now()))?;
    let mut episode_progress = EpisodeProgress::new(&log_dir)?;
    if config.storage.backend == StorageBackend::Local
        && matches!(
            config.episode.format,
            EpisodeFormat::LeRobotV2_1 | EpisodeFormat::LeRobotV3_0
        )
    {
        let dataset_root = crate::runtime_plan::resolve_invocation_relative_path(
            &config.storage.output_path.clone().unwrap_or_default(),
            invocation_cwd,
        );
        episode_progress.track_dataset(PathBuf::from(dataset_root))?;
    }
    episode_progress.report(format!(
        "collection ready; dataset={} (recording starts only after Trigger)",
        crate::runtime_plan::resolve_invocation_relative_path(
            &config.storage.output_path.clone().unwrap_or_default(),
            invocation_cwd
        )
    ));

    let undo_notices = std::env::var("ROLLIO_DATASET_WRITER_SESSION")
        .ok()
        .filter(|session| session.len() == 32 && session.bytes().all(|byte| byte.is_ascii_hexdigit()))
        .and_then(|session| {
            let root = crate::dataset_resume::resolve_storage_root(&config, invocation_cwd)?;
            let notices = root.join(".rollio-discarded").join(format!("session-{session}.json"));
            Some((notices, root.join(".rollio-undo-pending")))
        });
    let trigger = run_collect_loop(
        &mut children,
        shutdown_requested.as_ref(),
        poll_interval,
        &controller_ipc,
        &mut lifecycle,
        &mut extra_params,
        &cora_bridge,
        &mut episode_progress,
        undo_notices.as_ref(),
    )?;
    episode_progress.report_unfinished();

    match &trigger {
        ShutdownTrigger::Signal => eprintln!("rollio: shutdown requested by signal"),
        ShutdownTrigger::ChildExited { id, status } => {
            eprintln!("rollio: child \"{id}\" exited with status {status}")
        }
    }

    if matches!(trigger, ShutdownTrigger::ChildExited { .. }) {
        for event in lifecycle.handle_command(EpisodeCommand::Stop, Instant::now()) {
            controller_ipc.publish_control_event(event)?;
        }
        controller_ipc.publish_control_event(ControlEvent::FaultShutdown)?;
    }
    controller_ipc.send_shutdown()?;
    terminate_collect_children(&mut children, shutdown_timeout, poll_interval)?;

    for child in &children {
        if let Some(log_path) = &child.log_path {
            eprintln!("rollio: log captured in {}", log_path.display());
        }
    }

    result_for_shutdown_trigger(&trigger)
}

fn warn_if_optional_storage_runtime_missing(config: &ProjectConfig) {
    if let Some(warning) = dataloop_runtime_warning(config, dataloop_runtime_available()) {
        eprintln!("{warning}");
    }
}

fn dataloop_runtime_warning(
    config: &ProjectConfig,
    dataloop_runtime_available: bool,
) -> Option<&'static str> {
    (config.storage.backend == StorageBackend::Dataloop && !dataloop_runtime_available)
        .then_some(DATALOOP_RUNTIME_MISSING_WARNING)
}

fn dataloop_runtime_available() -> bool {
    library_exists_in_ld_library_path(DATALOOP_LIBRARY_SONAME)
        || library_exists_in_default_dirs(DATALOOP_LIBRARY_SONAME)
        || ldconfig_knows_library(DATALOOP_LIBRARY_SONAME)
}

fn library_exists_in_ld_library_path(soname: &str) -> bool {
    std::env::var_os("LD_LIBRARY_PATH")
        .is_some_and(|paths| std::env::split_paths(&paths).any(|dir| dir.join(soname).exists()))
}

fn library_exists_in_default_dirs(soname: &str) -> bool {
    let mut dirs = vec![
        PathBuf::from("/lib"),
        PathBuf::from("/usr/lib"),
        PathBuf::from("/usr/local/lib"),
    ];
    if let Some(triplet) = native_multiarch_triplet() {
        dirs.push(PathBuf::from(format!("/lib/{triplet}")));
        dirs.push(PathBuf::from(format!("/usr/lib/{triplet}")));
        dirs.push(PathBuf::from(format!("/usr/local/lib/{triplet}")));
    }

    dirs.into_iter().any(|dir| dir.join(soname).exists())
}

fn native_multiarch_triplet() -> Option<&'static str> {
    match std::env::consts::ARCH {
        "x86_64" => Some("x86_64-linux-gnu"),
        "aarch64" => Some("aarch64-linux-gnu"),
        _ => None,
    }
}

fn ldconfig_knows_library(soname: &str) -> bool {
    let Ok(output) = Command::new("ldconfig").arg("-p").output() else {
        return false;
    };
    if !output.status.success() {
        return false;
    }
    String::from_utf8_lossy(&output.stdout)
        .lines()
        .any(|line| line.split_whitespace().next() == Some(soname))
}

/// Remove orphan iceoryx2 service / node / shm files left behind by previous
/// rollio runs that crashed or were killed before iceoryx2's
/// `cleanup_dead_nodes_on_creation` could fire. A surviving `.service` whose
/// matching `.dynamic` / data segment is missing causes every consumer's
/// `open_or_create` to return `ServiceInCorruptedState`, which silently kills
/// the visualizer IPC thread.
///
/// Opt-in only: set `ROLLIO_STALE_IPC_CLEANUP=1` before `rollio collect`. With
/// `ROLLIO_FORCE_STALE_IPC_CLEANUP=1`, cleanup runs even when another rollio
/// process is already running (either env var alone enables cleanup).
fn purge_stale_iceoryx2_state() {
    if !env_is_enabled("ROLLIO_STALE_IPC_CLEANUP")
        && !env_is_enabled("ROLLIO_FORCE_STALE_IPC_CLEANUP")
    {
        return;
    }
    if !env_is_enabled("ROLLIO_FORCE_STALE_IPC_CLEANUP") && other_rollio_process_is_running() {
        eprintln!(
            "rollio: skipping stale iceoryx2 cleanup because another rollio process is running"
        );
        return;
    }

    let _ = std::fs::remove_dir_all("/tmp/iceoryx2");
    if let Ok(entries) = std::fs::read_dir("/dev/shm") {
        for entry in entries.flatten() {
            let name = entry.file_name();
            if let Some(s) = name.to_str() {
                if s.starts_with("iox2_") {
                    let _ = std::fs::remove_file(entry.path());
                }
            }
        }
    }
}

fn env_is_enabled(name: &str) -> bool {
    matches!(
        std::env::var(name).as_deref(),
        Ok(value)
            if !value.is_empty()
                && !matches!(value, "0" | "false" | "FALSE" | "off" | "OFF")
    )
}

fn other_rollio_process_is_running() -> bool {
    let current_pid = std::process::id();
    let Ok(entries) = std::fs::read_dir("/proc") else {
        return false;
    };
    for entry in entries.flatten() {
        let Some(name) = entry.file_name().to_str().map(str::to_owned) else {
            continue;
        };
        let Ok(pid) = name.parse::<u32>() else {
            continue;
        };
        if pid == current_pid {
            continue;
        }
        let cmdline = entry.path().join("cmdline");
        let Ok(bytes) = std::fs::read(cmdline) else {
            continue;
        };
        if bytes.is_empty() {
            continue;
        }
        let mut parts = bytes.split(|b| *b == 0).filter(|part| !part.is_empty());
        let Some(first) = parts.next() else {
            continue;
        };
        let program = Path::new(std::str::from_utf8(first).unwrap_or_default())
            .file_name()
            .and_then(|name| name.to_str())
            .unwrap_or_default();
        if program.starts_with("rollio") {
            return true;
        }
    }
    false
}

fn spawn_collect_children(
    specs: &[ChildSpec],
    log_dir: &Path,
    shutdown_timeout: Duration,
    poll_interval: Duration,
    controller_ipc: &ControllerIpc,
) -> Result<Vec<ManagedChild>, Box<dyn Error>> {
    let mut children = Vec::new();
    for spec in specs {
        match spawn_child(spec, log_dir) {
            Ok(child) => children.push(child),
            Err(error) => {
                let _ = controller_ipc.publish_control_event(ControlEvent::FaultShutdown);
                let _ = controller_ipc.send_shutdown();
                let _ = terminate_collect_children(&mut children, shutdown_timeout, poll_interval);
                return Err(format!(
                    "failed to spawn {} (program={:?}, cwd={}): {error}",
                    spec.id,
                    spec.command.program,
                    spec.working_directory.display()
                )
                .into());
            }
        }
    }
    Ok(children)
}

fn run_collect_loop(
    children: &mut [ManagedChild],
    shutdown_requested: &AtomicBool,
    poll_interval: Duration,
    controller_ipc: &ControllerIpc,
    lifecycle: &mut EpisodeLifecycle,
    extra_params: &mut EpisodeExtraParamsState,
    cora_bridge: &crate::cora_bridge::CoraBridgeHandle,
    episode_progress: &mut EpisodeProgress,
    undo_notices: Option<&(PathBuf, PathBuf)>,
) -> Result<ShutdownTrigger, Box<dyn Error>> {
    let mut start_blocked = false;
    let mut empty_metadata_warning_emitted = false;
    let mut next_undo_check = Instant::now();
    loop {
        if shutdown_requested.load(std::sync::atomic::Ordering::Relaxed) {
            return Ok(ShutdownTrigger::Signal);
        }

        if let Some(trigger) = poll_children_once(children)? {
            return Ok(trigger);
        }

        let backpressure_events = controller_ipc.drain_backpressure_events()?;
        apply_backpressure_events(&mut start_blocked, &backpressure_events);

        let stored_events = controller_ipc.drain_episode_stored()?;
        for event in &stored_events {
            episode_progress.stored(event);
        }
        let mut status_changed =
            apply_episode_stored_events(lifecycle, &mut start_blocked, &stored_events);
        if let Some((notices, pending)) = undo_notices {
            if Instant::now() >= next_undo_check {
                next_undo_check = Instant::now() + Duration::from_millis(250);
                if let Ok(contents) = std::fs::read(notices) {
                    if !pending.exists() {
                        if let Ok(indices) = serde_json::from_slice::<Vec<u32>>(&contents) {
                            for recording_index in indices {
                                lifecycle.record_episode_removed(recording_index);
                            }
                        }
                    }
                }
            }
        }

        let dropped_events = controller_ipc.drain_episode_dropped()?;
        for event in &dropped_events {
            episode_progress.dropped(event);
        }
        status_changed |= apply_episode_dropped_events(&mut start_blocked, &dropped_events);

        controller_ipc.drain_episode_extra_param_requests(extra_params)?;

        let mut commands = controller_ipc.drain_episode_commands()?;
        let (can_start_recording, cutoff_us) = controller_ipc.recording_permission()?;
        if cutoff_us.is_some() && lifecycle.state() == EpisodeState::Recording {
            // End the recording, but never interpret the same queued X as Keep.
            commands.retain(|command| *command != EpisodeCommand::Trigger);
            commands.insert(0, EpisodeCommand::Stop);
        }
        let now = Instant::now();
        let snapshot = extra_params.snapshot();
        let (control_events, command_changed) = collect_control_events(
            lifecycle,
            commands,
            &mut start_blocked,
            &mut empty_metadata_warning_emitted,
            now,
            &snapshot,
            |episode_index, snapshot| {
                if !can_start_recording {
                    return Err("recording requires fresh following permits from all position-only control groups".into());
                }
                let prepared = controller_ipc.prepare_episode_extra_params(episode_index, snapshot);
                if prepared.is_ok() {
                    // Episode is actually starting: ask the cora bridge to emit
                    // an IDR keyframe so the recording's H.264 begins decodable.
                    cora_bridge.request_idr();
                }
                prepared
            },
        );
        status_changed |= command_changed;
        for mut event in control_events {
            if let (
                ControlEvent::RecordingStop {
                    controller_ts_us, ..
                },
                Some(cutoff),
            ) = (&mut event, cutoff_us)
            {
                // Anchor to the coordinator's revoke, not this slower controller poll.
                *controller_ts_us = (*controller_ts_us).min(cutoff);
            }
            controller_ipc.publish_control_event(event)?;
            episode_progress.control(event, now);
        }
        episode_progress.check_waiting(Instant::now());

        // Publish every poll in all states. The control server starts after the
        // controller and can miss the one-shot initial Idle sample; periodic
        // snapshots let every later web client receive retained state.
        let _ = status_changed;
        controller_ipc.publish_status(lifecycle.status(Instant::now()))?;

        thread::sleep(poll_interval);
    }
}

fn is_signal_only_collect_child(id: &str) -> bool {
    matches!(id, "control-server" | "ui")
}

/// Signal-only UI bridge children (`control-server`, `ui`) ignore
/// `ControlEvent::Shutdown`, so waiting the full controller `shutdown_timeout`
/// before escalating to SIGTERM stalls every stop for ~30s. Reap IPC children
/// under `shutdown_timeout` first, then send SIGTERM immediately to the
/// signal-only children.
fn terminate_collect_children(
    children: &mut [ManagedChild],
    shutdown_timeout: Duration,
    poll_interval: Duration,
) -> std::io::Result<()> {
    children.sort_by_key(|child| is_signal_only_collect_child(&child.id));
    let split_idx = children.partition_point(|child| !is_signal_only_collect_child(&child.id));
    let (ipc_children, signal_only_children) = children.split_at_mut(split_idx);
    let ipc_result = terminate_children(ipc_children, shutdown_timeout, poll_interval);
    let signal_result = terminate_children(signal_only_children, Duration::ZERO, poll_interval);
    ipc_result.and(signal_result)
}

fn result_for_shutdown_trigger(trigger: &ShutdownTrigger) -> Result<(), Box<dyn Error>> {
    match trigger {
        ShutdownTrigger::Signal => Ok(()),
        ShutdownTrigger::ChildExited { id, status } => {
            Err(format!("child \"{id}\" exited with status {status}").into())
        }
    }
}

fn apply_backpressure_events(start_blocked: &mut bool, events: &[BackpressureEvent]) {
    for event in events {
        eprintln!(
            "rollio: backpressure from {} queue={} - blocking new episode starts",
            event.process_id.as_str(),
            event.queue_name.as_str()
        );
        *start_blocked = true;
    }
}

fn apply_episode_stored_events(
    lifecycle: &mut EpisodeLifecycle,
    start_blocked: &mut bool,
    events: &[EpisodeStored],
) -> bool {
    let mut changed = false;
    for event in events {
        if lifecycle.record_episode_stored(event.episode_index) {
            *start_blocked = false;
            changed = true;
        }
    }
    changed
}

fn apply_episode_dropped_events(start_blocked: &mut bool, events: &[EpisodeDropped]) -> bool {
    let mut changed = false;
    for event in events {
        eprintln!(
            "rollio: assembler dropped recording_attempt={} (reason={}); unblocking new recordings",
            event.episode_index,
            event.reason.as_str()
        );
        *start_blocked = false;
        changed = true;
    }
    changed
}

fn collect_control_events<F>(
    lifecycle: &mut EpisodeLifecycle,
    commands: Vec<EpisodeCommand>,
    start_blocked: &mut bool,
    empty_metadata_warning_emitted: &mut bool,
    now: Instant,
    extra_params: &EpisodeExtraParamSnapshot,
    mut prepare_episode_extra_params: F,
) -> (Vec<ControlEvent>, bool)
where
    F: FnMut(u32, &EpisodeExtraParamSnapshot) -> Result<(), Box<dyn Error>>,
{
    let mut events = Vec::new();
    let mut status_changed = false;

    for command in commands {
        // Backpressure only gates *starting* an episode. Abort and any
        // mid-flight trigger (Recording→Pending, Pending→Idle keep)
        // pass through unconditionally so operators can always cancel
        // or close out an in-flight episode even while the pipeline is
        // still draining.
        let starts_new_episode =
            command == EpisodeCommand::Trigger && lifecycle.state() == EpisodeState::Idle;
        if starts_new_episode {
            if *start_blocked {
                eprintln!("rollio: episode start blocked by pipeline backpressure");
                continue;
            }
            if extra_params.params.is_empty() && !*empty_metadata_warning_emitted {
                eprintln!(
                    "rollio: warning: episode metadata is empty; starting without additional metadata"
                );
                *empty_metadata_warning_emitted = true;
            }
            let episode_index = lifecycle.next_episode_index();
            if let Err(error) = prepare_episode_extra_params(episode_index, extra_params) {
                eprintln!(
                    "rollio: episode start blocked; assembler did not accept extra params for recording_attempt={episode_index}: {error}"
                );
                continue;
            }
            if !extra_params.params.is_empty() {
                eprintln!(
                    "rollio: episode metadata received; starting recording_attempt={episode_index}"
                );
            }
        }
        let produced = lifecycle.handle_command(command, now);
        for event in produced {
            // `EpisodeDiscard` is the canonical signal that the
            // pipeline has been rewound and can safely accept a new
            // episode again; it appears on both `Pending + Abort` and
            // `Recording + Abort` (where it follows a `RecordingStop`
            // in the same vec).
            if matches!(event, ControlEvent::EpisodeDiscard { .. }) {
                *start_blocked = false;
            }
            events.push(event);
            status_changed = true;
        }
    }
    (events, status_changed)
}

// The coordinator's motion permit gates new episodes. A fresh A+B heartbeat
// also allows an active episode to run through Park and Disabled.
struct RecordingPermit {
    subscriber: iceoryx2::port::subscriber::Subscriber<ipc::Service, TeleopGate, ()>,
    latest: std::cell::Cell<Option<TeleopGate>>,
    revoked_at: std::cell::Cell<Option<u64>>,
}

const RECORDING_PERMIT_TIMEOUT_US: u64 = 200_000;

fn recording_permission_for_gate(
    gate: Option<TeleopGate>,
    revoked_at: Option<u64>,
    now_us: u64,
) -> (bool, Option<u64>) {
    let Some(gate) = gate else {
        return (false, Some(now_us));
    };
    if gate.permits_recording_continuation() {
        let expires_at = gate
            .timestamp_us
            .saturating_add(RECORDING_PERMIT_TIMEOUT_US);
        if (gate.timestamp_us..=expires_at).contains(&now_us) {
            return (gate.permits_motion(), None);
        }
        return (false, Some(expires_at.min(now_us)));
    }
    (
        false,
        Some(revoked_at.unwrap_or(gate.timestamp_us).min(now_us)),
    )
}

struct ControllerIpc {
    recording_permits: Vec<RecordingPermit>,
    _node: Node<ipc::Service>,
    control_publisher: iceoryx2::port::publisher::Publisher<ipc::Service, ControlEvent, ()>,
    episode_extra_params_server: iceoryx2::port::server::Server<
        ipc::Service,
        EpisodeExtraParamsRequest,
        (),
        EpisodeExtraParamsResponse,
        (),
    >,
    episode_extra_params_prepare_client: iceoryx2::port::client::Client<
        ipc::Service,
        EpisodeExtraParamsRequest,
        (),
        EpisodeExtraParamsResponse,
        (),
    >,
    episode_command_subscriber:
        iceoryx2::port::subscriber::Subscriber<ipc::Service, EpisodeCommand, ()>,
    episode_status_publisher: iceoryx2::port::publisher::Publisher<ipc::Service, EpisodeStatus, ()>,
    backpressure_subscriber:
        iceoryx2::port::subscriber::Subscriber<ipc::Service, BackpressureEvent, ()>,
    episode_stored_subscriber:
        iceoryx2::port::subscriber::Subscriber<ipc::Service, EpisodeStored, ()>,
    episode_dropped_subscriber:
        iceoryx2::port::subscriber::Subscriber<ipc::Service, EpisodeDropped, ()>,
}

impl ControllerIpc {
    fn new(config: &ProjectConfig) -> Result<Self, Box<dyn Error>> {
        let node = NodeBuilder::new()
            .signal_handling_mode(SignalHandlingMode::Disabled)
            .create::<ipc::Service>()?;

        // CONTROL_EVENTS_SERVICE is the fan-out bus every device, encoder,
        // teleop router, visualizer and assembler subscribes to for the
        // session-end Shutdown event. With multi-channel cameras (e.g. a
        // RealSense exposing color + depth + infrared = 3 encoders by
        // itself, plus 2 V4L2 webcams + 2 robots + ...) the previous cap of
        // 16 nodes is reached on a moderately-sized rig and the next
        // device fails with `ExceedsMaxNumberOfNodes`. The controller
        // always wins the race to create this service (`run_with_config`
        // builds `ControllerIpc` before spawning any child), so bumping the
        // caps here is enough — every subsequent `open_or_create` inherits
        // them.
        let control_service_name: ServiceName = CONTROL_EVENTS_SERVICE.try_into()?;
        let control_service = node
            .service_builder(&control_service_name)
            .publish_subscribe::<ControlEvent>()
            .max_publishers(CONTROL_EVENTS_MAX_PUBLISHERS)
            .max_subscribers(CONTROL_EVENTS_MAX_SUBSCRIBERS)
            .max_nodes(CONTROL_EVENTS_MAX_NODES)
            .open_or_create()?;

        let command_service_name: ServiceName = EPISODE_COMMAND_SERVICE.try_into()?;
        let command_service = node
            .service_builder(&command_service_name)
            .publish_subscribe::<EpisodeCommand>()
            .max_publishers(4)
            .max_subscribers(8)
            .max_nodes(8)
            .open_or_create()?;

        let status_service_name: ServiceName = EPISODE_STATUS_SERVICE.try_into()?;
        let status_service = node
            .service_builder(&status_service_name)
            .publish_subscribe::<EpisodeStatus>()
            .max_publishers(4)
            .max_subscribers(8)
            .max_nodes(8)
            .open_or_create()?;

        let extra_params_service_name: ServiceName = EPISODE_EXTRA_PARAMS_SERVICE.try_into()?;
        let extra_params_service = node
            .service_builder(&extra_params_service_name)
            .request_response::<EpisodeExtraParamsRequest, EpisodeExtraParamsResponse>()
            .max_clients(EPISODE_EXTRA_PARAMS_MAX_CLIENTS)
            .max_servers(EPISODE_EXTRA_PARAMS_MAX_SERVERS)
            .max_nodes(EPISODE_EXTRA_PARAMS_MAX_NODES)
            .max_active_requests_per_client(1)
            .max_response_buffer_size(1)
            .open_or_create()?;

        let prepare_service_name: ServiceName = EPISODE_EXTRA_PARAMS_PREPARE_SERVICE.try_into()?;
        let prepare_service = node
            .service_builder(&prepare_service_name)
            .request_response::<EpisodeExtraParamsRequest, EpisodeExtraParamsResponse>()
            .max_clients(EPISODE_EXTRA_PARAMS_MAX_CLIENTS)
            .max_servers(EPISODE_EXTRA_PARAMS_MAX_SERVERS)
            .max_nodes(EPISODE_EXTRA_PARAMS_MAX_NODES)
            .max_active_requests_per_client(1)
            .max_response_buffer_size(1)
            .open_or_create()?;

        let backpressure_service_name: ServiceName = BACKPRESSURE_SERVICE.try_into()?;
        let backpressure_service = node
            .service_builder(&backpressure_service_name)
            .publish_subscribe::<BackpressureEvent>()
            .max_publishers(BACKPRESSURE_MAX_PUBLISHERS)
            .max_subscribers(BACKPRESSURE_MAX_SUBSCRIBERS)
            .max_nodes(BACKPRESSURE_MAX_NODES)
            .open_or_create()?;

        let stored_service_name: ServiceName = EPISODE_STORED_SERVICE.try_into()?;
        let stored_service = node
            .service_builder(&stored_service_name)
            .publish_subscribe::<EpisodeStored>()
            .max_publishers(EPISODE_LIFECYCLE_MAX_PUBLISHERS)
            .max_subscribers(EPISODE_LIFECYCLE_MAX_SUBSCRIBERS)
            .max_nodes(EPISODE_LIFECYCLE_MAX_NODES)
            .open_or_create()?;

        let dropped_service_name: ServiceName = EPISODE_DROPPED_SERVICE.try_into()?;
        let dropped_service = node
            .service_builder(&dropped_service_name)
            .publish_subscribe::<EpisodeDropped>()
            .max_publishers(EPISODE_LIFECYCLE_MAX_PUBLISHERS)
            .max_subscribers(EPISODE_LIFECYCLE_MAX_SUBSCRIBERS)
            .max_nodes(EPISODE_LIFECYCLE_MAX_NODES)
            .open_or_create()?;

        let mut recording_permits = Vec::new();
        for group in config
            .control_groups
            .iter()
            .filter(|group| group.toggle_disabled_following)
        {
            let topic = rollio_bus::teleop_group_permit_service_name(&group.id);
            let name: ServiceName = topic.as_str().try_into()?;
            let service = node
                .service_builder(&name)
                .publish_subscribe::<TeleopGate>()
                .subscriber_max_buffer_size(rollio_bus::STATE_BUFFER)
                .history_size(rollio_bus::STATE_BUFFER)
                .max_publishers(rollio_bus::STATE_MAX_PUBLISHERS)
                .max_subscribers(rollio_bus::STATE_MAX_SUBSCRIBERS)
                .max_nodes(rollio_bus::STATE_MAX_NODES)
                .open_or_create()?;
            recording_permits.push(RecordingPermit {
                subscriber: service.subscriber_builder().create()?,
                latest: std::cell::Cell::new(None),
                revoked_at: std::cell::Cell::new(None),
            });
        }
        Ok(Self {
            recording_permits,
            _node: node,
            control_publisher: control_service.publisher_builder().create()?,
            episode_extra_params_server: extra_params_service.server_builder().create()?,
            episode_extra_params_prepare_client: prepare_service.client_builder().create()?,
            episode_command_subscriber: command_service.subscriber_builder().create()?,
            episode_status_publisher: status_service.publisher_builder().create()?,
            backpressure_subscriber: backpressure_service.subscriber_builder().create()?,
            episode_stored_subscriber: stored_service.subscriber_builder().create()?,
            episode_dropped_subscriber: dropped_service.subscriber_builder().create()?,
        })
    }

    fn recording_permission(&self) -> Result<(bool, Option<u64>), Box<dyn Error>> {
        let mut can_start = true;
        let mut cutoff: Option<u64> = None;
        for permit in &self.recording_permits {
            let mut revoked_in_drain = None;
            while let Some(sample) = permit.subscriber.receive()? {
                let gate = *sample.payload();
                if !gate.permits_recording_continuation() {
                    let boundary = permit.revoked_at.get().unwrap_or(gate.timestamp_us);
                    permit.revoked_at.set(Some(boundary));
                    if permit
                        .latest
                        .get()
                        .is_some_and(|previous| previous.permits_recording_continuation())
                    {
                        revoked_in_drain.get_or_insert(boundary);
                    }
                } else {
                    permit.revoked_at.set(None);
                }
                permit.latest.set(Some(gate));
            }
            let now_us = std::time::SystemTime::now()
                .duration_since(std::time::UNIX_EPOCH)?
                .as_micros() as u64;
            let (allowed, gate_cutoff) =
                recording_permission_for_gate(permit.latest.get(), permit.revoked_at.get(), now_us);
            can_start &= allowed && revoked_in_drain.is_none();
            for boundary in revoked_in_drain.into_iter().chain(gate_cutoff) {
                let boundary = boundary.min(now_us);
                cutoff = Some(cutoff.map_or(boundary, |old| old.min(boundary)));
            }
        }
        Ok((can_start, cutoff))
    }

    fn drain_episode_commands(&self) -> Result<Vec<EpisodeCommand>, Box<dyn Error>> {
        let mut commands = Vec::new();
        loop {
            let Some(sample) = self.episode_command_subscriber.receive()? else {
                return Ok(commands);
            };
            commands.push(*sample.payload());
        }
    }

    fn drain_episode_extra_param_requests(
        &self,
        state: &mut EpisodeExtraParamsState,
    ) -> Result<(), Box<dyn Error>> {
        while let Some(active_request) = self.episode_extra_params_server.receive()? {
            let request = *active_request.payload();
            let response = state.handle_request(&request);
            active_request
                .loan_uninit()?
                .write_payload(response)
                .send()?;
        }
        Ok(())
    }

    fn prepare_episode_extra_params(
        &self,
        episode_index: u32,
        snapshot: &EpisodeExtraParamSnapshot,
    ) -> Result<(), Box<dyn Error>> {
        let request_json = serde_json::json!({
            "episode_index": episode_index,
            "revision": snapshot.revision,
            "params": snapshot.params,
        })
        .to_string();
        let request = EpisodeExtraParamsRequest::try_new(&request_json)?;
        let pending = self
            .episode_extra_params_prepare_client
            .send_copy(request)?;
        if pending.number_of_server_connections() == 0 {
            return Err("no assembler extra-param prepare server connected".into());
        }

        let started_at = Instant::now();
        loop {
            if let Some(response) = pending.receive()? {
                let value: serde_json::Value = serde_json::from_str(response.as_str())?;
                if value
                    .get("accepted")
                    .and_then(|value| value.as_bool())
                    .unwrap_or(false)
                {
                    return Ok(());
                }
                let message = value
                    .get("message")
                    .and_then(|value| value.as_str())
                    .unwrap_or("assembler rejected extra params");
                return Err(message.to_string().into());
            }
            if started_at.elapsed() > Duration::from_secs(2) {
                return Err("timed out waiting for assembler extra-param prepare response".into());
            }
            match self._node.wait(Duration::from_millis(2)) {
                Ok(()) => {}
                Err(NodeWaitFailure::Interrupt | NodeWaitFailure::TerminationRequest) => {
                    return Err(
                        "interrupted while waiting for assembler extra-param prepare response"
                            .into(),
                    );
                }
            }
        }
    }

    fn publish_control_event(&self, event: ControlEvent) -> Result<(), Box<dyn Error>> {
        self.control_publisher.send_copy(event)?;
        Ok(())
    }

    fn publish_status(&self, status: EpisodeStatus) -> Result<(), Box<dyn Error>> {
        self.episode_status_publisher.send_copy(status)?;
        Ok(())
    }

    fn drain_backpressure_events(&self) -> Result<Vec<BackpressureEvent>, Box<dyn Error>> {
        let mut events = Vec::new();
        loop {
            let Some(sample) = self.backpressure_subscriber.receive()? else {
                return Ok(events);
            };
            events.push(*sample.payload());
        }
    }

    fn drain_episode_stored(&self) -> Result<Vec<EpisodeStored>, Box<dyn Error>> {
        let mut events = Vec::new();
        loop {
            let Some(sample) = self.episode_stored_subscriber.receive()? else {
                return Ok(events);
            };
            events.push(*sample.payload());
        }
    }

    fn drain_episode_dropped(&self) -> Result<Vec<EpisodeDropped>, Box<dyn Error>> {
        let mut events = Vec::new();
        loop {
            let Some(sample) = self.episode_dropped_subscriber.receive()? else {
                return Ok(events);
            };
            events.push(*sample.payload());
        }
    }

    fn send_shutdown(&self) -> Result<(), Box<dyn Error>> {
        self.publish_control_event(ControlEvent::Shutdown)
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use rollio_types::config::{
        ChannelCommandDefaults, LeaderVelocityFilterConfig, MappingStrategy, ProjectConfig,
        RobotCommandKind, RobotStateKind, TeleopRuntimeConfigV2,
    };
    use rollio_types::messages::{FixedString256, FixedString64};
    use std::fs;
    use std::path::PathBuf;
    use std::time::{SystemTime, UNIX_EPOCH};

    #[test]
    fn recording_requires_fresh_valid_group_permits() {
        let gate = Some(TeleopGate::group_permit(1_000_000, 1, true, false));
        assert_eq!(
            recording_permission_for_gate(gate, None, 1_050_000),
            (true, None)
        );
        assert_eq!(
            recording_permission_for_gate(None, None, 1_050_000),
            (false, Some(1_050_000))
        );
        assert_eq!(
            recording_permission_for_gate(gate, None, 1_200_001),
            (false, Some(1_200_000))
        );
        assert_eq!(
            recording_permission_for_gate(gate, None, 999_999),
            (false, Some(999_999))
        );
    }

    #[test]
    fn operator_disable_allows_recording_to_continue_with_fresh_heartbeats() {
        let operator = TeleopGate::group_permit(1_000_000, 1, false, true);
        assert!(!operator.permits_motion());
        assert_eq!(
            recording_permission_for_gate(Some(operator), None, 1_050_000),
            (false, None)
        );
        assert_eq!(
            recording_permission_for_gate(Some(operator), None, 1_200_001),
            (false, Some(1_200_000))
        );

        let fault = TeleopGate::group_permit(1_090_000, 2, false, false);
        assert_eq!(
            recording_permission_for_gate(Some(fault), Some(1_080_000), 1_100_000),
            (false, Some(1_080_000))
        );
    }

    #[test]
    fn operator_park_permit_only_continues_an_existing_recording() {
        let gate = TeleopGate::group_permit(1_000_000, 1, false, true);
        let (can_start, cutoff) = recording_permission_for_gate(Some(gate), None, 1_050_000);
        assert!(!can_start);
        assert_eq!(cutoff, None);

        let now = Instant::now();
        let mut lifecycle = EpisodeLifecycle::default();
        lifecycle.handle_command(EpisodeCommand::Trigger, now);
        // Healthy continuation leaves the next X available to stop the episode.
        assert!(matches!(
            lifecycle
                .handle_command(EpisodeCommand::Trigger, now)
                .as_slice(),
            [ControlEvent::RecordingStop { .. }]
        ));
        assert_eq!(lifecycle.state(), EpisodeState::Pending);
    }

    #[test]
    fn signal_trigger_is_successful_shutdown() {
        result_for_shutdown_trigger(&ShutdownTrigger::Signal)
            .expect("signal-driven shutdown should succeed");
    }

    #[test]
    fn dataloop_runtime_warning_only_for_missing_optional_runtime() {
        let mut config = include_str!("../../config/config.example.toml")
            .parse::<ProjectConfig>()
            .expect("example config should parse");

        assert_eq!(dataloop_runtime_warning(&config, false), None);

        config.storage.backend = StorageBackend::Dataloop;
        assert_eq!(dataloop_runtime_warning(&config, true), None);
        assert_eq!(
            dataloop_runtime_warning(&config, false),
            Some(DATALOOP_RUNTIME_MISSING_WARNING)
        );
    }

    #[cfg(unix)]
    #[test]
    fn child_exit_trigger_returns_error() {
        use std::os::unix::process::ExitStatusExt;

        let trigger = ShutdownTrigger::ChildExited {
            id: "ui".into(),
            status: std::process::ExitStatus::from_raw(0),
        };

        let error = result_for_shutdown_trigger(&trigger)
            .expect_err("child exit should surface as an error");
        assert!(
            error
                .to_string()
                .contains("child \"ui\" exited with status"),
            "error should include child context"
        );
    }

    #[test]
    fn build_teleop_spec_expands_identity_mapping_and_names() {
        let teleop = TeleopRuntimeConfigV2 {
            process_id: "leader_arm-to-follower_arm".into(),
            leader_channel_id: "robot/leader_arm/arm".into(),
            follower_channel_id: "robot/follower_arm/arm".into(),
            leader_state_kind: RobotStateKind::JointPosition,
            leader_state_topic: "robot/leader_arm/state".into(),
            follower_command_kind: RobotCommandKind::JointPosition,
            follower_command_topic: "robot/follower_arm/command".into(),
            ruckig_smoothing_enabled: true,
            follower_state_kind: None,
            follower_state_topic: None,
            follower_motion_limits: Default::default(),
            control_rate_hz: 250.0,
            mapping: MappingStrategy::DirectJoint,
            joint_index_map: (0..6).collect(),
            joint_scales: vec![1.0; 6],
            cartesian_base_transform: [0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 1.0],
            cartesian_position_scales: [1.0; 3],
            cartesian_relative: false,
            leader_gate_topic: None,
            group_permit_topic: None,
            group_permit_timeout_ms: None,
            control_group_id: None,
            route_health_topic: None,
            cartesian_tool_alignment: [0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 1.0],
            cartesian_orientation_frame: Default::default(),
            relative_hold_timeout_ms: 30,
            relative_fault_timeout_ms: 100,
            follower_mode_info_topic: None,
            command_defaults: ChannelCommandDefaults::default(),
            velocity_filter: LeaderVelocityFilterConfig::default(),
        };

        let spec = build_teleop_spec(&teleop, Path::new("."), Path::new("."), Path::new("."))
            .expect("teleop spec should build");

        assert_eq!(spec.id, "teleop-leader_arm-to-follower_arm");
        assert_eq!(spec.command.program, OsString::from("rollio-teleop-router"));
        assert_eq!(spec.command.args[0], OsString::from("run"));
        let inline = spec.command.args[2].to_string_lossy();
        assert!(inline.contains("joint_index_map = [0, 1, 2, 3, 4, 5]"));
        assert!(inline.contains("leader_state_topic = \"robot/leader_arm/state\""));
        assert!(inline.contains("follower_command_topic = \"robot/follower_arm/command\""));
    }

    #[test]
    fn build_collect_specs_adds_encoder_assembler_and_storage_children() {
        let mut config = include_str!("../../config/config.example.toml")
            .parse::<ProjectConfig>()
            .expect("example config should parse");
        let workspace_root = temp_workspace_root();
        let staging_root = workspace_root.join("staging");
        config.assembler.staging_dir = staging_root.to_string_lossy().into_owned();
        create_fake_web_bundle(&workspace_root);

        let specs = build_collect_specs(
            &config,
            &workspace_root,
            &workspace_root,
            Path::new("."),
            Path::new("."),
            Path::new("."),
        )
        .expect("specs should build");

        let ids = specs
            .iter()
            .map(|spec| spec.id.as_str())
            .collect::<Vec<_>>();
        // Each preview-enabled camera produces both a recording-role
        // and a preview-role encoder spec.
        assert!(ids.contains(&"encoder-recording-camera_top-color"));
        assert!(ids.contains(&"encoder-recording-camera_side-color"));
        assert!(ids.contains(&"encoder-preview-camera_top-color"));
        assert!(ids.contains(&"encoder-preview-camera_side-color"));
        assert!(ids.contains(&"assembler"));
        assert!(ids.contains(&"storage"));
        assert!(
            ids.contains(&"control-server"),
            "control-server child should be present: {ids:?}"
        );

        let control_spec = specs
            .iter()
            .find(|spec| spec.id == "control-server")
            .expect("control-server spec should exist");
        let control_inline = control_spec.command.args[1].to_string_lossy();
        assert!(
            control_inline.contains("role = \"collect\""),
            "expected collect role: {control_inline}"
        );
        assert!(
            control_inline.contains("dataloop_config_enabled = false"),
            "local storage should not enable dataloop config routing: {control_inline}"
        );
        assert!(
            control_inline.contains("port = "),
            "expected control port: {control_inline}"
        );

        let encoder_spec = specs
            .iter()
            .find(|spec| spec.id == "encoder-recording-camera_top-color")
            .expect("recording encoder spec should exist");
        let inline = encoder_spec.command.args[2].to_string_lossy();
        assert!(inline.contains("process_id = \"encoder.camera_top.color\""));
        assert!(inline.contains("frame_topic = \"camera_top/color/frames\""));
        assert!(inline.contains("role = \"recording\""));
        // No more file-mode output_dir; recording packets go to iceoryx2.
        assert!(!inline.contains("output_dir"));
        assert!(inline.contains("recording-packets"));

        let assembler_spec = specs
            .iter()
            .find(|spec| spec.id == "assembler")
            .expect("assembler spec should exist");
        let assembler_inline = assembler_spec.command.args[2].to_string_lossy();
        // File mode is gone; assembler is packets-only.
        assert!(!assembler_inline.contains("encoded_handoff"));
        assert!(assembler_inline.contains("process_id = \"episode-lerobot\""));
        assert!(assembler_inline.contains("recording_packet_topic"));

        let storage_spec = specs
            .iter()
            .find(|spec| spec.id == "storage")
            .expect("storage spec should exist");
        let storage_inline = storage_spec.command.args[2].to_string_lossy();
        // This test fixture is lerobot-format → the lerobot-specific storage binary.
        assert!(storage_inline.contains("process_id = \"storage-local-lerobot\""));

        let ui_spec = specs
            .iter()
            .find(|spec| spec.id == "ui")
            .expect("ui spec should exist");
        assert_eq!(
            ui_spec.command.program,
            OsString::from("rollio-web-gateway")
        );
        assert_eq!(ui_spec.command.args[0], OsString::from("--config-inline"));
        assert_eq!(ui_spec.command.args[2], OsString::from("--asset-dir"));
        assert_eq!(
            ui_spec.command.args[3],
            workspace_root.join("ui/web/dist").into_os_string()
        );
        let ui_inline = ui_spec.command.args[1].to_string_lossy();
        assert!(
            ui_inline.contains("control_websocket_url = "),
            "ui spec should include control upstream URL: {ui_inline}"
        );
        assert!(
            ui_inline.contains("preview_websocket_url = "),
            "ui spec should include preview upstream URL: {ui_inline}"
        );

        let _ = fs::remove_dir_all(workspace_root);
    }

    #[test]
    fn build_collect_specs_enables_dataloop_config_only_for_dataloop_storage() {
        let mut config = include_str!("../../config/config.example.toml")
            .parse::<ProjectConfig>()
            .expect("example config should parse");
        let workspace_root = temp_workspace_root();
        let staging_root = workspace_root.join("staging");
        config.assembler.staging_dir = staging_root.to_string_lossy().into_owned();
        config.storage.backend = StorageBackend::Dataloop;
        config.storage.endpoint = None;
        config.storage.dataloop_project_id = None;
        config.storage.dataloop_token = None;
        create_fake_web_bundle(&workspace_root);

        let specs = build_collect_specs(
            &config,
            &workspace_root,
            &workspace_root,
            Path::new("."),
            Path::new("."),
            Path::new("."),
        )
        .expect("specs should build");

        let control_inline = specs
            .iter()
            .find(|spec| spec.id == "control-server")
            .expect("control-server spec should exist")
            .command
            .args[1]
            .to_string_lossy();
        assert!(
            control_inline.contains("dataloop_config_enabled = true"),
            "dataloop storage should enable config routing: {control_inline}"
        );
        let storage_spec = specs
            .iter()
            .find(|spec| spec.id == "storage")
            .expect("storage spec should exist");
        assert_eq!(
            storage_spec.command.program,
            OsString::from("rollio-storage-dataloop")
        );
        let storage_inline = storage_spec.command.args[2].to_string_lossy();
        assert!(
            storage_inline.contains("state_id = \"default\""),
            "storage runtime should carry a project state id: {storage_inline}"
        );

        let _ = fs::remove_dir_all(workspace_root);
    }

    #[test]
    fn build_preview_specs_skips_teleop_router_for_intervention_mode() {
        let mut config = include_str!("../../config/config.example.toml")
            .parse::<ProjectConfig>()
            .expect("example config should parse");
        config.mode = rollio_types::config::CollectionMode::Intervention;
        config.pairings.clear();

        let specs = build_preview_specs(&config, Path::new("."), Path::new("."), Path::new("."))
            .expect("specs should build");

        assert!(
            specs.iter().all(|spec| !spec.id.starts_with("teleop-")),
            "intervention previews should not spawn teleop router children"
        );
    }

    #[test]
    fn collect_control_events_blocks_start_until_storage_completes() {
        let now = Instant::now();
        let mut lifecycle = EpisodeLifecycle::default();
        let mut start_blocked = false;
        let mut empty_metadata_warning_emitted = false;
        let (start_events, changed) = collect_control_events(
            &mut lifecycle,
            vec![
                EpisodeCommand::Trigger,
                EpisodeCommand::Trigger,
                EpisodeCommand::Trigger,
            ],
            &mut start_blocked,
            &mut empty_metadata_warning_emitted,
            now,
            &nonempty_extra_params(),
            |_, _| Ok(()),
        );
        assert!(changed);
        assert_eq!(start_events.len(), 3);
        assert!(matches!(
            start_events[0],
            ControlEvent::RecordingStart {
                episode_index: 0,
                ..
            }
        ));
        assert!(matches!(
            start_events[2],
            ControlEvent::EpisodeKeep { episode_index: 0 }
        ));

        start_blocked = true;
        let (blocked_events, changed) = collect_control_events(
            &mut lifecycle,
            vec![EpisodeCommand::Trigger],
            &mut start_blocked,
            &mut empty_metadata_warning_emitted,
            now,
            &nonempty_extra_params(),
            |_, _| Ok(()),
        );
        assert!(blocked_events.is_empty());
        assert!(!changed);
        assert_eq!(lifecycle.state(), EpisodeState::Idle);

        start_blocked = true;
        let stored_changed = apply_episode_stored_events(
            &mut lifecycle,
            &mut start_blocked,
            &[EpisodeStored {
                episode_index: 0,
                dataset_episode_index: 0,
                output_path: FixedString256::new("./output"),
            }],
        );
        assert!(stored_changed);
        assert!(!start_blocked);
        assert_eq!(lifecycle.status(now).episode_count, 1);
    }

    #[test]
    fn apply_backpressure_events_blocks_future_starts() {
        let mut start_blocked = false;
        apply_backpressure_events(
            &mut start_blocked,
            &[BackpressureEvent {
                process_id: FixedString64::new("encoder.camera_top"),
                queue_name: FixedString64::new("frame_queue"),
            }],
        );
        assert!(start_blocked);
    }

    #[test]
    fn collect_control_events_blocks_start_when_extra_param_prepare_fails() {
        let now = Instant::now();
        let mut lifecycle = EpisodeLifecycle::default();
        let mut start_blocked = false;
        let mut empty_metadata_warning_emitted = false;

        let (events, changed) = collect_control_events(
            &mut lifecycle,
            vec![EpisodeCommand::Trigger],
            &mut start_blocked,
            &mut empty_metadata_warning_emitted,
            now,
            &nonempty_extra_params(),
            |_, _| Err("prepare failed".into()),
        );

        assert!(events.is_empty());
        assert!(!changed);
        assert_eq!(lifecycle.state(), EpisodeState::Idle);
    }

    #[test]
    fn collect_control_events_starts_when_metadata_empty() {
        let now = Instant::now();
        let mut lifecycle = EpisodeLifecycle::default();
        let mut start_blocked = false;
        let mut empty_metadata_warning_emitted = false;
        let mut prepare_calls = 0;
        let mut prepared_empty_metadata = false;

        let (events, changed) = collect_control_events(
            &mut lifecycle,
            vec![EpisodeCommand::Trigger],
            &mut start_blocked,
            &mut empty_metadata_warning_emitted,
            now,
            &empty_extra_params(),
            |_, snapshot| {
                prepare_calls += 1;
                prepared_empty_metadata = snapshot.params.is_empty();
                Ok(())
            },
        );

        assert!(changed);
        assert_eq!(prepare_calls, 1);
        assert!(prepared_empty_metadata);
        assert!(empty_metadata_warning_emitted);
        assert!(matches!(
            events.as_slice(),
            [ControlEvent::RecordingStart {
                episode_index: 0,
                ..
            }]
        ));
        assert_eq!(lifecycle.state(), EpisodeState::Recording);
    }

    #[test]
    fn collect_control_events_idle_abort_does_not_emit_empty_metadata_warning() {
        let now = Instant::now();
        let mut lifecycle = EpisodeLifecycle::default();
        let mut start_blocked = false;
        let mut empty_metadata_warning_emitted = false;

        let (events, changed) = collect_control_events(
            &mut lifecycle,
            vec![EpisodeCommand::Abort],
            &mut start_blocked,
            &mut empty_metadata_warning_emitted,
            now,
            &empty_extra_params(),
            |_, _| Ok(()),
        );

        assert!(events.is_empty());
        assert!(!changed);
        assert!(!empty_metadata_warning_emitted);
        assert_eq!(lifecycle.state(), EpisodeState::Idle);
    }

    fn empty_extra_params() -> EpisodeExtraParamSnapshot {
        EpisodeExtraParamSnapshot {
            revision: 0,
            params: Default::default(),
        }
    }

    fn nonempty_extra_params() -> EpisodeExtraParamSnapshot {
        let mut params = rollio_types::messages::EpisodeExtraParams::new();
        params.insert("action_id".into(), serde_json::json!("a1"));
        EpisodeExtraParamSnapshot {
            revision: 1,
            params,
        }
    }

    fn temp_workspace_root() -> PathBuf {
        let suffix = SystemTime::now()
            .duration_since(UNIX_EPOCH)
            .unwrap_or_default()
            .as_nanos();
        let root = std::env::temp_dir().join(format!("rollio-controller-tests-{suffix}"));
        fs::create_dir_all(&root).expect("temp workspace root should exist");
        root
    }

    fn create_fake_web_bundle(workspace_root: &Path) {
        let ui_dir = workspace_root.join("ui/web/dist");
        fs::create_dir_all(&ui_dir).expect("ui dist dir should exist");
        fs::write(
            ui_dir.join("index.html"),
            "<!doctype html>\n<title>Rollio UI</title>\n",
        )
        .expect("fake ui bundle should be written");
    }

    #[cfg(unix)]
    #[test]
    fn terminate_collect_children_does_not_wait_full_timeout_for_signal_only_children() {
        let workspace = temp_workspace_root();
        let log_dir = workspace.join("logs");
        let spawn_shell = |id: &str, script: &str| {
            let spec = ChildSpec {
                id: id.into(),
                command: crate::process::ResolvedCommand {
                    program: "sh".into(),
                    args: vec!["-c".into(), script.into()],
                },
                working_directory: workspace.clone(),
                inherit_stdio: false,
                env: Vec::new(),
            };
            spawn_child(&spec, &log_dir).expect("test child should spawn")
        };

        let mut children = vec![
            spawn_shell("control-server", "sleep 30"),
            spawn_shell("visualizer", "exit 0"),
            spawn_shell("ui", "sleep 30"),
        ];

        let started = Instant::now();
        terminate_collect_children(
            &mut children,
            Duration::from_secs(30),
            Duration::from_millis(20),
        )
        .expect("terminate_collect_children should succeed");

        assert!(
            started.elapsed() < Duration::from_secs(3),
            "signal-only children stalled shutdown for {:?}",
            started.elapsed()
        );
        for child in &mut children {
            assert!(
                child.child.try_wait().expect("try_wait").is_some(),
                "child {} should have exited",
                child.id
            );
        }
        let _ = fs::remove_dir_all(&workspace);
    }
}
