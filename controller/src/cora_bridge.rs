//! Lazy lifecycle owner for the single `rollio-cora-bridge` process.
//!
//! # Why this exists
//!
//! The cora redesign routes ALL cora DDS traffic through ONE persistent
//! `rollio-cora-bridge` participant. The relay-based cora drivers
//! (imu / tactile / gripper / button / metadata-cora) never touch DDS: at
//! startup they `relay_subscribe` to the bridge over iceoryx2, and the cora
//! `probe` path RPCs the bridge for the topic list. Both require the bridge to
//! already be running AND ready (its iceoryx2 RPC server reachable) before:
//!
//!   (a) setup discovery runs the cora probes, and
//!   (b) collect spawns the cora device children.
//!
//! `camera-cora` is deliberately *not* a bridge consumer — it is a C++ driver
//! that owns its own DDS participant — so a pure camera-cora run does not need
//! the bridge (see [`config_has_relay_cora_device`]).
//!
//! # Ownership model (investigated, see Task 5 report)
//!
//! `setup` and `collect` are SEPARATE clap subcommands dispatched from
//! `rollio::run_cli` — each `rollio` invocation is its own OS process. There is
//! therefore no shared long-lived controller across the two; each invocation
//! owns at most one [`CoraBridgeHandle`] on its own stack, spawns the bridge on
//! first need, and tears it down via `Drop` when the handle leaves scope (i.e.
//! on every controller exit path). This keeps the invariant "only one bridge
//! participant ever runs concurrently" trivially true: a process spawns at most
//! one, and `ensure_started` is idempotent.

use std::ffi::OsString;
use std::path::Path;
use std::time::{Duration, Instant};

use cora_relay_client::CoraBridgeClient;
use rollio_bus::cora_discovery::resolve_dds_domain_id;
use rollio_types::config::ProjectConfig;

use crate::process::{spawn_child, terminate_children, ChildSpec, ManagedChild, ResolvedCommand};
use crate::runtime_paths::{default_device_executable_name, resolve_registered_program};

/// Registered executable basename for the bridge (see `cora-bridge/Cargo.toml`
/// `[[bin]] name`).
const BRIDGE_EXECUTABLE: &str = "rollio-cora-bridge";
/// `ChildSpec.id` (and log filename stem) for the spawned bridge.
const BRIDGE_CHILD_ID: &str = "cora-bridge";

/// Per-poll readiness RPC deadline. Short so a not-yet-serving bridge returns
/// `BridgeUnavailable` promptly instead of blocking the full RPC timeout.
const READINESS_RPC_TIMEOUT: Duration = Duration::from_millis(500);
/// Overall readiness deadline. The bridge's SHM + UDP init is sub-second in
/// practice (P2b), but we allow generous margin for a cold cargo target dir /
/// slow DDS discovery on the real machine.
const READINESS_DEADLINE: Duration = Duration::from_secs(10);
/// Gap between readiness polls.
const READINESS_POLL_INTERVAL: Duration = Duration::from_millis(150);

/// SIGTERM grace + poll cadence used when tearing the bridge down.
/// IDR-request round-trip budget. Above the bridge-side IDR timeout (2s) so the
/// controller doesn't give up before the bridge's own cora RPC does.
const IDR_REQUEST_TIMEOUT: Duration = Duration::from_secs(3);
const TEARDOWN_TIMEOUT: Duration = Duration::from_secs(5);
const TEARDOWN_POLL_INTERVAL: Duration = Duration::from_millis(50);

/// Errors from [`CoraBridgeHandle::ensure_started`].
#[derive(Debug)]
pub enum CoraBridgeError {
    /// The bridge process could not be spawned (binary missing, exec failure).
    Spawn(std::io::Error),
    /// The bridge spawned but never became ready before the deadline. The
    /// half-started process has already been terminated.
    ReadinessTimeout {
        deadline: Duration,
        last_error: Option<String>,
    },
    /// The bridge process exited on its own before becoming ready.
    ExitedEarly { status: String },
}

impl std::fmt::Display for CoraBridgeError {
    fn fmt(&self, f: &mut std::fmt::Formatter<'_>) -> std::fmt::Result {
        match self {
            CoraBridgeError::Spawn(error) => {
                write!(f, "failed to spawn {BRIDGE_EXECUTABLE}: {error}")
            }
            CoraBridgeError::ReadinessTimeout {
                deadline,
                last_error,
            } => match last_error {
                Some(detail) => write!(
                    f,
                    "{BRIDGE_EXECUTABLE} did not become ready within {deadline:?} \
                     (last error: {detail})"
                ),
                None => write!(
                    f,
                    "{BRIDGE_EXECUTABLE} did not become ready within {deadline:?}"
                ),
            },
            CoraBridgeError::ExitedEarly { status } => write!(
                f,
                "{BRIDGE_EXECUTABLE} exited before becoming ready (status {status})"
            ),
        }
    }
}

impl std::error::Error for CoraBridgeError {}

/// Returns true when `config` contains at least one cora device that relies on
/// the bridge relay, i.e. a relay-based cora driver. `camera-cora` is excluded
/// because it owns its own DDS participant and never subscribes to the relay,
/// so a pure camera-cora run must NOT start a bridge.
///
/// Matching is by resolved executable basename (explicit `executable` override
/// else `rollio-device-{driver}`), so it stays correct even if a config pins a
/// custom binary name for a known cora driver.
pub fn config_has_relay_cora_device(config: &ProjectConfig) -> bool {
    config.devices.iter().any(|device| {
        crate::runtime_plan::is_relay_cora_executable(&resolved_executable_name(device))
    })
}

/// Resolve a device's executable basename: an explicit `executable` override,
/// else the driver's conventional default. Delegates the fallback to
/// [`default_device_executable_name`] so the `rollio-device-{driver}` format
/// lives in one place.
fn resolved_executable_name(device: &rollio_types::config::BinaryDeviceConfig) -> String {
    device
        .executable
        .clone()
        .unwrap_or_else(|| default_device_executable_name(&device.driver))
}

/// Lazy, persistent-for-process-lifetime owner of the single
/// `rollio-cora-bridge` child. Hold one on the stack of the owning command
/// (`setup` or `collect`); its `Drop` SIGTERMs the bridge on every exit path.
#[derive(Default)]
pub struct CoraBridgeHandle {
    child: Option<ManagedChild>,
}

impl CoraBridgeHandle {
    pub fn new() -> Self {
        Self::default()
    }

    /// True once the bridge has been spawned and observed ready by this handle.
    /// Part of the handle's public surface (and asserted in tests); callers may
    /// use it to avoid redundant `ensure_started` calls.
    #[allow(dead_code)]
    pub fn is_running(&self) -> bool {
        self.child.is_some()
    }

    /// Ensure the bridge is running and ready. Idempotent: a second call while
    /// the bridge is already up is a cheap no-op (no re-probe, no re-spawn).
    ///
    /// On readiness timeout or early exit the half-started child is terminated
    /// before returning `Err`, so no zombie bridge is left behind.
    pub fn ensure_started(
        &mut self,
        workspace_root: &Path,
        current_exe_dir: &Path,
        log_dir: &Path,
        publish_recorder_state: bool,
    ) -> Result<(), CoraBridgeError> {
        if self.child.is_some() {
            // Already spawned + ready earlier in this process. We intentionally
            // do NOT re-poll readiness here: a bridge crash is surfaced through
            // the normal child-supervision path (`poll_children_once` →
            // teardown), not silently re-spawned.
            return Ok(());
        }

        let program =
            resolve_registered_program(BRIDGE_EXECUTABLE, workspace_root, current_exe_dir);
        let domain_id = resolve_dds_domain_id();
        let mut args = vec![
            OsString::from("run"),
            OsString::from("--domain-id"),
            OsString::from(domain_id.to_string()),
        ];
        // Opt the bridge into mirroring `control/episode-status` onto the Cora
        // DDS topic `rt/web_recorder/states`. Only passed when the project
        // enabled it, so a pure relay-cora run never creates that DDS writer.
        if publish_recorder_state {
            args.push(OsString::from("--publish-recorder-state"));
        }
        let spec = ChildSpec {
            id: BRIDGE_CHILD_ID.to_string(),
            command: ResolvedCommand { program, args },
            // The bridge doesn't care about its cwd, but `spawn_child` chdirs
            // into `working_directory` before exec, so it MUST exist. Use
            // `log_dir` (created by `spawn_child`/already present) rather than
            // `workspace_root`: when installed (deb), `workspace_root` is the
            // compile-time `CARGO_MANIFEST_DIR` parent, which does not exist on
            // the target and makes the chdir fail with ENOENT before exec.
            working_directory: log_dir.to_path_buf(),
            inherit_stdio: false,
            env: bridge_env_augmentation(),
        };

        let mut child = spawn_child(&spec, log_dir).map_err(CoraBridgeError::Spawn)?;

        match await_readiness(&mut child) {
            Ok(()) => {
                self.child = Some(child);
                Ok(())
            }
            Err(error) => {
                // Never leave a half-started bridge running.
                let _ = terminate_children(
                    std::slice::from_mut(&mut child),
                    TEARDOWN_TIMEOUT,
                    TEARDOWN_POLL_INTERVAL,
                );
                Err(error)
            }
        }
    }

    /// SIGTERM (then SIGKILL on grace expiry) the bridge if we started it.
    /// Idempotent and safe to call multiple times.
    pub fn stop(&mut self) {
        if let Some(mut child) = self.child.take() {
            let _ = terminate_children(
                std::slice::from_mut(&mut child),
                TEARDOWN_TIMEOUT,
                TEARDOWN_POLL_INTERVAL,
            );
        }
    }

    /// Best-effort: ask the bridge to force the next H.264 frame to an IDR
    /// keyframe so a freshly-started recording begins decodable. No-ops when
    /// the bridge isn't running (non-cora sessions). Connects a fresh client
    /// and swallows every error — an IDR failure must never block an episode
    /// start.
    pub fn request_idr(&self) {
        if !self.is_running() {
            return;
        }
        let result = CoraBridgeClient::connect()
            .map_err(|e| e.to_string())
            .and_then(|client| {
                client
                    .request_idr("", IDR_REQUEST_TIMEOUT)
                    .map_err(|e| e.to_string())
            });
        match result {
            Ok(()) => eprintln!("rollio: cora bridge — IDR keyframe requested for episode start"),
            Err(e) => eprintln!("rollio: cora bridge — IDR request failed (continuing): {e}"),
        }
    }
}

impl Drop for CoraBridgeHandle {
    fn drop(&mut self) {
        self.stop();
    }
}

/// Poll the bridge's list RPC until it answers (ready) or the deadline passes.
/// Also bails out early if the bridge process exits on its own.
fn await_readiness(child: &mut ManagedChild) -> Result<(), CoraBridgeError> {
    let deadline = Instant::now() + READINESS_DEADLINE;

    loop {
        // If the bridge died on its own, stop waiting immediately.
        if let Ok(Some(status)) = child.child.try_wait() {
            return Err(CoraBridgeError::ExitedEarly {
                status: status.to_string(),
            });
        }

        let last_error = match probe_ready() {
            Ok(()) => return Ok(()),
            Err(detail) => detail,
        };

        if Instant::now() >= deadline {
            return Err(CoraBridgeError::ReadinessTimeout {
                deadline: READINESS_DEADLINE,
                last_error: Some(last_error),
            });
        }

        std::thread::sleep(READINESS_POLL_INTERVAL);
    }
}

/// One readiness attempt: connect a fresh client and ask for the topic list.
/// Success (including an empty list) means the bridge's RPC server is serving.
fn probe_ready() -> Result<(), String> {
    let client = CoraBridgeClient::connect().map_err(|e| e.to_string())?;
    client
        .list_topics(READINESS_RPC_TIMEOUT)
        .map(|_| ())
        .map_err(|e| e.to_string())
}

/// Optional, additive `LD_LIBRARY_PATH` augmentation for the bridge. On the
/// real cora machine the bridge needs `/opt/cora/lib:/opt/robot_app/lib` on its
/// loader path; in dev those dirs don't exist and the inherited environment is
/// correct as-is. We therefore make this OPT-IN: set
/// `ROLLIO_CORA_BRIDGE_LD_LIBRARY_PATH` (a `:`-separated list to PREPEND) to
/// augment it. Never hardcode a required path that would break dev.
fn bridge_env_augmentation() -> Vec<(OsString, OsString)> {
    let Some(extra) = std::env::var_os("ROLLIO_CORA_BRIDGE_LD_LIBRARY_PATH") else {
        return Vec::new();
    };
    if extra.is_empty() {
        return Vec::new();
    }

    let merged = match std::env::var_os("LD_LIBRARY_PATH") {
        Some(existing) if !existing.is_empty() => {
            let mut merged = extra.clone();
            merged.push(":");
            merged.push(existing);
            merged
        }
        _ => extra,
    };
    vec![(OsString::from("LD_LIBRARY_PATH"), merged)]
}

#[cfg(test)]
mod tests {
    use super::*;
    use rollio_types::config::BinaryDeviceConfig;
    use std::path::PathBuf;
    use std::time::{SystemTime, UNIX_EPOCH};

    fn device(name: &str, executable: Option<&str>, driver: &str) -> BinaryDeviceConfig {
        BinaryDeviceConfig {
            name: name.to_string(),
            executable: executable.map(str::to_string),
            driver: driver.to_string(),
            id: name.to_string(),
            bus_root: name.to_string(),
            dds_domain_id: None,
            dds_shm_segment_size: None,
            dds_callback_threads: None,
            channels: Vec::new(),
            extra: Default::default(),
        }
    }

    fn config_with_devices(executables: &[&str]) -> ProjectConfig {
        let mut config = include_str!("../../config/config.example.toml")
            .parse::<ProjectConfig>()
            .expect("example config should parse");
        config.devices.clear();
        for (i, exe) in executables.iter().enumerate() {
            config.devices.push(device(
                &format!("dev{i}"),
                Some(exe),
                "ignored-because-executable-override",
            ));
        }
        config
    }

    #[test]
    fn relay_cora_predicate_true_for_imu_cora() {
        let config = config_with_devices(&["rollio-device-imu-cora"]);
        assert!(config_has_relay_cora_device(&config));
    }

    #[test]
    fn relay_cora_predicate_true_for_metadata_cora() {
        let config = config_with_devices(&["rollio-device-metadata-cora"]);
        assert!(config_has_relay_cora_device(&config));
    }

    #[test]
    fn relay_cora_predicate_false_for_pure_non_cora() {
        let config = config_with_devices(&["rollio-device-realsense", "rollio-device-airbot-play"]);
        assert!(!config_has_relay_cora_device(&config));
    }

    #[test]
    fn relay_cora_predicate_true_for_camera_cora() {
        // camera-cora is now a bridge-relay device (no DDS participant of its
        // own), so a camera-cora run must pull up the bridge.
        let config = config_with_devices(&["rollio-device-camera-cora"]);
        assert!(config_has_relay_cora_device(&config));
    }

    #[test]
    fn relay_cora_predicate_resolves_default_executable_from_driver() {
        // No explicit executable override: driver name maps to rollio-device-<driver>.
        let mut config = include_str!("../../config/config.example.toml")
            .parse::<ProjectConfig>()
            .expect("example config should parse");
        config.devices.clear();
        config.devices.push(device("imu", None, "imu_cora"));
        assert!(config_has_relay_cora_device(&config));
    }

    #[test]
    fn ensure_started_errors_immediately_when_bridge_binary_missing() {
        // Isolate PATH so `rollio-cora-bridge` is not found (empty workspace +
        // no target tree). Readiness is never polled: a concurrently running
        // bridge in another test must not make this test spuriously pass.
        let log_dir = unique_test_dir();
        let workspace = unique_test_dir();
        std::fs::create_dir_all(&workspace).unwrap();

        let saved_path = std::env::var_os("PATH");
        std::env::set_var("PATH", "/usr/bin:/bin");

        let mut handle = CoraBridgeHandle::new();
        let started = Instant::now();
        let result = handle.ensure_started(&workspace, &workspace, &log_dir, false);
        let elapsed = started.elapsed();

        if let Some(path) = saved_path {
            std::env::set_var("PATH", path);
        } else {
            std::env::remove_var("PATH");
        }

        let err = result.expect_err("missing bridge binary should fail at spawn");
        assert!(
            matches!(err, CoraBridgeError::Spawn(_)),
            "expected spawn failure, got {err}"
        );
        assert!(
            elapsed < Duration::from_secs(1),
            "spawn failure should be immediate, took {elapsed:?}"
        );
        assert!(!handle.is_running());

        let _ = std::fs::remove_dir_all(&workspace);
        let _ = std::fs::remove_dir_all(&log_dir);
    }

    #[test]
    fn env_augmentation_empty_without_override() {
        // The dev default: no override env → no LD_LIBRARY_PATH injection.
        // (Run with the var cleared to be deterministic.)
        std::env::remove_var("ROLLIO_CORA_BRIDGE_LD_LIBRARY_PATH");
        assert!(bridge_env_augmentation().is_empty());
    }

    fn unique_test_dir() -> PathBuf {
        let nanos = SystemTime::now()
            .duration_since(UNIX_EPOCH)
            .unwrap_or_default()
            .as_nanos();
        std::env::temp_dir().join(format!(
            "rollio-cora-bridge-tests-{nanos}-{:?}",
            std::thread::current().id()
        ))
    }
}
