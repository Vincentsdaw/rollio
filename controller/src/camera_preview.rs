//! Camera-only preparation runtime. No robot, episode controller, assembler or storage.
use crate::process::{poll_children_once, spawn_child, terminate_children, ChildSpec, ShutdownTrigger};
use crate::runtime_paths::{current_executable_dir, resolve_state_dir, workspace_root};
use crate::runtime_plan::build_preview_specs;
use clap::Parser;
use rollio_types::config::{CollectionMode, DeviceType, ProjectConfig};
use signal_hook::consts::signal::{SIGINT, SIGTERM};
use std::error::Error;
use std::path::{Path, PathBuf};
use std::io::{Read, Seek, SeekFrom};
use std::sync::atomic::{AtomicBool, Ordering};
use std::sync::Arc;
use std::time::Duration;

#[derive(Parser)]
struct Args {
    #[arg(long)]
    config: PathBuf,
    #[arg(long, default_value_t = 19091)]
    port: u16,
    #[arg(long)]
    log_dir: PathBuf,
}

fn cameras_only(mut config: ProjectConfig, port: u16) -> Result<ProjectConfig, Box<dyn Error>> {
    config.devices.retain(|device| {
        matches!(device.driver.as_str(), "realsense" | "v4l2")
            && !device.channels.is_empty()
            && device.channels.iter().all(|channel| channel.kind == DeviceType::Camera)
    });
    if config.devices.is_empty() {
        return Err("no supported cameras in the selected config".into());
    }
    config.mode = CollectionMode::Intervention;
    config.pairings.clear();
    config.control_groups.clear();
    config.visualizer.port = port;
    for device in &mut config.devices {
        // Keep logical camera names for the UI; use independent camera data topics.
        device.bus_root = format!("console_preview_{}_{}", std::process::id(), device.bus_root);
        for channel in &mut device.channels {
            channel.record_enabled = false;
            channel.preview_enabled = true;
        }
    }
    config.validate()?;
    Ok(config)
}

pub fn run() -> Result<(), Box<dyn Error>> {
    let args = Args::parse();
    let config = cameras_only(ProjectConfig::from_file(&args.config)?, args.port)?;
    let root = workspace_root()?;
    let state = resolve_state_dir()?;
    let executable = current_executable_dir()?;
    let specs = build_preview_specs(&config, &root, &state, &executable)?;
    let stop = Arc::new(AtomicBool::new(false));
    signal_hook::flag::register(SIGINT, Arc::clone(&stop))?;
    signal_hook::flag::register(SIGTERM, Arc::clone(&stop))?;
    supervise(&specs, &args.log_dir, &stop, unsafe { libc::getppid() })
}

fn failure_detail(log_dir: &Path, id: &str) -> String {
    let path = log_dir.join(format!("{id}.log"));
    // Child IDs come from our runtime plan; read only the failed child's tail.
    let tail = (|| -> std::io::Result<String> {
        let mut file = std::fs::File::open(path)?;
        let len = file.metadata()?.len();
        file.seek(SeekFrom::Start(len.saturating_sub(2000)))?;
        let mut data = Vec::new();
        file.take(2000).read_to_end(&mut data)?;
        Ok(String::from_utf8_lossy(&data).trim().to_owned())
    })();
    tail.unwrap_or_default()
}

fn supervise(specs: &[ChildSpec], log_dir: &Path, stop: &AtomicBool, parent_pid: libc::pid_t) -> Result<(), Box<dyn Error>> {
    let mut children = Vec::new();
    let result = (|| -> Result<(), Box<dyn Error>> {
        for spec in specs {
            if stop.load(Ordering::Relaxed) || unsafe { libc::getppid() } != parent_pid {
                return Ok(());
            }
            children.push(spawn_child(spec, log_dir)?);
        }
        eprintln!("Camera preview running; no recording or robot processes. Logs: {}", log_dir.display());
        // A console crash/restart must not leave its camera owner running forever.
        while !stop.load(Ordering::Relaxed) && unsafe { libc::getppid() } == parent_pid {
            if let Some(ShutdownTrigger::ChildExited { id, status }) = poll_children_once(&mut children)? {
                return Err(format!("preview child {id} exited: {status}; {}; see {}", failure_detail(log_dir, &id), log_dir.display()).into());
            }
            std::thread::sleep(Duration::from_millis(100));
        }
        Ok(())
    })();
    // Signal ONLY our camera/encoder/visualizer children. Never broadcast a global
    // control/events Shutdown that could interfere with another collection process.
    for child in &mut children {
        if child.child.try_wait()?.is_none() {
            // The child handle still owns this live process; signal no other PID.
            unsafe {
                libc::kill(child.child.id() as libc::pid_t, SIGINT);
            }
        }
    }
    terminate_children(&mut children, Duration::from_secs(8), Duration::from_millis(100))?;
    result
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn preview_cannot_spawn_robot_recording_or_teleop_paths() {
        let original: ProjectConfig = include_str!("../../config/xrobot-piper-dual.toml").parse().unwrap();
        let original_text = toml::to_string(&original).unwrap();
        let preview = cameras_only(original.clone(), 19091).unwrap();
        assert_eq!(preview.devices.len(), 3);
        assert!(preview.pairings.is_empty());
        assert!(preview.control_groups.is_empty());
        assert_eq!(preview.mode, CollectionMode::Intervention);
        for device in &preview.devices {
            assert!(device.channels.iter().all(|c| c.kind == DeviceType::Camera && !c.record_enabled));
        }
        for encoder in preview.encoder_runtime_configs_v2() {
            assert!(encoder.recording.is_none());
            assert!(encoder.preview.is_some());
        }
        let root = workspace_root().unwrap();
        let specs = build_preview_specs(&preview, &root, &root, &root.join("target/debug")).unwrap();
        assert_eq!(specs.len(), 7); // three drivers, three preview encoders, one visualizer
        for spec in specs {
            let program = spec.command.program.to_string_lossy();
            for forbidden in ["piper", "xrobot", "teleop", "episode", "storage", "control-server"] {
                assert!(!program.contains(forbidden), "unexpected preview process: {program}");
            }
        }
        assert_eq!(toml::to_string(&original).unwrap(), original_text);
    }

    fn sleeper_spec(directory: &Path) -> ChildSpec {
        use crate::process::ResolvedCommand;
        ChildSpec {
            id: "sleeper".into(),
            command: ResolvedCommand {
                program: "sh".into(),
                args: vec!["-c".into(), "echo $$ > child.pid; exec sleep 30".into()],
            },
            working_directory: directory.to_owned(),
            ..Default::default()
        }
    }

    #[test]
    fn supervisor_reaps_children_after_failure() {
        let directory = tempfile::tempdir().unwrap();
        let sleeper = sleeper_spec(directory.path());
        let mut crasher = sleeper.clone();
        crasher.id = "crasher".into();
        crasher.command.args[1] = "while [ ! -f child.pid ]; do sleep 0.01; done; echo 'Device or resource busy' >&2; exit 16".into();
        let result = supervise(&[sleeper, crasher], directory.path(), &AtomicBool::new(false), unsafe { libc::getppid() });
        assert!(result.unwrap_err().to_string().contains("Device or resource busy"));
        let pid: i32 = std::fs::read_to_string(directory.path().join("child.pid")).unwrap().trim().parse().unwrap();
        assert_eq!(unsafe { libc::kill(pid, 0) }, -1, "preview child must be reaped");
    }

    #[test]
    fn changed_parent_prevents_camera_startup() {
        let directory = tempfile::tempdir().unwrap();
        supervise(&[sleeper_spec(directory.path())], directory.path(), &AtomicBool::new(false), -1).unwrap();
        assert!(!directory.path().join("child.pid").exists());
    }

    #[test]
    fn no_cameras_is_an_error() {
        let mut config: ProjectConfig = include_str!("../../config/xrobot-piper-dual.toml").parse().unwrap();
        config.devices.retain(|d| d.driver == "piper");
        assert!(cameras_only(config, 19091).is_err());
    }
}
