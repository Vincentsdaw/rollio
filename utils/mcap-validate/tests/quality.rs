use std::collections::BTreeMap;
use std::fs::File;
use std::io::BufWriter;
use std::path::Path;
use std::process::Command;

use mcap::records::MessageHeader;
use mcap::write::Metadata;
use mcap_validate::checks::CheckStatus;
use mcap_validate::report::{self, Format, RenderOptions};
use mcap_validate::spec::{QualityGate, Spec};
use mcap_validate::validate_one;
use rollio_episode_mcap::encode;

#[test]
fn default_quality_spec_declares_every_supported_option() {
    let spec: Spec = toml::from_str(Spec::default_quality_toml()).expect("default TOML parses");
    let quality = spec.quality.expect("quality section is present");

    assert!(quality.enabled);
    assert_eq!(quality.gate, QualityGate::Core);
    assert_eq!(
        quality.metadata.required_episode,
        [
            "episode_index",
            "start_time_us",
            "stop_time_us",
            "config_toml"
        ]
    );
    assert_eq!(
        quality.metadata.required_records,
        ["camera_info", "tf_static"]
    );
    assert!(quality.video.first_frame_must_be_idr);
    assert_eq!(quality.counts.camera_delta, 0);
    assert_eq!(quality.counts.imu_delta, 0);
    assert_eq!(quality.timing_warnings.camera_phase_skew_ms, 10.0);
    assert_eq!(quality.timing_warnings.imu_phase_skew_ms, 5.0);
    assert_eq!(quality.timing_warnings.log_time_timestamp_skew_ms, 1.0);
    assert_eq!(quality.timing_warnings.large_gap_factor, 1.5);
}

#[test]
fn default_spec_can_be_written_to_tmp_and_loaded() {
    let dir = tempfile::tempdir().unwrap();
    let path = dir.path().join("generated.toml");

    Spec::write_default_quality_spec(&path).expect("writes default spec");
    let text = std::fs::read_to_string(&path).unwrap();
    assert!(text.contains("[quality]"));
    assert!(text.contains("[quality.timing_warnings]"));

    let spec = Spec::load(&path).expect("generated spec loads");
    assert!(spec.quality.expect("quality").enabled);
}

#[test]
fn quality_passes_matching_camera_and_imu_counts() {
    let dir = tempfile::tempdir().unwrap();
    let mcap_path = dir.path().join("passing.mcap");
    write_episode(
        &mcap_path,
        &[
            camera("cam_left", 1_000_000, &[h264_idr(), h264_non_idr()]),
            camera("cam_right", 1_001_000, &[h264_idr(), h264_non_idr()]),
        ],
        &[
            imu("imu_left", 1_000_000, 2),
            imu("imu_right", 1_001_000, 2),
        ],
    );
    let spec: Spec = toml::from_str(Spec::default_quality_toml()).unwrap();

    let report = validate_one(&mcap_path, &spec, false);

    assert!(report.ok, "unexpected issues: {:?}", report.issues);
    let quality = report.quality.expect("quality report");
    assert_eq!(quality.groups.camera.channels.len(), 2);
    assert_eq!(quality.groups.imu.channels.len(), 2);
    assert!(
        quality.warnings.is_empty(),
        "unexpected warnings: {:?}",
        quality.warnings
    );
}

#[test]
fn quality_fails_camera_count_mismatch() {
    let dir = tempfile::tempdir().unwrap();
    let mcap_path = dir.path().join("camera-mismatch.mcap");
    write_episode(
        &mcap_path,
        &[
            camera("cam_left", 1_000_000, &[h264_idr(), h264_non_idr()]),
            camera("cam_right", 1_001_000, &[h264_idr()]),
        ],
        &[
            imu("imu_left", 1_000_000, 2),
            imu("imu_right", 1_001_000, 2),
        ],
    );
    let spec: Spec = toml::from_str(Spec::default_quality_toml()).unwrap();

    let report = validate_one(&mcap_path, &spec, false);

    assert!(!report.ok);
    assert!(
        report
            .issues
            .iter()
            .any(|issue| issue.contains("camera frame count mismatch")),
        "issues: {:?}",
        report.issues
    );
}

#[test]
fn quality_fails_first_camera_frame_without_idr() {
    let dir = tempfile::tempdir().unwrap();
    let mcap_path = dir.path().join("non-idr.mcap");
    write_episode(
        &mcap_path,
        &[
            camera("cam_left", 1_000_000, &[h264_non_idr(), h264_idr()]),
            camera("cam_right", 1_001_000, &[h264_idr(), h264_non_idr()]),
        ],
        &[
            imu("imu_left", 1_000_000, 2),
            imu("imu_right", 1_001_000, 2),
        ],
    );
    let spec: Spec = toml::from_str(Spec::default_quality_toml()).unwrap();

    let report = validate_one(&mcap_path, &spec, false);

    assert!(!report.ok);
    assert!(
        report
            .issues
            .iter()
            .any(|issue| issue.contains("first video frame is not IDR")),
        "issues: {:?}",
        report.issues
    );
}

#[test]
fn quality_phase_skew_is_warning_under_core_gate() {
    let dir = tempfile::tempdir().unwrap();
    let mcap_path = dir.path().join("skew-warning.mcap");
    write_episode(
        &mcap_path,
        &[
            camera(
                "cam_left",
                1_000_000,
                &[h264_idr(), h264_non_idr(), h264_non_idr()],
            ),
            camera(
                "cam_right",
                1_015_000,
                &[h264_idr(), h264_non_idr(), h264_non_idr()],
            ),
        ],
        &[
            imu("imu_left", 1_000_000, 2),
            imu("imu_right", 1_001_000, 2),
        ],
    );
    let spec: Spec = toml::from_str(Spec::default_quality_toml()).unwrap();

    let report = validate_one(&mcap_path, &spec, false);

    assert!(
        report.ok,
        "warnings should not fail core gate: {:?}",
        report.issues
    );
    let quality = report.quality.expect("quality report");
    assert!(
        quality
            .warnings
            .iter()
            .any(|warning| warning.contains("camera phase skew")),
        "warnings: {:?}",
        quality.warnings
    );
}

#[test]
fn quality_phase_skew_uses_nearest_timestamps_in_common_overlap() {
    let dir = tempfile::tempdir().unwrap();
    let mcap_path = dir.path().join("staggered-start.mcap");
    let frames = vec![h264_idr(); 10];
    write_episode(
        &mcap_path,
        &[
            camera("cam_left", 1_000_000, &frames),
            camera("cam_right", 1_100_000, &frames),
        ],
        &[
            imu("imu_left", 1_000_000, 10),
            imu("imu_right", 1_000_000, 10),
        ],
    );
    let spec: Spec = toml::from_str(Spec::default_quality_toml()).unwrap();

    let report = validate_one(&mcap_path, &spec, false);

    assert!(
        report.ok,
        "staggered starts should not fail core gate: {:?}",
        report.issues
    );
    let mut rendered = Vec::new();
    report::render(
        &mut rendered,
        &[report.clone()],
        &[Format::Text],
        RenderOptions {
            verbose: true,
            color: false,
        },
    )
    .unwrap();
    let rendered = String::from_utf8(rendered).unwrap();
    assert!(rendered.contains("nearest_timestamp_in_overlap"));
    let quality = report.quality.expect("quality report");
    assert!(
        !quality
            .warnings
            .iter()
            .any(|warning| warning.contains("camera phase skew")),
        "warnings: {:?}",
        quality.warnings
    );
    let phase = quality
        .timing
        .camera_phase
        .expect("camera phase should be calculated");
    assert_eq!(phase.method, "nearest_timestamp_in_overlap");
    assert!(phase.min_skew_ms <= phase.median_skew_ms);
    assert!(phase.p95_skew_ms <= phase.max_skew_ms);
    assert!(
        phase.max_skew_ms < 1.0,
        "phase should compare nearest timestamps, got {phase:?}"
    );
    let phase_check = report
        .checks
        .iter()
        .find(|c| c.id == "quality.timing.camera_phase")
        .expect("camera phase check");
    assert!(
        phase_check
            .details
            .iter()
            .any(|d| d.contains("nearest_timestamp_in_overlap")),
        "details: {:?}",
        phase_check.details
    );
}

#[test]
fn evaluator_binary_generates_default_spec_when_spec_is_omitted() {
    let dir = tempfile::tempdir().unwrap();
    let mcap_path = dir.path().join("passing.mcap");
    write_episode(
        &mcap_path,
        &[
            camera("cam_left", 1_000_000, &[h264_idr(), h264_non_idr()]),
            camera("cam_right", 1_001_000, &[h264_idr(), h264_non_idr()]),
        ],
        &[
            imu("imu_left", 1_000_000, 2),
            imu("imu_right", 1_001_000, 2),
        ],
    );

    let bin = std::env::var("CARGO_BIN_EXE_rollio-episode-evaluate")
        .map(std::path::PathBuf::from)
        .unwrap_or_else(|_| {
            let mut path = std::env::current_exe().expect("current test exe path");
            path.pop();
            if path.ends_with("deps") {
                path.pop();
            }
            path.push("rollio-episode-evaluate");
            path
        });
    let output = Command::new(bin)
        .arg(&mcap_path)
        .output()
        .expect("runs evaluator");

    assert!(
        output.status.success(),
        "stdout:\n{}\nstderr:\n{}",
        String::from_utf8_lossy(&output.stdout),
        String::from_utf8_lossy(&output.stderr)
    );
    let stderr = String::from_utf8_lossy(&output.stderr);
    assert!(stderr.contains("/tmp/rollio-episode-evaluate-"));
}

#[test]
fn quality_survives_non_monotonic_timestamps() {
    let dir = tempfile::tempdir().unwrap();
    let mcap_path = dir.path().join("non-monotonic.mcap");
    write_episode_with_camera_timestamps(
        &mcap_path,
        &[
            (
                "cam_left",
                vec![
                    (1_000_000, h264_idr()),
                    (1_033_333, h264_non_idr()),
                    (1_000_000, h264_non_idr()),
                ],
            ),
            (
                "cam_right",
                vec![(1_001_000, h264_idr()), (1_034_333, h264_non_idr())],
            ),
        ],
        &[
            imu("imu_left", 1_000_000, 2),
            imu("imu_right", 1_001_000, 2),
        ],
    );
    let spec: Spec = toml::from_str(Spec::default_quality_toml()).unwrap();

    let report = validate_one(&mcap_path, &spec, false);

    assert!(
        report.quality.is_some(),
        "quality report should be produced without panicking"
    );
    assert!(
        report
            .checks
            .iter()
            .find(|check| check.id.contains("monotonic"))
            .is_some_and(|check| {
                check
                    .details
                    .iter()
                    .any(|detail| detail.contains("message #"))
            }),
        "checks: {:?}",
        report.checks
    );
}

#[test]
fn spec_template_loads_and_includes_quality_sections() {
    let spec: Spec = toml::from_str(Spec::template_toml()).expect("template TOML parses");
    assert_eq!(spec.name.as_deref(), Some("example-station"));
    let quality = spec.quality.expect("quality section is present");
    assert!(quality.enabled);
    assert_eq!(quality.counts.camera_delta, 0);
}

#[test]
fn legacy_flat_quality_keys_still_parse() {
    let text = r#"
[quality]
enabled = true
gate = "core"
required_episode_metadata = ["episode_index"]
required_metadata_records = ["camera_info"]
first_video_must_be_idr = false
camera_count_delta = 2
imu_count_delta = 3
"#;
    let spec: Spec = toml::from_str(text).unwrap();
    let quality = spec.quality.unwrap();
    assert_eq!(quality.metadata.required_episode, ["episode_index"]);
    assert_eq!(quality.metadata.required_records, ["camera_info"]);
    assert!(!quality.video.first_frame_must_be_idr);
    assert_eq!(quality.counts.camera_delta, 2);
    assert_eq!(quality.counts.imu_delta, 3);
}

#[test]
fn colored_report_lists_checks() {
    let dir = tempfile::tempdir().unwrap();
    let mcap_path = dir.path().join("passing.mcap");
    write_episode(
        &mcap_path,
        &[
            camera("cam_left", 1_000_000, &[h264_idr(), h264_non_idr()]),
            camera("cam_right", 1_001_000, &[h264_idr(), h264_non_idr()]),
        ],
        &[
            imu("imu_left", 1_000_000, 2),
            imu("imu_right", 1_001_000, 2),
        ],
    );
    let spec: Spec = toml::from_str(Spec::default_quality_toml()).unwrap();
    let report = validate_one(&mcap_path, &spec, false);

    let mut rendered = Vec::new();
    report::render(
        &mut rendered,
        &[report],
        &[Format::Text],
        RenderOptions {
            verbose: true,
            color: false,
        },
    )
    .unwrap();
    let rendered = String::from_utf8(rendered).unwrap();
    assert!(rendered.contains("PASS"));
    assert!(rendered.contains("episode metadata keys"));
    assert!(rendered.contains("Episode metadata record must contain every required key"));
}

#[test]
fn timestamp_gap_stats_include_directional_p95() {
    let dir = tempfile::tempdir().unwrap();
    let mcap_path = dir.path().join("gap-stats.mcap");
    write_episode_with_camera_timestamps(
        &mcap_path,
        &[(
            "cam_left",
            vec![
                (1_000_000, h264_idr()),
                (1_033_333, h264_non_idr()),
                (1_066_666, h264_non_idr()),
                (1_200_000, h264_non_idr()),
            ],
        )],
        &[],
    );
    let spec: Spec = toml::from_str(Spec::default_quality_toml()).unwrap();
    let report = validate_one(&mcap_path, &spec, false);
    let quality = report.quality.expect("quality report");
    let period = quality
        .timing
        .channel_periods
        .iter()
        .find(|period| period.channel.contains("cam_left"))
        .expect("camera period stats");
    assert_eq!(period.interval_count, 3);
    assert!(period.p5_ms > 0.0);
    assert!(period.p95_ms >= period.median_ms);
    assert!(period.forward.is_some());
    assert!(period.forward.as_ref().unwrap().p95_ms > 0.0);

    let gap_check = report
        .checks
        .iter()
        .find(|check| check.id.contains("gaps"))
        .expect("gap check");
    assert!(
        gap_check
            .details
            .iter()
            .any(|line| line.contains("forward")),
        "details: {:?}",
        gap_check.details
    );
}

struct CameraInput {
    frame_id: &'static str,
    start_us: u64,
    frames: Vec<Vec<u8>>,
}

struct ImuInput {
    frame_id: &'static str,
    start_us: u64,
    count: usize,
}

fn camera(frame_id: &'static str, start_us: u64, frames: &[Vec<u8>]) -> CameraInput {
    CameraInput {
        frame_id,
        start_us,
        frames: frames.to_vec(),
    }
}

fn imu(frame_id: &'static str, start_us: u64, count: usize) -> ImuInput {
    ImuInput {
        frame_id,
        start_us,
        count,
    }
}

fn write_episode(path: &Path, cameras: &[CameraInput], imus: &[ImuInput]) {
    let file = File::create(path).unwrap();
    let mut writer = mcap::Writer::new(BufWriter::new(file)).unwrap();
    let video_schema = writer
        .add_schema("foxglove.CompressedVideo", "flatbuffer", &[])
        .unwrap();
    let imu_schema = writer
        .add_schema("discover.Imu", "flatbuffer", &[])
        .unwrap();

    let mut entries = BTreeMap::new();
    entries.insert("episode_index".to_string(), "0".to_string());
    entries.insert("start_time_us".to_string(), "1000000".to_string());
    entries.insert("stop_time_us".to_string(), "1100000".to_string());
    entries.insert(
        "config_toml".to_string(),
        "project_name = \"test\"".to_string(),
    );
    writer
        .write_metadata(&Metadata {
            name: "episode".to_string(),
            metadata: entries,
        })
        .unwrap();

    let mut camera_info = BTreeMap::new();
    for camera in cameras {
        camera_info.insert(
            camera.frame_id.to_string(),
            serde_json::json!({
                "width": 640,
                "height": 480,
                "distortion_model": "plumb_bob",
                "d": [0.0],
                "k": [1.0, 0.0, 0.0, 0.0, 1.0, 0.0, 0.0, 0.0, 1.0]
            })
            .to_string(),
        );
    }
    writer
        .write_metadata(&Metadata {
            name: "camera_info".to_string(),
            metadata: camera_info,
        })
        .unwrap();

    let mut tf_static = BTreeMap::new();
    for camera in cameras {
        tf_static.insert(
            camera.frame_id.to_string(),
            serde_json::json!({
                "parent_frame_id": "base",
                "child_frame_id": camera.frame_id,
                "translation": [0.0, 0.0, 0.0],
                "rotation": [0.0, 0.0, 0.0, 1.0]
            })
            .to_string(),
        );
    }
    writer
        .write_metadata(&Metadata {
            name: "tf_static".to_string(),
            metadata: tf_static,
        })
        .unwrap();

    for camera in cameras {
        let channel_id = writer
            .add_channel(
                video_schema,
                &format!("/camera/{}/video", camera.frame_id),
                "flatbuffer",
                &BTreeMap::new(),
            )
            .unwrap();
        for (index, frame) in camera.frames.iter().enumerate() {
            let ts_us = camera.start_us + index as u64 * 33_333;
            let data = encode::encode_compressed_video(ts_us, camera.frame_id, "h264", frame);
            writer
                .write_to_known_channel(
                    &MessageHeader {
                        channel_id,
                        sequence: index as u32 + 1,
                        log_time: ts_us * 1_000,
                        publish_time: ts_us * 1_000,
                    },
                    &data,
                )
                .unwrap();
        }
    }

    for imu in imus {
        let channel_id = writer
            .add_channel(
                imu_schema,
                &format!("/observation/{}/imu/imu_accel_gyro", imu.frame_id),
                "flatbuffer",
                &BTreeMap::new(),
            )
            .unwrap();
        for index in 0..imu.count {
            let ts_us = imu.start_us + index as u64 * 10_000;
            let data = encode::encode_imu(ts_us, imu.frame_id, [0.0, 0.0, 0.0], [0.0, 0.0, 9.8]);
            writer
                .write_to_known_channel(
                    &MessageHeader {
                        channel_id,
                        sequence: index as u32 + 1,
                        log_time: ts_us * 1_000,
                        publish_time: ts_us * 1_000,
                    },
                    &data,
                )
                .unwrap();
        }
    }

    writer.finish().unwrap();
}

fn write_episode_with_camera_timestamps(
    path: &Path,
    cameras: &[(&str, Vec<(u64, Vec<u8>)>)],
    imus: &[ImuInput],
) {
    let file = File::create(path).unwrap();
    let mut writer = mcap::Writer::new(BufWriter::new(file)).unwrap();
    let video_schema = writer
        .add_schema("foxglove.CompressedVideo", "flatbuffer", &[])
        .unwrap();
    let imu_schema = writer
        .add_schema("discover.Imu", "flatbuffer", &[])
        .unwrap();

    let mut entries = BTreeMap::new();
    entries.insert("episode_index".to_string(), "0".to_string());
    entries.insert("start_time_us".to_string(), "1000000".to_string());
    entries.insert("stop_time_us".to_string(), "1100000".to_string());
    entries.insert(
        "config_toml".to_string(),
        "project_name = \"test\"".to_string(),
    );
    writer
        .write_metadata(&Metadata {
            name: "episode".to_string(),
            metadata: entries,
        })
        .unwrap();

    let mut camera_info = BTreeMap::new();
    for (frame_id, _) in cameras {
        camera_info.insert(
            (*frame_id).to_string(),
            serde_json::json!({
                "width": 640,
                "height": 480,
                "distortion_model": "plumb_bob",
                "d": [0.0],
                "k": [1.0, 0.0, 0.0, 0.0, 1.0, 0.0, 0.0, 0.0, 1.0]
            })
            .to_string(),
        );
    }
    writer
        .write_metadata(&Metadata {
            name: "camera_info".to_string(),
            metadata: camera_info,
        })
        .unwrap();

    let mut tf_static = BTreeMap::new();
    for (frame_id, _) in cameras {
        tf_static.insert(
            (*frame_id).to_string(),
            serde_json::json!({
                "parent_frame_id": "base",
                "child_frame_id": frame_id,
                "translation": [0.0, 0.0, 0.0],
                "rotation": [0.0, 0.0, 0.0, 1.0]
            })
            .to_string(),
        );
    }
    writer
        .write_metadata(&Metadata {
            name: "tf_static".to_string(),
            metadata: tf_static,
        })
        .unwrap();

    for (frame_id, frames) in cameras {
        let channel_id = writer
            .add_channel(
                video_schema,
                &format!("/camera/{frame_id}/video"),
                "flatbuffer",
                &BTreeMap::new(),
            )
            .unwrap();
        for (index, (ts_us, frame)) in frames.iter().enumerate() {
            let log_time_ns = ts_us * 1_000;
            let data = encode::encode_compressed_video(*ts_us, frame_id, "h264", frame);
            writer
                .write_to_known_channel(
                    &MessageHeader {
                        channel_id,
                        sequence: index as u32 + 1,
                        log_time: log_time_ns,
                        publish_time: log_time_ns,
                    },
                    &data,
                )
                .unwrap();
        }
    }

    for imu in imus {
        let channel_id = writer
            .add_channel(
                imu_schema,
                &format!("/observation/{}/imu/imu_accel_gyro", imu.frame_id),
                "flatbuffer",
                &BTreeMap::new(),
            )
            .unwrap();
        for index in 0..imu.count {
            let ts_us = imu.start_us + index as u64 * 10_000;
            let data = encode::encode_imu(ts_us, imu.frame_id, [0.0, 0.0, 0.0], [0.0, 0.0, 9.8]);
            writer
                .write_to_known_channel(
                    &MessageHeader {
                        channel_id,
                        sequence: index as u32 + 1,
                        log_time: ts_us * 1_000,
                        publish_time: ts_us * 1_000,
                    },
                    &data,
                )
                .unwrap();
        }
    }

    writer.finish().unwrap();
}

#[test]
fn h264_frame_type_analysis_emits_info_checks() {
    let frames: Vec<Vec<u8>> = std::iter::once(h264_idr())
        .chain(std::iter::repeat_n(h264_non_idr(), 29))
        .chain(std::iter::once(h264_idr()))
        .chain(std::iter::repeat_n(h264_non_idr(), 29))
        .collect();

    let dir = tempfile::tempdir().unwrap();
    let mcap_path = dir.path().join("h264-gop.mcap");
    write_episode(
        &mcap_path,
        &[camera("cam_left", 1_000_000, &frames)],
        &[imu("imu_left", 1_000_000, 60)],
    );
    let spec: Spec = toml::from_str(Spec::default_quality_toml()).unwrap();

    let report = validate_one(&mcap_path, &spec, false);
    let info_checks: Vec<_> = report
        .checks
        .iter()
        .filter(|check| matches!(check.status, CheckStatus::Info))
        .collect();
    assert_eq!(info_checks.len(), 1, "checks: {:?}", report.checks);
    assert!(info_checks[0].name.contains("H.264 frame types"));

    let quality = report.quality.as_ref().expect("quality report");
    let video = quality
        .videos
        .iter()
        .find(|v| v.channel.contains("cam_left"));
    let analysis = video
        .and_then(|v| v.h264_frame_analysis.as_ref())
        .expect("h264 analysis");
    assert_eq!(analysis.pattern, "IPPP");
    assert_eq!(analysis.gop_size, Some(30));
    assert_eq!(analysis.idr_interval_gaps, 1);

    let mut rendered_verbose = Vec::new();
    report::render(
        &mut rendered_verbose,
        &[report.clone()],
        &[Format::Text],
        RenderOptions {
            verbose: true,
            color: false,
        },
    )
    .unwrap();
    let rendered_verbose = String::from_utf8(rendered_verbose).unwrap();
    assert!(rendered_verbose.contains("INFO  H.264 frame types"));
    assert!(rendered_verbose.contains("IPPP"));
    assert!(rendered_verbose.contains("All/IDR/I/P/Unknown: 60/2/0/58/0"));
    assert!(rendered_verbose.contains("IDR spacing: min=30, median=30, max=30"));
    assert!(rendered_verbose.contains("IDR intervals: 1"));

    let mut rendered = Vec::new();
    report::render(
        &mut rendered,
        &[report],
        &[Format::Text],
        RenderOptions {
            verbose: false,
            color: false,
        },
    )
    .unwrap();
    let rendered = String::from_utf8(rendered).unwrap();
    assert!(rendered.contains("IPPP; All/IDR/I/P/Unknown: 60/2/0/58/0"));
    assert!(rendered.contains("IDR spacing: min=30, median=30, max=30"));
    assert!(rendered.contains("IDR intervals: 1"));
}

fn h264_idr() -> Vec<u8> {
    vec![0x00, 0x00, 0x00, 0x01, 0x65, 0x88, 0x84]
}

fn h264_non_idr() -> Vec<u8> {
    vec![0x00, 0x00, 0x00, 0x01, 0x41, 0x9a, 0x22]
}
