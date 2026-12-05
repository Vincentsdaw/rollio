//! One causal sampling plan for robot rows and all training videos.
use crate::{
    aligned_video::{self, SourceFrame},
    dataset::{self, EpisodeAssemblyInput, ObservationSample},
    lerobot,
};
use rollio_types::config::{AssemblerRuntimeConfigV2, EncoderCodec};
use serde::{Deserialize, Serialize};
use serde_json::json;
use std::{
    collections::BTreeMap,
    error::Error,
    fs,
    path::{Path, PathBuf},
};

type Result<T> = std::result::Result<T, Box<dyn Error>>;

#[derive(Debug, Clone, Serialize, Deserialize)]
pub(crate) struct CameraSource {
    pub path: PathBuf,
    pub frames: Vec<SourceFrame>,
}

#[derive(Debug, Serialize)]
struct Selection {
    source_indices: Vec<usize>,
    source_timestamps_us: Vec<u64>,
    age_us: Vec<u64>,
    max_age_us: u64,
    repeated_rows: usize,
}

fn select(times: &[u64], source: &[u64], limit_ms: Option<u64>, name: &str) -> Result<Selection> {
    if source.is_empty() || source.windows(2).any(|w| w[0] > w[1]) {
        return Err(format!("{name}: missing samples or timestamps out of order").into());
    }
    let mut indices = Vec::with_capacity(times.len());
    let mut ages = Vec::with_capacity(times.len());
    let mut cursor = 0;
    for (row, &time) in times.iter().enumerate() {
        while cursor < source.len() && source[cursor] <= time {
            cursor += 1;
        }
        let index = cursor
            .checked_sub(1)
            .ok_or_else(|| format!("{name}: no causal sample at row {row}"))?;
        let age = time - source[index];
        if limit_ms.is_some_and(|limit| age > limit.saturating_mul(1000)) {
            return Err(
                format!("{name}: row {row} sample age {age} us exceeds {limit_ms:?} ms").into(),
            );
        }
        indices.push(index);
        ages.push(age);
    }
    Ok(Selection {
        source_timestamps_us: indices.iter().map(|&i| source[i]).collect(),
        max_age_us: ages.iter().copied().max().unwrap_or(0),
        repeated_rows: indices.windows(2).filter(|w| w[0] == w[1]).count(),
        source_indices: indices,
        age_us: ages,
    })
}

pub(crate) fn raw_dir(
    root: &Path,
    config: &AssemblerRuntimeConfigV2,
    episode: &EpisodeAssemblyInput,
) -> PathBuf {
    root.join(format!(
        "raw/chunk-{:03}/episode_{:06}",
        episode.episode_index / config.chunk_size,
        episode.episode_index
    ))
}

/// Preserve source videos and capture/PTS mapping before any lossy resampling.
pub(crate) fn preserve_sources(
    root: &Path,
    config: &AssemblerRuntimeConfigV2,
    episode: &EpisodeAssemblyInput,
) -> Result<BTreeMap<String, CameraSource>> {
    let raw = raw_dir(root, config, episode);
    fs::create_dir_all(raw.join("videos"))?;
    let mut sources = BTreeMap::new();
    for camera in &config.cameras {
        let relative = lerobot::staged_video_relative_path(
            episode.episode_index,
            config.chunk_size,
            &camera.channel_id,
            camera.container().extension(),
        );
        let target = raw.join("videos").join(format!(
            "{}.{}",
            dataset::sanitize_component(&camera.channel_id),
            camera.container().extension()
        ));
        fs::rename(root.join(relative), &target)?;
        let stream = &episode.camera_streams[&camera.channel_id];
        let mut packets = stream.packets.iter().collect::<Vec<_>>();
        packets.sort_by_key(|p| p.header.pts_us);
        let pts = aligned_video::timestamps(&target)?;
        if pts.len() != packets.len() {
            return Err(
                format!(
                    "{}: decoded frame/packet count mismatch: decoded={}, packets={}, first_decoded_pts_us={:?}, last_decoded_pts_us={:?}, first_packet_pts={:?}, last_packet_pts={:?}",
                    camera.channel_id, pts.len(), packets.len(), pts.first(), pts.last(),
                    packets.first().map(|p| p.header.pts_us), packets.last().map(|p| p.header.pts_us)
                ).into(),
            );
        }
        let mut frames = Vec::new();
        let mut container_offset_us = 0;
        for (frame_index, (pts_us, packet)) in pts.into_iter().zip(packets).enumerate() {
            let header = packet.header;
            let packet_us = (header.pts_us as f64 * header.time_base_num as f64
                / header.time_base_den as f64
                * 1e6)
                .round() as i64;
            // Older MP4 muxers round the initial edit to milliseconds. Accept
            // that fixed offset only when all frame timings still agree.
            if frame_index == 0
                && target.extension().is_some_and(|ext| ext == "mp4")
                && pts_us == packet_us.div_euclid(1000) * 1000
            {
                container_offset_us = pts_us - packet_us;
            }
            if pts_us.abs_diff(packet_us + container_offset_us) > 100 {
                return Err(format!(
                    "{}: decoded PTS does not match source packet at frame {frame_index}: decoded={pts_us} us, packet={packet_us} us, delta={} us (limit=100 us)",
                    camera.channel_id, pts_us as i128 - packet_us as i128
                )
                .into());
            }
            frames.push(SourceFrame {
                pts_us,
                packet_pts_us: Some(packet_us),
                timestamp_us: header.source_timestamp_us,
                source_frame_index: Some(header.source_frame_index),
            });
        }
        sources.insert(
            camera.channel_id.clone(),
            CameraSource {
                path: target.strip_prefix(&raw)?.to_owned(),
                frames,
            },
        );
    }
    fs::write(
        raw.join("camera_sources.json"),
        serde_json::to_vec_pretty(&sources)?,
    )?;
    Ok(sources)
}

fn validate_values(
    samples: &[ObservationSample],
    selection: &Selection,
    width: u32,
    key: &str,
) -> Result<()> {
    for &i in &selection.source_indices {
        if samples[i].values.len() != width as usize
            || samples[i]
                .values
                .iter()
                .any(|x| !x.is_finite() || !(*x as f32).is_finite())
        {
            return Err(
                format!("{key}: wrong dimension or nonfinite values at source sample {i}").into(),
            );
        }
    }
    Ok(())
}

pub(crate) fn export(
    root: &Path,
    config: &AssemblerRuntimeConfigV2,
    episode: &EpisodeAssemblyInput,
    sources: &BTreeMap<String, CameraSource>,
) -> Result<()> {
    config.validate()?;
    let options = config
        .lerobot
        .as_ref()
        .ok_or("missing aligned export configuration")?;
    let mut start = episode.start_time_us;
    let mut end = episode.stop_time_us;
    // Establish the common valid beginning. Never borrow a future first sample.
    for observation in &config.observations {
        let key = dataset::observation_key(&observation.channel_id, observation.state_kind);
        let samples = episode
            .observation_samples
            .get(&key)
            .ok_or_else(|| format!("missing observation {key}"))?;
        start = start.max(
            samples
                .first()
                .ok_or_else(|| format!("empty observation {key}"))?
                .timestamp_us,
        );
    }
    for action in config.actions.iter().filter(|a| a.training) {
        let key = dataset::action_key(&action.channel_id, action.record_name());
        let samples = episode
            .action_samples
            .get(&key)
            .ok_or_else(|| format!("missing training action {key}"))?;
        start = start.max(
            samples
                .first()
                .ok_or_else(|| format!("empty training action {key}"))?
                .timestamp_us,
        );
    }
    for camera in &config.cameras {
        let source = sources
            .get(&camera.channel_id)
            .ok_or("missing camera source")?;
        if source.frames.is_empty()
            || source
                .frames
                .windows(2)
                .any(|w| w[0].timestamp_us >= w[1].timestamp_us)
        {
            return Err(format!(
                "{}: source camera timestamps must strictly increase",
                camera.channel_id
            )
            .into());
        }
        let first = source.frames[0].timestamp_us;
        let last = source.frames.last().unwrap().timestamp_us;
        let limit = options.camera_max_age_ms.saturating_mul(1000);
        if first.saturating_sub(episode.start_time_us) > limit
            || episode.stop_time_us.saturating_sub(last) > limit
        {
            return Err(format!(
                "{}: missing camera coverage at recording boundary exceeds {} ms",
                camera.channel_id, options.camera_max_age_ms
            )
            .into());
        }
        start = start.max(first);
        end = end.min(last);
    }
    if end <= start {
        return Err("no common time interval across recorded streams".into());
    }
    let count = (((end - start) as f64 * config.fps as f64 / 1e6).floor() as usize) + 1;
    // Camera payloads can be large; only robot samples are needed by row/stat writers.
    let mut aligned = EpisodeAssemblyInput {
        episode_index: episode.episode_index,
        start_time_us: episode.start_time_us,
        stop_time_us: episode.stop_time_us,
        observation_samples: episode.observation_samples.clone(),
        action_samples: episode.action_samples.clone(),
        extra_params: episode.extra_params.clone(),
        camera_streams: BTreeMap::new(),
    };
    aligned.start_time_us = start;
    aligned.stop_time_us = start + (count as f64 * 1e6 / config.fps as f64).round() as u64;
    let times = lerobot::canonical_frame_timestamps(
        aligned.start_time_us,
        aligned.stop_time_us,
        config.fps,
    );
    if times.len() != count || times.last().is_some_and(|t| *t > end) {
        return Err("invalid common sampling grid".into());
    }
    let mut observations = BTreeMap::new();
    for observation in &config.observations {
        let key = dataset::observation_key(&observation.channel_id, observation.state_kind);
        let samples = &episode.observation_samples[&key];
        let selected = select(
            &times,
            &samples.iter().map(|s| s.timestamp_us).collect::<Vec<_>>(),
            Some(options.state_max_age_ms),
            &key,
        )?;
        validate_values(samples, &selected, observation.value_len, &key)?;
        observations.insert(key, selected);
    }
    let mut actions = BTreeMap::new();
    for action in config.actions.iter().filter(|a| a.training) {
        let key = dataset::action_key(&action.channel_id, action.record_name());
        let samples = &episode.action_samples[&key];
        let selected = select(
            &times,
            &samples.iter().map(|s| s.timestamp_us).collect::<Vec<_>>(),
            action.max_age_ms,
            &format!("invalid training action {key}"),
        )?;
        validate_values(samples, &selected, action.value_len, &key)?;
        actions.insert(key, selected);
    }
    let mut cameras = BTreeMap::new();
    for camera in &config.cameras {
        let source = &sources[&camera.channel_id];
        cameras.insert(
            camera.channel_id.clone(),
            select(
                &times,
                &source
                    .frames
                    .iter()
                    .map(|f| f.timestamp_us)
                    .collect::<Vec<_>>(),
                Some(options.camera_max_age_ms),
                &camera.channel_id,
            )?,
        );
    }
    let report = json!({
        "version": 1, "controller_episode_index": episode.episode_index,
        "controller_start_us": episode.start_time_us, "controller_stop_us": episode.stop_time_us,
        "training_start_us": start, "training_last_sample_us": times.last(),
        "trimmed_start_us": start - episode.start_time_us,
        "trimmed_end_us": episode.stop_time_us.saturating_sub(*times.last().unwrap()),
        "fps": config.fps, "row_count": count, "target_timestamps_us": times,
        "selection": "latest_at_or_before_target", "exposure_synchronization_verified": false,
        "camera_max_age_ms": options.camera_max_age_ms, "state_max_age_ms": options.state_max_age_ms,
        "observations": observations, "actions": actions, "cameras": cameras,
    });
    let raw = raw_dir(root, config, episode);
    fs::create_dir_all(&raw)?;
    fs::write(
        raw.join("alignment.json"),
        serde_json::to_vec_pretty(&report)?,
    )?;
    // Training videos have a common fps and codec, independently of source encoding.
    let mut training_config = config.clone();
    for camera in &mut training_config.cameras {
        camera.codec = EncoderCodec::H264;
        camera.pixel_format = rollio_types::messages::PixelFormat::Rgb24;
        camera.fps = config.fps;
    }
    for camera in &training_config.cameras {
        let source = &sources[&camera.channel_id];
        let target = root.join(lerobot::staged_video_relative_path(
            episode.episode_index,
            config.chunk_size,
            &camera.channel_id,
            "mp4",
        ));
        aligned_video::write(
            &raw.join(&source.path),
            &target,
            &source.frames,
            &cameras[&camera.channel_id].source_indices,
            config.fps,
            camera.width,
            camera.height,
        )?;
    }
    let parquet = lerobot::staged_parquet_path(root, episode.episode_index, config.chunk_size);
    let rows = lerobot::write_episode_parquet(&parquet, &training_config, &aligned)?;
    if rows != count {
        return Err("training rows differ from alignment plan".into());
    }
    // Keep controller anchors truthful; the training origin is separate metadata.
    let mut metadata_episode = aligned.clone();
    metadata_episode.start_time_us = episode.start_time_us;
    metadata_episode.stop_time_us = episode.stop_time_us;
    metadata_episode
        .extra_params
        .insert("training_start_us".into(), json!(start));
    metadata_episode
        .extra_params
        .insert("training_last_sample_us".into(), json!(times.last()));
    metadata_episode
        .extra_params
        .insert("alignment_version".into(), json!(1));
    lerobot::write_stage_metadata(root, &training_config, &metadata_episode, rows)?;
    crate::stats::write(root, &training_config, &aligned)?;
    Ok(())
}

#[cfg(test)]
mod tests {
    use super::*;
    #[test]
    fn causal_selection_rejects_future_stale_and_regressing_samples() {
        let s = select(&[20, 30, 40], &[10, 25, 50], Some(1), "camera").unwrap();
        assert_eq!(s.source_indices, vec![0, 1, 1]);
        assert_eq!(s.age_us, vec![10, 5, 15]);
        assert_eq!(s.repeated_rows, 1);
        assert!(select(&[0], &[1], None, "camera").is_err());
        assert!(select(&[100_001], &[0], Some(100), "camera").is_err());
        assert!(select(&[10], &[5, 4], None, "camera").is_err());
    }
    #[test]
    fn dual_arm_three_camera_export_uses_one_grid_and_preserves_sources() {
        let text = include_str!("../../config/xrobot-piper-dual.toml");
        let project: rollio_types::config::ProjectConfig = text.parse().unwrap();
        let mut config = project.assembler_runtime_config_v2(text.into());
        let dir = std::env::temp_dir().join(format!(
            "rollio-aligned-test-{}-{}",
            std::process::id(),
            std::time::SystemTime::now()
                .duration_since(std::time::UNIX_EPOCH)
                .unwrap()
                .as_nanos()
        ));
        config.staging_dir = dir.to_string_lossy().into_owned();
        let mut episode = EpisodeAssemblyInput {
            episode_index: 0,
            start_time_us: 1_000_000,
            stop_time_us: 1_180_000,
            observation_samples: BTreeMap::new(),
            action_samples: BTreeMap::new(),
            camera_streams: BTreeMap::new(),
            extra_params: BTreeMap::new(),
        };
        for (i, observation) in config.observations.iter().enumerate() {
            let key = dataset::observation_key(&observation.channel_id, observation.state_kind);
            episode.observation_samples.insert(
                key,
                (0..40)
                    .map(|j| ObservationSample {
                        timestamp_us: 1_000_000 + j * 5000,
                        values: vec![i as f64; observation.value_len as usize],
                    })
                    .collect(),
            );
        }
        for (i, action) in config.actions.iter().enumerate() {
            episode.action_samples.insert(
                dataset::action_key(&action.channel_id, action.record_name()),
                (0..40)
                    .map(|j| ObservationSample {
                        timestamp_us: 1_000_000 + j * 5000,
                        values: vec![i as f64; action.value_len as usize],
                    })
                    .collect(),
            );
        }
        for (i, camera) in config.cameras.iter_mut().enumerate() {
            camera.width = 64;
            camera.height = 48;
            let mut stream = crate::muxer::ffmpeg_video::tests::build_annex_b_h264_stream()
                .unwrap()
                .unwrap();
            stream.seen_keyframe = true;
            for packet in &mut stream.packets {
                packet.header.duration_us = 0;
                let shift = [14_731, 19_217, 34_589][i];
                packet.header.pts_us += shift;
                packet.header.dts_us += shift;
                packet.header.source_timestamp_us = 1_000_000 + packet.header.pts_us as u64;
            }
            episode
                .camera_streams
                .insert(camera.channel_id.clone(), stream);
        }
        let staged = dataset::stage_episode(&config, &episode).unwrap();
        let raw = raw_dir(&staged.staging_dir, &config, &episode);
        let report: serde_json::Value =
            serde_json::from_slice(&fs::read(raw.join("alignment.json")).unwrap()).unwrap();
        assert_eq!(report["training_start_us"], 1_034_589);
        assert_eq!(report["row_count"], 3);
        let info: serde_json::Value =
            serde_json::from_slice(&fs::read(staged.staging_dir.join("meta/info.json")).unwrap())
                .unwrap();
        assert_eq!(info["features"]["observation.state"]["shape"], json!([14]));
        assert_eq!(info["features"]["action"]["shape"], json!([16]));
        let reader = parquet::arrow::arrow_reader::ParquetRecordBatchReaderBuilder::try_new(
            fs::File::open(lerobot::staged_parquet_path(&staged.staging_dir, 0, 1000)).unwrap(),
        )
        .unwrap()
        .build()
        .unwrap();
        let batch = reader.into_iter().next().unwrap().unwrap();
        let state = batch
            .column_by_name("observation.state")
            .unwrap()
            .as_any()
            .downcast_ref::<arrow_array::ListArray>()
            .unwrap();
        let row = state.value(0);
        let row = row
            .as_any()
            .downcast_ref::<arrow_array::Float32Array>()
            .unwrap();
        let expected = config
            .lerobot
            .as_ref()
            .unwrap()
            .state_fields
            .iter()
            .flat_map(|key| {
                episode.observation_samples[key][0]
                    .values
                    .iter()
                    .map(|&x| x as f32)
            })
            .collect::<Vec<_>>();
        assert_eq!(row.values().as_ref(), expected);
        let stats: serde_json::Value = serde_json::from_slice(
            &fs::read(staged.staging_dir.join("meta/episodes_stats.jsonl")).unwrap(),
        )
        .unwrap();
        assert_eq!(stats["stats"]["observation.state"]["count"], json!([3]));
        for camera in &config.cameras {
            assert!(raw
                .join("videos")
                .join(format!(
                    "{}.mp4",
                    dataset::sanitize_component(&camera.channel_id)
                ))
                .is_file());
            let video = staged.staging_dir.join(lerobot::staged_video_relative_path(
                0,
                1000,
                &camera.channel_id,
                "mp4",
            ));
            assert_eq!(
                aligned_video::timestamps(&video).unwrap(),
                vec![0, 33_333, 66_667]
            );
        }
        let mut missing_tail = episode.clone();
        missing_tail.episode_index = 2;
        missing_tail.stop_time_us += 1_000_000;
        assert!(dataset::stage_episode(&config, &missing_tail)
            .unwrap_err()
            .to_string()
            .contains("missing camera coverage"));
        // The PiPER driver republishes the last Home target during the hold.
        // Aligned export must keep that tail while samples remain fresh.
        let mut held = episode.clone();
        held.episode_index = 3;
        for action in config.actions.iter().filter(|action| action.training) {
            let samples = held.action_samples
                .get_mut(&dataset::action_key(
                    &action.channel_id,
                    action.record_name(),
                ))
                .unwrap();
            samples.truncate(1);
            let mut home_hold = samples[0].clone();
            home_hold.timestamp_us += 50_000;
            samples.push(home_hold);
        }
        dataset::stage_episode(&config, &held).unwrap();
        // Stale middle-of-episode feedback must fail, with original data retained.
        let mut invalid = episode.clone();
        invalid.episode_index = 1;
        for samples in invalid.observation_samples.values_mut() {
            samples.truncate(1);
        }
        config.lerobot.as_mut().unwrap().state_max_age_ms = 10;
        let error = dataset::stage_episode(&config, &invalid)
            .unwrap_err()
            .to_string();
        assert!(error.contains("sample age"));
        assert!(dir.join("recovery").is_dir());
        fs::remove_dir_all(dir).unwrap();
    }

    /// Exercise the production exporter on an external, read-only recorded fixture.
    #[test]
    #[ignore = "requires ROLLIO_ALIGNMENT_FIXTURE and ROLLIO_ALIGNMENT_OUTPUT"]
    fn replay_recorded_episode() {
        #[derive(Deserialize)]
        struct Fixture {
            project_text: String,
            episode_index: u32,
            start_time_us: u64,
            stop_time_us: u64,
            observations: BTreeMap<String, Vec<ObservationSample>>,
            actions: BTreeMap<String, Vec<ObservationSample>>,
            cameras: BTreeMap<String, CameraSource>,
        }
        let fixture: Fixture = serde_json::from_slice(
            &fs::read(std::env::var("ROLLIO_ALIGNMENT_FIXTURE").unwrap()).unwrap(),
        )
        .unwrap();
        let root = PathBuf::from(std::env::var("ROLLIO_ALIGNMENT_OUTPUT").unwrap());
        assert!(!root.exists(), "fixture output must be a new directory");
        fs::create_dir_all(&root).unwrap();
        let project: rollio_types::config::ProjectConfig = fixture.project_text.parse().unwrap();
        let config = project.assembler_runtime_config_v2(fixture.project_text);
        let episode = EpisodeAssemblyInput {
            episode_index: fixture.episode_index,
            start_time_us: fixture.start_time_us,
            stop_time_us: fixture.stop_time_us,
            observation_samples: fixture.observations,
            action_samples: fixture.actions,
            extra_params: BTreeMap::new(),
            camera_streams: BTreeMap::new(),
        };
        crate::raw::write_episode_raw_dump(&root, &config, &episode).unwrap();
        let raw = raw_dir(&root, &config, &episode);
        fs::create_dir_all(raw.join("videos")).unwrap();
        let mut sources = fixture.cameras;
        for (name, camera) in &mut sources {
            let relative =
                PathBuf::from(format!("videos/{}.mp4", dataset::sanitize_component(name)));
            fs::copy(&camera.path, raw.join(&relative)).unwrap();
            camera.path = relative;
        }
        fs::write(
            raw.join("camera_sources.json"),
            serde_json::to_vec_pretty(&sources).unwrap(),
        )
        .unwrap();
        export(&root, &config, &episode, &sources).unwrap();
    }
}
