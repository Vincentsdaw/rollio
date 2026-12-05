use clap::Args;
use iceoryx2::prelude::*;
use rollio_bus::{
    CONTROL_EVENTS_MAX_NODES, CONTROL_EVENTS_MAX_PUBLISHERS, CONTROL_EVENTS_MAX_SUBSCRIBERS,
    CONTROL_EVENTS_SERVICE, EPISODE_LIFECYCLE_MAX_NODES, EPISODE_LIFECYCLE_MAX_PUBLISHERS,
    EPISODE_LIFECYCLE_MAX_SUBSCRIBERS, EPISODE_READY_SERVICE, EPISODE_STORED_SERVICE,
};
use rollio_types::config::{StorageBackend, StorageRuntimeConfig};
use rollio_types::messages::{ControlEvent, EpisodeReady, EpisodeStored, FixedString256};
use serde::{Deserialize, Serialize};
use std::collections::BTreeMap;
use std::error::Error;
use std::fs::{self, File};
use std::io::{self, Write};
use std::path::{Path, PathBuf};
use std::sync::mpsc;
use std::thread;
use std::time::Duration;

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
        dataset_episode_index: u32,
        output_path: PathBuf,
    },
    Error(String),
    ShutdownComplete,
}

#[derive(Debug, Clone, Serialize, Deserialize)]
struct DatasetInfo {
    codebase_version: String,
    robot_type: Option<String>,
    total_episodes: u32,
    total_frames: u64,
    #[serde(default)]
    total_videos: u32,
    #[serde(default)]
    total_chunks: u32,
    total_tasks: u32,
    chunks_size: u32,
    fps: u32,
    splits: BTreeMap<String, String>,
    data_path: String,
    #[serde(skip_serializing_if = "Option::is_none")]
    video_path: Option<String>,
    /// Mirror of the assembler's `info.json::raw_path` so the merged
    /// dataset advertises the per-channel raw Parquet dump alongside
    /// `data_path` and `video_path`. Older datasets predating Phase 6c
    /// omit this field — `Option<...>` keeps deserialization tolerant.
    #[serde(skip_serializing_if = "Option::is_none")]
    raw_path: Option<String>,
    features: BTreeMap<String, FeatureSpec>,
    embedded_config_toml: String,
}

#[derive(Debug, Serialize, Deserialize)]
struct DatasetTask {
    task_index: u32,
    task: String,
}

#[derive(Debug, Clone, PartialEq, Serialize, Deserialize)]
struct FeatureSpec {
    dtype: String,
    shape: Vec<usize>,
    names: Option<Vec<String>>,
    #[serde(skip_serializing_if = "Option::is_none")]
    video_info: Option<VideoInfo>,
}

#[derive(Debug, Clone, PartialEq, Serialize, Deserialize)]
struct VideoInfo {
    codec: String,
    #[serde(alias = "artifact_format")]
    container: String,
    width: u32,
    height: u32,
    fps: u32,
}

pub fn run(args: RunArgs) -> Result<(), Box<dyn Error>> {
    let config = load_runtime_config(&args)?;
    run_with_config(config)
}

fn load_runtime_config(args: &RunArgs) -> Result<StorageRuntimeConfig, Box<dyn Error>> {
    match (&args.config, &args.config_inline) {
        (Some(path), None) => Ok(StorageRuntimeConfig::from_file(path)?),
        (None, Some(inline)) => Ok(inline.parse::<StorageRuntimeConfig>()?),
        (None, None) => {
            Err("rollio-storage-local-lerobot requires --config or --config-inline".into())
        }
        (Some(_), Some(_)) => {
            Err("rollio-storage-local-lerobot config flags are mutually exclusive".into())
        }
    }
}

pub fn run_with_config(config: StorageRuntimeConfig) -> Result<(), Box<dyn Error>> {
    if config.backend != StorageBackend::Local {
        return Err("rollio-storage-local-lerobot currently supports backend=local only".into());
    }

    let node = NodeBuilder::new()
        .signal_handling_mode(SignalHandlingMode::Disabled)
        .create::<ipc::Service>()?;

    let control_subscriber = create_control_subscriber(&node)?;
    let episode_ready_service = create_episode_ready_service(&node)?;
    let episode_ready_subscriber = episode_ready_service.subscriber_builder().create()?;
    let stored_publisher = create_episode_stored_publisher(&node)?;

    let (command_tx, command_rx) = mpsc::channel::<WorkerCommand>();
    let (event_tx, event_rx) = mpsc::channel::<WorkerEvent>();
    let worker_config = config.clone();
    let worker = thread::Builder::new()
        .name("rollio-storage-local-lerobot-worker".into())
        .spawn(move || {
            let _ = worker_main(worker_config, command_rx, event_tx);
        })
        .map_err(|error| {
            io::Error::other(format!(
                "failed to spawn rollio-storage-local-lerobot worker: {error}"
            ))
        })?;

    let mut shutdown_requested = false;
    let mut worker_shutdown_sent = false;
    let mut shutdown_complete = false;
    while !shutdown_complete {
        while let Ok(event) = event_rx.try_recv() {
            match event {
                WorkerEvent::Stored {
                    episode_index,
                    dataset_episode_index,
                    output_path,
                } => {
                    eprintln!(
                        "rollio-storage-local-lerobot: stored dataset_episode={dataset_episode_index} recording_attempt={episode_index} output={}",
                        output_path.display()
                    );
                    stored_publisher.send_copy(EpisodeStored {
                        episode_index,
                        dataset_episode_index,
                        output_path: FixedString256::new(&output_path.to_string_lossy()),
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

        while let Some(sample) = episode_ready_subscriber.receive()? {
            let request = EpisodeReadyRequest {
                episode_index: sample.payload().episode_index,
                staging_dir: PathBuf::from(sample.payload().staging_dir.as_str()),
            };
            eprintln!(
                "rollio-storage-local-lerobot: received EpisodeReady episode={} staging={}",
                request.episode_index,
                request.staging_dir.display()
            );
            command_tx.send(WorkerCommand::Store(request))?;
        }

        while let Some(sample) = control_subscriber.receive()? {
            if matches!(*sample.payload(), ControlEvent::Shutdown) {
                shutdown_requested = true;
            }
        }

        if should_shutdown_worker_after_drain(
            shutdown_requested,
            worker_shutdown_sent,
            episode_ready_service
                .dynamic_config()
                .number_of_publishers(),
        ) {
            command_tx.send(WorkerCommand::Shutdown)?;
            worker_shutdown_sent = true;
        }

        thread::sleep(Duration::from_millis(2));
    }

    worker
        .join()
        .map_err(|_| io::Error::other("rollio-storage-local-lerobot worker panicked"))?;
    Ok(())
}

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

fn create_episode_ready_service(
    node: &Node<ipc::Service>,
) -> Result<
    iceoryx2::service::port_factory::publish_subscribe::PortFactory<ipc::Service, EpisodeReady, ()>,
    Box<dyn Error>,
> {
    let service_name: ServiceName = EPISODE_READY_SERVICE.try_into()?;
    Ok(node
        .service_builder(&service_name)
        .publish_subscribe::<EpisodeReady>()
        .max_publishers(EPISODE_LIFECYCLE_MAX_PUBLISHERS)
        .max_subscribers(EPISODE_LIFECYCLE_MAX_SUBSCRIBERS)
        .max_nodes(EPISODE_LIFECYCLE_MAX_NODES)
        .open_or_create()?)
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

fn worker_main(
    config: StorageRuntimeConfig,
    receiver: mpsc::Receiver<WorkerCommand>,
    events: mpsc::Sender<WorkerEvent>,
) -> Result<(), Box<dyn Error>> {
    loop {
        match receiver.recv() {
            Ok(WorkerCommand::Store(request)) => match store_episode(&config, &request) {
                Ok((output_path, dataset_episode_index)) => {
                    let _ = events.send(WorkerEvent::Stored {
                        episode_index: request.episode_index,
                        dataset_episode_index,
                        output_path,
                    });
                }
                Err(error) => {
                    let _ = events.send(WorkerEvent::Error(error.to_string()));
                    return Err(error);
                }
            },
            Ok(WorkerCommand::Shutdown) | Err(_) => {
                let _ = events.send(WorkerEvent::ShutdownComplete);
                return Ok(());
            }
        }
    }
}

fn store_episode(
    config: &StorageRuntimeConfig,
    request: &EpisodeReadyRequest,
) -> Result<(PathBuf, u32), Box<dyn Error>> {
    match config.backend {
        StorageBackend::Local => store_episode_local(config, request),
        StorageBackend::Http | StorageBackend::Dataloop => {
            Err("rollio-storage-local-lerobot: only backend=local is supported".into())
        }
    }
}

fn should_shutdown_worker_after_drain(
    shutdown_requested: bool,
    worker_shutdown_sent: bool,
    episode_ready_publishers: usize,
) -> bool {
    shutdown_requested && !worker_shutdown_sent && episode_ready_publishers == 0
}

fn store_episode_local(
    config: &StorageRuntimeConfig,
    request: &EpisodeReadyRequest,
) -> Result<(PathBuf, u32), Box<dyn Error>> {
    let output_root = PathBuf::from(
        config
            .output_path
            .as_deref()
            .ok_or("local storage requires output_path")?,
    );
    fs::create_dir_all(&output_root)?;
    let mut dataset_lock = File::options()
        .read(true).write(true).create(true).truncate(false)
        .open(output_root.join(".rollio-dataset.lock"))?;
    dataset_lock.lock()?;
    if output_root.join(".rollio-undo-pending").exists() {
        return Err("an unfinished recording undo needs recovery; staged episode retained".into());
    }
    dataset_lock.set_len(0)?;
    if let Ok(session) = std::env::var("ROLLIO_DATASET_WRITER_SESSION") {
        dataset_lock.write_all(session.as_bytes())?;
    }

    let mut staged_info = read_dataset_info(&request.staging_dir.join("meta/info.json"))?;
    let info_path = output_root.join("meta/info.json");
    if info_path.exists() {
        let existing = read_dataset_info(&info_path)?;
        if existing.codebase_version != staged_info.codebase_version
            || existing.data_path != staged_info.data_path
            || existing.video_path != staged_info.video_path
            || existing.fps != staged_info.fps
            || existing.chunks_size != staged_info.chunks_size
            || ((existing.features.contains_key("observation.state")
                || staged_info.features.contains_key("observation.state"))
                && serde_json::to_value(&existing.features)?
                    != serde_json::to_value(&staged_info.features)?)
        {
            return Err("dataset metadata is incompatible with this recording; use a new storage.output_path (staged episode retained)".into());
        }
        if existing.total_episodes > 0 {
            if let (Some(previous), Some(next)) = (
                existing.features.get("action"),
                staged_info.features.get("action"),
            ) {
                if previous != next {
                    return Err("dataset action schema differs from this recording; use a new storage.output_path (staged episode retained)".into());
                }
            }
        }
    }
    // Recording IDs are lifecycle identities and may contain gaps after Abort.
    // Dataset IDs count only successfully stored episodes. Keep acknowledgements
    // on the original recording ID so the controller can finish that request.
    let stored_index = next_dataset_episode(&output_root)?;
    let moves = episode_artifact_moves(
        &request.staging_dir,
        &output_root,
        request.episode_index,
        stored_index,
        staged_info.chunks_size,
    )?;
    let tasks_path = output_root.join("meta/tasks.jsonl");
    let (task_index, new_task) =
        assign_dataset_task(&tasks_path, &request.staging_dir.join("meta/tasks.jsonl"))?;
    staged_info.total_tasks = staged_info.total_tasks.max(task_index + 1);
    // v2.1 indices are continuous across stored episodes, including after restart.
    if staged_info.features.contains_key("index")
        || (stored_index != request.episode_index
            && staged_info.features.contains_key("episode_index"))
        || task_index != 0
    {
        let offset = if info_path.exists() {
            read_dataset_info(&info_path)?.total_frames
        } else {
            0
        };
        rebase_indices(
            &request.staging_dir,
            request.episode_index,
            stored_index,
            &staged_info,
            offset,
            task_index,
        )?;
    }
    rewrite_episode_metadata(&request.staging_dir, request.episode_index, stored_index)?;
    for (source, target) in moves {
        if source != target {
            fs::create_dir_all(target.parent().ok_or("artifact has no parent")?)?;
            fs::rename(source, target)?;
        }
    }
    for tree in ["data", "videos", "raw"] {
        remove_empty_directories(&request.staging_dir.join(tree))?;
    }
    staged_info.total_chunks = stored_index / staged_info.chunks_size + 1;
    eprintln!(
        "rollio-storage-local-lerobot: recording_attempt={} dataset_episode={stored_index}",
        request.episode_index
    );
    merge_tree_if_present(&request.staging_dir.join("data"), &output_root.join("data"))?;
    merge_tree_if_present(
        &request.staging_dir.join("videos"),
        &output_root.join("videos"),
    )?;
    // Per-channel raw Parquet dump (Phase 6c). Lives alongside `data/` and
    // `videos/`. Without this merge the assembler's `raw::write_episode_raw_dump`
    // would write into the staging dir but never reach the dataset, since
    // `fs::remove_dir_all(&request.staging_dir)` below wipes it after the
    // normal data/videos move.
    merge_tree_if_present(&request.staging_dir.join("raw"), &output_root.join("raw"))?;
    if let Some(task) = new_task {
        fs::create_dir_all(output_root.join("meta"))?;
        let mut file = File::options().create(true).append(true).open(tasks_path)?;
        writeln!(file, "{}", serde_json::to_string(&task)?)?;
    }
    merge_meta_jsonl_if_present(
        &request.staging_dir.join("meta/episodes.jsonl"),
        &output_root.join("meta/episodes.jsonl"),
    )?;
    merge_meta_jsonl_if_present(
        &request.staging_dir.join("meta/episodes_stats.jsonl"),
        &output_root.join("meta/episodes_stats.jsonl"),
    )?;
    update_root_info(&output_root.join("meta/info.json"), staged_info)?;
    fs::remove_dir_all(&request.staging_dir)?;
    Ok((output_root, stored_index))
}

fn assign_dataset_task(
    tasks_path: &Path,
    staged_path: &Path,
) -> Result<(u32, Option<DatasetTask>), Box<dyn Error>> {
    let mut staged: DatasetTask = serde_json::from_slice(&fs::read(staged_path)?)?;
    if staged.task_index != 0 {
        return Err("staged task index must start at zero".into());
    }
    let count = if tasks_path.exists() {
        let tasks = fs::read_to_string(tasks_path)?;
        let mut count = 0;
        for line in tasks.lines() {
            let entry: DatasetTask = serde_json::from_str(line)?;
            if entry.task_index != count {
                return Err("non-contiguous dataset task indices".into());
            }
            if entry.task == staged.task {
                return Ok((entry.task_index, None));
            }
            count += 1;
        }
        count
    } else {
        0
    };
    staged.task_index = count;
    Ok((count, Some(staged)))
}

fn next_dataset_episode(root: &Path) -> Result<u32, Box<dyn Error>> {
    let path = root.join("meta/info.json");
    if !path.exists() {
        return Ok(0);
    }
    let info = read_dataset_info(&path)?;
    let mut ids = Vec::new();
    for line in fs::read_to_string(root.join("meta/episodes.jsonl"))?.lines() {
        let row: serde_json::Value = serde_json::from_str(line)?;
        ids.push(
            row["episode_index"]
                .as_u64()
                .ok_or("invalid dataset episode ID")?,
        );
    }
    ids.sort_unstable();
    if ids != (0..u64::from(info.total_episodes)).collect::<Vec<_>>() {
        return Err("dataset episode IDs are not contiguous; create a normalized copy with scripts/reindex_lerobot_dataset.py and use that output_path (staged episode retained)".into());
    }
    Ok(info.total_episodes)
}

fn episode_data_path(root: &Path, info: &DatasetInfo, episode: u32) -> PathBuf {
    let chunk = format!("{:03}", episode / info.chunks_size.max(1));
    root.join(
        info.data_path
            .replace("{episode_chunk:03d}", &chunk)
            .replace("{chunk_index:03d}", &chunk)
            .replace("{episode_index:06d}", &format!("{episode:06}")),
    )
}

fn rebase_indices(
    root: &Path,
    episode: u32,
    stored_index: u32,
    info: &DatasetInfo,
    offset: u64,
    task_index: u32,
) -> Result<(), Box<dyn Error>> {
    use arrow_array::{ArrayRef, Int64Array, RecordBatch, RecordBatchReader};
    use parquet::arrow::{arrow_reader::ParquetRecordBatchReaderBuilder, ArrowWriter};
    use std::sync::Arc;
    let path = episode_data_path(root, info, episode);
    let reader = ParquetRecordBatchReaderBuilder::try_new(File::open(&path)?)?.build()?;
    let temporary = path.with_extension("parquet.reindex");
    let mut writer = ArrowWriter::try_new(File::create(&temporary)?, reader.schema(), None)?;
    let mut next = offset;
    for batch in reader {
        let batch = batch?;
        let values = (next..next + batch.num_rows() as u64)
            .map(|v| v as i64)
            .collect::<Vec<_>>();
        next += batch.num_rows() as u64;
        let mut columns = batch.columns().to_vec();
        for name in ["index", "global_index"] {
            if let Ok(index) = batch.schema().index_of(name) {
                columns[index] = Arc::new(Int64Array::from(values.clone())) as ArrayRef;
            }
        }
        if episode != stored_index {
            let index = batch.schema().index_of("episode_index")?;
            columns[index] = Arc::new(Int64Array::from(vec![
                i64::from(stored_index);
                batch.num_rows()
            ]));
        }
        if task_index != 0 {
            let index = batch.schema().index_of("task_index")?;
            columns[index] = Arc::new(Int64Array::from(vec![i64::from(task_index); batch.num_rows()]));
        }
        writer.write(&RecordBatch::try_new(batch.schema(), columns)?)?;
    }
    writer.close()?;
    fs::rename(temporary, path)?;
    let stats_path = root.join("meta/episodes_stats.jsonl");
    let mut stats: serde_json::Value = serde_json::from_slice(&fs::read(&stats_path)?)?;
    let n = next - offset;
    if n > 0 {
        for name in ["index", "global_index"] {
            stats["stats"][name] = serde_json::json!({
                "min":[offset], "max":[next-1], "mean":[offset as f64 + (n-1) as f64 / 2.0],
                "std":[((n as f64 * n as f64 - 1.0) / 12.0).sqrt()], "count":[n]
            });
        }
        if task_index != 0 {
            stats["stats"]["task_index"] = serde_json::json!({
                "min":[task_index], "max":[task_index], "mean":[task_index],
                "std":[0.0], "count":[n]
            });
        }
    }
    fs::write(stats_path, format!("{}\n", serde_json::to_string(&stats)?))?;
    Ok(())
}

/// Preflight all final paths before changing staging or moving anything to the
/// dataset. Raw samples/video bytes remain untouched; only their paths change.
fn episode_artifact_moves(
    staging: &Path,
    output: &Path,
    attempt: u32,
    stored: u32,
    chunk_size: u32,
) -> Result<Vec<(PathBuf, PathBuf)>, Box<dyn Error>> {
    if chunk_size == 0 {
        return Err("episode chunk size must be positive".into());
    }
    let old_chunk = format!("chunk-{:03}", attempt / chunk_size);
    let new_chunk = format!("chunk-{:03}", stored / chunk_size);
    let old_episode = format!("episode_{attempt:06}");
    let new_episode = format!("episode_{stored:06}");
    let mut directories = ["data", "videos", "raw"]
        .into_iter()
        .map(|name| staging.join(name))
        .filter(|path| path.exists())
        .collect::<Vec<_>>();
    let mut moves = Vec::new();
    while let Some(directory) = directories.pop() {
        for entry in fs::read_dir(directory)? {
            let entry = entry?;
            if entry.file_type()?.is_dir() {
                directories.push(entry.path());
            } else if entry.file_type()?.is_file() {
                let source = entry.path();
                let mut relative = PathBuf::new();
                let mut matched = false;
                for component in source.strip_prefix(staging)?.components() {
                    let name = component
                        .as_os_str()
                        .to_str()
                        .ok_or("non-UTF8 artifact path")?;
                    if name == old_chunk {
                        relative.push(&new_chunk);
                    } else if name == old_episode || name.starts_with(&format!("{old_episode}.")) {
                        relative.push(format!("{new_episode}{}", &name[old_episode.len()..]));
                        matched = true;
                    } else {
                        relative.push(name);
                    }
                }
                if !matched {
                    return Err(format!(
                        "artifact does not belong to attempt {attempt}: {}",
                        source.display()
                    )
                    .into());
                }
                let target = staging.join(&relative);
                if output.join(&relative).exists() || (source != target && target.exists()) {
                    return Err(format!(
                        "refusing to overwrite dataset artifact {}",
                        output.join(relative).display()
                    )
                    .into());
                }
                moves.push((source, target));
            } else {
                return Err("unsupported staged artifact type".into());
            }
        }
    }
    Ok(moves)
}

fn rewrite_episode_metadata(root: &Path, attempt: u32, stored: u32) -> Result<(), Box<dyn Error>> {
    for filename in ["episodes.jsonl", "episodes_stats.jsonl"] {
        let path = root.join("meta").join(filename);
        if !path.exists() {
            continue;
        }
        let mut value: serde_json::Value = serde_json::from_slice(&fs::read(&path)?)?;
        if value["episode_index"].as_u64() != Some(u64::from(attempt)) {
            return Err(
                format!("staged {filename} does not match recording attempt {attempt}").into(),
            );
        }
        value["episode_index"] = stored.into();
        value["recording_episode_index"] = attempt.into();
        if filename == "episodes.jsonl" {
            value["controller_episode_index"] = attempt.into();
        } else if let Some(stats) = value
            .get_mut("stats")
            .and_then(|v| v.get_mut("episode_index"))
        {
            for key in ["min", "max", "mean"] {
                stats[key] = serde_json::json!([stored]);
            }
            stats["std"] = serde_json::json!([0.0]);
        }
        fs::write(path, format!("{}\n", serde_json::to_string(&value)?))?;
    }
    Ok(())
}

fn remove_empty_directories(path: &Path) -> Result<(), Box<dyn Error>> {
    if !path.is_dir() {
        return Ok(());
    }
    for entry in fs::read_dir(path)? {
        let entry = entry?;
        if entry.file_type()?.is_dir() {
            remove_empty_directories(&entry.path())?;
        }
    }
    if fs::read_dir(path)?.next().is_none() {
        fs::remove_dir(path)?;
    }
    Ok(())
}

fn read_dataset_info(path: &Path) -> Result<DatasetInfo, Box<dyn Error>> {
    Ok(serde_json::from_slice(&fs::read(path)?)?)
}

fn update_root_info(path: &Path, staged: DatasetInfo) -> Result<(), Box<dyn Error>> {
    if let Some(parent) = path.parent() {
        fs::create_dir_all(parent)?;
    }

    let existing = path.exists().then(|| read_dataset_info(path)).transpose()?;
    let mut info = existing
        .filter(|info| info.total_episodes > 0)
        .unwrap_or_else(|| DatasetInfo {
            total_episodes: 0,
            total_frames: 0,
            total_videos: 0,
            total_chunks: 0,
            total_tasks: staged.total_tasks,
            codebase_version: staged.codebase_version.clone(),
            robot_type: staged.robot_type.clone(),
            chunks_size: staged.chunks_size,
            fps: staged.fps,
            splits: staged.splits.clone(),
            data_path: staged.data_path.clone(),
            video_path: staged.video_path.clone(),
            raw_path: staged.raw_path.clone(),
            features: staged.features.clone(),
            embedded_config_toml: staged.embedded_config_toml.clone(),
        });

    info.total_episodes = info.total_episodes.saturating_add(staged.total_episodes);
    info.total_frames = info.total_frames.saturating_add(staged.total_frames);
    info.total_videos = info.total_videos.saturating_add(staged.total_videos);
    info.total_chunks = info.total_chunks.max(staged.total_chunks);
    info.total_tasks = info.total_tasks.max(staged.total_tasks);
    info.splits
        .insert("train".into(), format!("0:{}", info.total_episodes));
    if info.robot_type.is_none() {
        info.robot_type = staged.robot_type;
    }
    // Union the staged feature set into the merged feature set so the
    // dataset's `info.json` always advertises every column ever produced.
    // Without this an episode with a sparse schema (e.g. recorded with
    // the robot disconnected, so observations are missing) would either
    // overwrite the richer schema from an earlier episode or — under
    // the previous `is_empty()` guard — silently drop a richer schema
    // from a later episode. Tools (LeRobot training scripts, custom
    // analysis notebooks) typically consult `info.features` to know
    // which columns to expect across the whole dataset.
    for (key, spec) in staged.features {
        info.features.entry(key).or_insert(spec);
    }
    if info.video_path.is_none() {
        info.video_path = staged.video_path;
    }
    if info.raw_path.is_none() {
        info.raw_path = staged.raw_path;
    }
    if info.embedded_config_toml.trim().is_empty() {
        info.embedded_config_toml = staged.embedded_config_toml;
    }

    fs::write(path, serde_json::to_vec_pretty(&info)?)?;
    Ok(())
}

fn merge_tree_if_present(source: &Path, destination: &Path) -> Result<(), Box<dyn Error>> {
    if !source.exists() {
        return Ok(());
    }
    fs::create_dir_all(destination)?;
    merge_directory_contents(source, destination)
}

fn merge_directory_contents(source: &Path, destination: &Path) -> Result<(), Box<dyn Error>> {
    for entry in fs::read_dir(source)? {
        let entry = entry?;
        let entry_path = entry.path();
        let target_path = destination.join(entry.file_name());
        if entry.file_type()?.is_dir() {
            fs::create_dir_all(&target_path)?;
            merge_directory_contents(&entry_path, &target_path)?;
        } else if entry.file_type()?.is_file() {
            if let Some(parent) = target_path.parent() {
                fs::create_dir_all(parent)?;
            }
            move_or_copy_file(&entry_path, &target_path)?;
        }
    }
    Ok(())
}

fn merge_meta_jsonl_if_present(
    source: &Path,
    destination: &Path,
) -> Result<(), Box<dyn Error>> {
    if !source.exists() {
        return Ok(());
    }
    if let Some(parent) = destination.parent() {
        fs::create_dir_all(parent)?;
    }
    let contents = fs::read(source)?;
    let mut output = File::options()
        .create(true)
        .append(true)
        .open(destination)?;
    output.write_all(&contents)?;
    Ok(())
}

fn move_or_copy_file(source: &Path, destination: &Path) -> Result<(), Box<dyn Error>> {
    match fs::rename(source, destination) {
        Ok(()) => Ok(()),
        Err(_) => {
            fs::copy(source, destination)?;
            fs::remove_file(source)?;
            Ok(())
        }
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use std::time::{SystemTime, UNIX_EPOCH};

    fn staged_numbered_episode(attempt: u32, chunk_size: u32) -> PathBuf {
        use arrow_array::{ArrayRef, Float64Array, Int64Array, RecordBatch};
        use parquet::arrow::ArrowWriter;
        use std::sync::Arc;
        let staging = write_staged_episode(temp_dir("numbered-stage"), attempt, 2);
        let info_path = staging.join("meta/info.json");
        let mut info = read_dataset_info(&info_path).unwrap();
        info.chunks_size = chunk_size;
        info.features.insert(
            "index".into(),
            FeatureSpec {
                dtype: "int64".into(),
                shape: vec![1],
                names: None,
                video_info: None,
            },
        );
        fs::write(info_path, serde_json::to_vec(&info).unwrap()).unwrap();
        let data = staging.join(format!("data/chunk-000/episode_{attempt:06}.parquet"));
        let ids = Arc::new(Int64Array::from(vec![i64::from(attempt); 2])) as ArrayRef;
        let batch = RecordBatch::try_from_iter([
            ("episode_index", ids.clone()),
            ("index", ids.clone()),
            ("global_index", ids),
            (
                "timestamp",
                Arc::new(Float64Array::from(vec![0.0, 1.0 / 30.0])) as ArrayRef,
            ),
            (
                "action",
                Arc::new(Float64Array::from(vec![0.25, 0.5])) as ArrayRef,
            ),
        ])
        .unwrap();
        let mut writer =
            ArrowWriter::try_new(File::create(data).unwrap(), batch.schema(), None).unwrap();
        writer.write(&batch).unwrap();
        writer.close().unwrap();
        fs::write(staging.join("meta/episodes_stats.jsonl"), serde_json::to_vec(&serde_json::json!({
            "episode_index": attempt,
            "stats": { "episode_index": {
                "min": [attempt], "max": [attempt], "mean": [attempt], "std": [0.0], "count": [2]
            }}
        })).unwrap()).unwrap();
        if attempt / chunk_size != 0 {
            for tree in ["data", "videos", "raw"] {
                fs::rename(
                    staging.join(tree).join("chunk-000"),
                    staging
                        .join(tree)
                        .join(format!("chunk-{:03}", attempt / chunk_size)),
                )
                .unwrap();
            }
        }
        staging
    }

    fn assert_saved_rows(root: &Path, episode: u32, chunk_size: u32, offset: i64) {
        use arrow_array::{Float64Array, Int64Array};
        use parquet::arrow::arrow_reader::ParquetRecordBatchReaderBuilder;
        let path = root.join(format!(
            "data/chunk-{:03}/episode_{episode:06}.parquet",
            episode / chunk_size
        ));
        let batch = ParquetRecordBatchReaderBuilder::try_new(File::open(path).unwrap())
            .unwrap()
            .build()
            .unwrap()
            .next()
            .unwrap()
            .unwrap();
        for (name, expected) in [
            ("episode_index", vec![i64::from(episode); 2]),
            ("index", vec![offset, offset + 1]),
            ("global_index", vec![offset, offset + 1]),
        ] {
            let values = batch
                .column_by_name(name)
                .unwrap()
                .as_any()
                .downcast_ref::<Int64Array>()
                .unwrap();
            assert_eq!(values.values().as_ref(), expected.as_slice());
        }
        let actions = batch
            .column_by_name("action")
            .unwrap()
            .as_any()
            .downcast_ref::<Float64Array>()
            .unwrap();
        assert_eq!(actions.values().as_ref(), &[0.25, 0.5]);
        let times = batch
            .column_by_name("timestamp")
            .unwrap()
            .as_any()
            .downcast_ref::<Float64Array>()
            .unwrap();
        assert_eq!(times.values().as_ref(), &[0.0, 1.0 / 30.0]);
    }

    #[test]
    fn discarded_attempts_do_not_consume_dataset_numbers_even_across_chunks_and_restart() {
        let root = temp_dir("discard-numbering");
        // Attempts 0, 2, 3, 5..100 were discarded/rejected: they never reach storage.
        // Reconstruct the config each time, as after restart; allocation uses disk.
        for (saved, attempt) in [1, 4, 101].into_iter().enumerate() {
            let staging = staged_numbered_episode(attempt, 2);
            let raw = staging.join(format!("raw/chunk-{:03}/episode_{attempt:06}", attempt / 2));
            fs::create_dir_all(raw.join("videos")).unwrap();
            fs::write(raw.join("videos/camera.mp4"), b"source_video").unwrap();
            fs::write(
                raw.join("camera_sources.json"),
                r#"{"camera":{"path":"videos/camera.mp4","frames":[]}}"#,
            )
            .unwrap();
            fs::write(
                raw.join("alignment.json"),
                serde_json::to_vec(&serde_json::json!({"controller_episode_index": attempt}))
                    .unwrap(),
            )
            .unwrap();
            store_episode_local(
                &test_config(root.clone()),
                &EpisodeReadyRequest {
                    episode_index: attempt,
                    staging_dir: staging.clone(),
                },
            )
            .unwrap();
            let saved = saved as u32;
            assert_saved_rows(&root, saved, 2, i64::from(saved) * 2);
            let chunk = saved / 2;
            assert_eq!(
                fs::read(root.join(format!(
                    "videos/chunk-{chunk:03}/camera_top/episode_{saved:06}.mp4"
                )))
                .unwrap(),
                b"video"
            );
            assert_eq!(
                fs::read(root.join(format!(
                    "raw/chunk-{chunk:03}/episode_{saved:06}/robot_a__arm__joint_position.parquet"
                )))
                .unwrap(),
                b"raw_parquet"
            );
            let saved_raw = root.join(format!("raw/chunk-{chunk:03}/episode_{saved:06}"));
            let sources: serde_json::Value =
                serde_json::from_slice(&fs::read(saved_raw.join("camera_sources.json")).unwrap())
                    .unwrap();
            assert_eq!(
                fs::read(saved_raw.join(sources["camera"]["path"].as_str().unwrap())).unwrap(),
                b"source_video"
            );
            let alignment: serde_json::Value =
                serde_json::from_slice(&fs::read(saved_raw.join("alignment.json")).unwrap())
                    .unwrap();
            assert_eq!(alignment["controller_episode_index"], attempt);
            assert!(!staging.exists());
            assert!(!root
                .join(format!("raw/chunk-{:03}/episode_{attempt:06}", attempt / 2))
                .exists());
        }
        let episodes = fs::read_to_string(root.join("meta/episodes.jsonl")).unwrap();
        let stats = fs::read_to_string(root.join("meta/episodes_stats.jsonl")).unwrap();
        for (saved, (episode, stats)) in episodes.lines().zip(stats.lines()).enumerate() {
            let episode: serde_json::Value = serde_json::from_str(episode).unwrap();
            let stats: serde_json::Value = serde_json::from_str(stats).unwrap();
            assert_eq!(episode["episode_index"], saved);
            assert_eq!(episode["controller_episode_index"], [1, 4, 101][saved]);
            assert_eq!(stats["episode_index"], saved);
            assert_eq!(stats["stats"]["episode_index"]["mean"][0], saved);
            assert_eq!(stats["stats"]["episode_index"]["count"][0], 2);
        }
        let info = read_dataset_info(&root.join("meta/info.json")).unwrap();
        assert_eq!(
            (info.total_episodes, info.total_frames, info.total_chunks),
            (3, 6, 2)
        );
        assert_eq!(info.splits["train"], "0:3");
        assert!(!root.join("data/chunk-050").exists());
        fs::remove_dir_all(root).unwrap();
    }

    #[test]
    fn existing_sparse_dataset_is_left_intact_and_staging_is_preserved() {
        let root = write_staged_episode(temp_dir("sparse-existing"), 8, 2);
        let old_file = root.join("data/chunk-000/episode_000008.parquet");
        let old_bytes = fs::read(&old_file).unwrap();
        let staging = staged_numbered_episode(12, 1000);
        let result = store_episode_local(
            &test_config(root.clone()),
            &EpisodeReadyRequest {
                episode_index: 12,
                staging_dir: staging.clone(),
            },
        );
        assert!(result.unwrap_err().to_string().contains("not contiguous"));
        assert_eq!(fs::read(old_file).unwrap(), old_bytes);
        assert!(!root.join("data/chunk-000/episode_000009.parquet").exists());
        assert!(staging.join("data/chunk-000/episode_000012.parquet").exists());
        fs::remove_dir_all(staging).unwrap();
        fs::remove_dir_all(root).unwrap();
    }

    #[test]
    fn orphaned_video_is_not_overwritten_when_allocating_a_saved_id() {
        let root = temp_dir("existing-orphan");
        let video = root.join("videos/chunk-000/camera_top/episode_000000.mp4");
        fs::create_dir_all(video.parent().unwrap()).unwrap();
        fs::write(&video, b"preserve").unwrap();
        let staging = staged_numbered_episode(3, 1000);
        let data = staging.join("data/chunk-000/episode_000003.parquet");
        let original = fs::read(&data).unwrap();
        assert!(store_episode_local(
            &test_config(root.clone()),
            &EpisodeReadyRequest {
                episode_index: 3,
                staging_dir: staging.clone(),
            }
        )
        .is_err());
        assert_eq!(fs::read(video).unwrap(), b"preserve");
        assert_eq!(fs::read(data).unwrap(), original);
        fs::remove_dir_all(staging).unwrap();
        fs::remove_dir_all(root).unwrap();
    }

    #[test]
    fn saved_receipt_keeps_original_attempt_id_for_controller_and_staging_ack() {
        let root = temp_dir("numbered-receipt");
        let (commands, receiver) = mpsc::channel();
        let (events, results) = mpsc::channel();
        commands
            .send(WorkerCommand::Store(EpisodeReadyRequest {
                episode_index: 4,
                staging_dir: staged_numbered_episode(4, 1000),
            }))
            .unwrap();
        commands.send(WorkerCommand::Shutdown).unwrap();
        worker_main(test_config(root.clone()), receiver, events).unwrap();
        assert!(matches!(
            results.recv().unwrap(),
            WorkerEvent::Stored {
                episode_index: 4,
                dataset_episode_index: 0,
                ..
            }
        ));
        assert_saved_rows(&root, 0, 1000, 0);
        fs::remove_dir_all(root).unwrap();
    }

    #[test]
    fn discarded_recording_ids_become_dense_dataset_ids_across_chunks() {
        use arrow_array::{ArrayRef, Int64Array, RecordBatch};
        use parquet::arrow::{arrow_reader::ParquetRecordBatchReaderBuilder, ArrowWriter};
        use std::sync::Arc;
        let root = temp_dir("dense-episode-ids");
        let config = test_config(root.clone());
        for (recording_id, dataset_id) in [(1, 0), (4, 1), (7, 2)] {
            let staging = write_staged_episode(temp_dir("dense-stage"), recording_id, 2);
            // Exercise both skipped IDs and a different destination chunk.
            for tree in ["data", "videos", "raw"] {
                fs::rename(
                    staging.join(tree).join("chunk-000"),
                    staging
                        .join(tree)
                        .join(format!("chunk-{:03}", recording_id / 2)),
                )
                .unwrap_or_else(|e| {
                    if recording_id / 2 != 0 {
                        panic!("{e}");
                    }
                });
            }
            let info_path = staging.join("meta/info.json");
            let mut info = read_dataset_info(&info_path).unwrap();
            info.chunks_size = 2;
            for name in ["index", "global_index", "episode_index"] {
                info.features.insert(
                    name.into(),
                    FeatureSpec {
                        dtype: "int64".into(),
                        shape: vec![1],
                        names: None,
                        video_info: None,
                    },
                );
            }
            fs::write(&info_path, serde_json::to_vec(&info).unwrap()).unwrap();
            let batch = RecordBatch::try_from_iter([
                (
                    "index",
                    Arc::new(Int64Array::from(vec![99, 100])) as ArrayRef,
                ),
                (
                    "global_index",
                    Arc::new(Int64Array::from(vec![99, 100])) as ArrayRef,
                ),
                (
                    "episode_index",
                    Arc::new(Int64Array::from(vec![i64::from(recording_id); 2])) as ArrayRef,
                ),
            ])
            .unwrap();
            let mut writer = ArrowWriter::try_new(
                File::create(episode_data_path(&staging, &info, recording_id)).unwrap(),
                batch.schema(),
                None,
            )
            .unwrap();
            writer.write(&batch).unwrap();
            writer.close().unwrap();
            fs::write(staging.join("meta/episodes_stats.jsonl"), serde_json::json!({
                "episode_index": recording_id,
                "stats": {"episode_index": {"min":[recording_id],"max":[recording_id],"mean":[recording_id],"std":[0.0],"count":[2]}}
            }).to_string()).unwrap();
            store_episode_local(
                &config,
                &EpisodeReadyRequest {
                    episode_index: recording_id,
                    staging_dir: staging,
                },
            )
            .unwrap();
            let mut reader = ParquetRecordBatchReaderBuilder::try_new(
                File::open(episode_data_path(&root, &info, dataset_id)).unwrap(),
            )
            .unwrap()
            .build()
            .unwrap();
            let batch = reader.next().unwrap().unwrap();
            let ids = batch
                .column_by_name("episode_index")
                .unwrap()
                .as_any()
                .downcast_ref::<Int64Array>()
                .unwrap();
            assert_eq!(ids.values().as_ref(), &[i64::from(dataset_id); 2]);
            let indices = batch
                .column_by_name("index")
                .unwrap()
                .as_any()
                .downcast_ref::<Int64Array>()
                .unwrap();
            assert_eq!(
                indices.values().as_ref(),
                &[i64::from(dataset_id) * 2, i64::from(dataset_id) * 2 + 1]
            );
            assert!(root
                .join(format!(
                    "videos/chunk-{:03}/camera_top/episode_{dataset_id:06}.mp4",
                    dataset_id / 2
                ))
                .exists());
            assert!(root
                .join(format!(
                    "raw/chunk-{:03}/episode_{dataset_id:06}/robot_a__arm__joint_position.parquet",
                    dataset_id / 2
                ))
                .exists());
            let rows = fs::read_to_string(root.join("meta/episodes_stats.jsonl")).unwrap();
            let last: serde_json::Value =
                serde_json::from_str(rows.lines().last().unwrap()).unwrap();
            assert_eq!(last["episode_index"], dataset_id);
            assert_eq!(last["recording_episode_index"], recording_id);
            assert_eq!(last["stats"]["episode_index"]["mean"][0], dataset_id);
        }
        let info = read_dataset_info(&root.join("meta/info.json")).unwrap();
        assert_eq!(info.total_episodes, 3);
        assert_eq!(info.total_chunks, 2);
        assert_eq!(info.splits["train"], "0:3");
        fs::remove_dir_all(root).unwrap();
    }

    #[test]
    fn refuses_sparse_existing_metadata_before_touching_staging() {
        let root = temp_dir("sparse-existing");
        let config = test_config(root.clone());
        let first = write_staged_episode(temp_dir("sparse-first"), 0, 2);
        store_episode_local(
            &config,
            &EpisodeReadyRequest {
                episode_index: 0,
                staging_dir: first,
            },
        )
        .unwrap();
        fs::write(
            root.join("meta/episodes.jsonl"),
            "{\"episode_index\":2,\"length\":2}\n",
        )
        .unwrap();
        let staged = write_staged_episode(temp_dir("sparse-next"), 3, 2);
        let result = store_episode_local(
            &config,
            &EpisodeReadyRequest {
                episode_index: 3,
                staging_dir: staged.clone(),
            },
        );
        assert!(result.unwrap_err().to_string().contains("not contiguous"));
        assert!(staged
            .join("data/chunk-000/episode_000003.parquet")
            .exists());
        assert!(!root.join("data/chunk-000/episode_000001.parquet").exists());
        fs::remove_dir_all(staged).unwrap();
        fs::remove_dir_all(root).unwrap();
    }

    #[test]
    fn storage_receipt_keeps_recording_id_after_dataset_renumbering() {
        let root = temp_dir("receipt-recording-id");
        let staging = write_staged_episode(temp_dir("receipt-stage"), 7, 2);
        let (tx, rx) = mpsc::channel();
        let (events, results) = mpsc::channel();
        tx.send(WorkerCommand::Store(EpisodeReadyRequest {
            episode_index: 7,
            staging_dir: staging,
        }))
        .unwrap();
        tx.send(WorkerCommand::Shutdown).unwrap();
        worker_main(test_config(root.clone()), rx, events).unwrap();
        assert!(matches!(
            results.recv().unwrap(),
            WorkerEvent::Stored {
                episode_index: 7,
                ..
            }
        ));
        assert!(root.join("data/chunk-000/episode_000000.parquet").exists());
        assert!(matches!(
            results.recv().unwrap(),
            WorkerEvent::ShutdownComplete
        ));
        fs::remove_dir_all(root).unwrap();
    }

    #[test]
    fn refuses_to_overwrite_an_existing_shard() {
        let root = temp_dir("collision-root");
        let path = root.join("data/chunk-000/episode_000000.parquet");
        fs::create_dir_all(path.parent().unwrap()).unwrap();
        fs::write(&path, b"valuable existing data").unwrap();
        let staging = write_staged_episode(temp_dir("collision-stage"), 0, 2);
        let result = store_episode_local(
            &test_config(root.clone()),
            &EpisodeReadyRequest {
                episode_index: 0,
                staging_dir: staging.clone(),
            },
        );
        assert!(result
            .unwrap_err()
            .to_string()
            .contains("refusing to overwrite"));
        assert_eq!(fs::read(path).unwrap(), b"valuable existing data");
        assert!(staging.exists());
        fs::remove_dir_all(staging).unwrap();
        fs::remove_dir_all(root).unwrap();
    }

    #[test]
    fn stores_continuous_indices_and_matching_statistics_across_episodes() {
        use arrow_array::{ArrayRef, Int64Array, RecordBatch};
        use parquet::arrow::{arrow_reader::ParquetRecordBatchReaderBuilder, ArrowWriter};
        use std::sync::Arc;
        let root = temp_dir("continuous-indices");
        let config = test_config(root.clone());
        for (episode, count, offset) in [(0, 3, 0), (1, 2, 3)] {
            let staging = write_staged_episode(temp_dir("reindex-stage"), episode, count);
            if episode == 1 {
                fs::write(staging.join("meta/tasks.jsonl"),
                          "{\"task_index\":0,\"task\":\"把书本放回原位\"}\n").unwrap();
            }
            let info_path = staging.join("meta/info.json");
            let mut info = read_dataset_info(&info_path).unwrap();
            info.data_path =
                "data/chunk-{episode_chunk:03d}/episode_{episode_index:06d}.parquet".into();
            info.features.insert(
                "index".into(),
                FeatureSpec {
                    dtype: "int64".into(),
                    shape: vec![1],
                    names: None,
                    video_info: None,
                },
            );
            fs::write(&info_path, serde_json::to_vec(&info).unwrap()).unwrap();
            let data_path = staging.join(format!("data/chunk-000/episode_{episode:06}.parquet"));
            let values = Arc::new(Int64Array::from(vec![999_i64; count as usize])) as ArrayRef;
            let task = Arc::new(Int64Array::from(vec![0; count as usize])) as ArrayRef;
            let batch = RecordBatch::try_from_iter([
                ("index", values.clone()), ("global_index", values), ("task_index", task)
            ]).unwrap();
            let mut writer =
                ArrowWriter::try_new(File::create(&data_path).unwrap(), batch.schema(), None)
                    .unwrap();
            writer.write(&batch).unwrap();
            writer.close().unwrap();
            store_episode_local(
                &config,
                &EpisodeReadyRequest {
                    episode_index: episode,
                    staging_dir: staging,
                },
            )
            .unwrap();
            let reader = ParquetRecordBatchReaderBuilder::try_new(
                File::open(root.join(format!("data/chunk-000/episode_{episode:06}.parquet")))
                    .unwrap(),
            )
            .unwrap()
            .build()
            .unwrap();
            let batch = reader.into_iter().next().unwrap().unwrap();
            for name in ["index", "global_index"] {
                let values = batch
                    .column_by_name(name)
                    .unwrap()
                    .as_any()
                    .downcast_ref::<Int64Array>()
                    .unwrap();
                assert_eq!(
                    values.values().as_ref(),
                    &(offset..offset + count as i64).collect::<Vec<_>>()
                );
            }
            let task = batch.column_by_name("task_index").unwrap().as_any()
                .downcast_ref::<Int64Array>().unwrap();
            assert_eq!(task.values().as_ref(), vec![i64::from(episode); count as usize]);
        }
        let info = read_dataset_info(&root.join("meta/info.json")).unwrap();
        assert_eq!(info.total_frames, 5);
        assert_eq!(info.total_tasks, 2);
        assert_eq!(info.splits["train"], "0:2");
        let stats = fs::read_to_string(root.join("meta/episodes_stats.jsonl")).unwrap();
        let last: serde_json::Value = serde_json::from_str(stats.lines().last().unwrap()).unwrap();
        assert_eq!(last["stats"]["index"]["mean"][0], 3.5);
        assert_eq!(last["stats"]["task_index"]["mean"][0], 1);
        fs::remove_dir_all(root).unwrap();
    }

    #[test]
    fn incompatible_dataset_is_rejected_before_any_files_move() {
        let root = temp_dir("incompatible-root");
        let config = test_config(root.clone());
        let first = write_staged_episode(temp_dir("old-stage"), 0, 10);
        store_episode_local(
            &config,
            &EpisodeReadyRequest {
                episode_index: 0,
                staging_dir: first,
            },
        )
        .unwrap();
        let staging = write_staged_episode(temp_dir("new-stage"), 1, 10);
        let info_path = staging.join("meta/info.json");
        let mut info = read_dataset_info(&info_path).unwrap();
        info.codebase_version = "1.0.1".into();
        fs::write(info_path, serde_json::to_vec(&info).unwrap()).unwrap();
        assert!(store_episode_local(
            &config,
            &EpisodeReadyRequest {
                episode_index: 1,
                staging_dir: staging.clone()
            }
        )
        .is_err());
        assert!(staging
            .join("data/chunk-000/episode_000001.parquet")
            .exists());
        assert!(!root.join("data/chunk-000/episode_000001.parquet").exists());
        fs::remove_dir_all(staging).unwrap();
        fs::remove_dir_all(root).unwrap();
    }

    #[test]
    fn empty_dataset_can_adopt_home_action_schema_but_nonempty_cannot_mix() {
        let root = temp_dir("empty-action-schema");
        let config = test_config(root.clone());
        let staging = write_staged_episode(temp_dir("home-action-stage"), 0, 10);
        let mut staged = read_dataset_info(&staging.join("meta/info.json")).unwrap();
        let action = |width| FeatureSpec {
            dtype: "float64".into(),
            shape: vec![width],
            names: None,
            video_info: None,
        };
        let info_path = root.join("meta/info.json");
        let mut empty = staged.clone();
        empty.total_episodes = 0;
        empty.total_frames = 0;
        empty.features.insert("action".into(), action(14));
        fs::create_dir_all(root.join("meta")).unwrap();
        fs::write(root.join("meta/episodes.jsonl"), "").unwrap();
        fs::write(&info_path, serde_json::to_vec(&empty).unwrap()).unwrap();
        staged.features.insert("action".into(), action(16));
        fs::write(
            staging.join("meta/info.json"),
            serde_json::to_vec(&staged).unwrap(),
        )
        .unwrap();
        store_episode_local(
            &config,
            &EpisodeReadyRequest {
                episode_index: 0,
                staging_dir: staging,
            },
        )
        .unwrap();
        let info = read_dataset_info(&info_path).unwrap();
        assert_eq!(info.total_episodes, 1);
        assert_eq!(info.features["action"].shape, vec![16]);

        let old = write_staged_episode(temp_dir("old-action-stage"), 1, 10);
        staged.features.insert("action".into(), action(14));
        fs::write(
            old.join("meta/info.json"),
            serde_json::to_vec(&staged).unwrap(),
        )
        .unwrap();
        let result = store_episode_local(
            &config,
            &EpisodeReadyRequest {
                episode_index: 1,
                staging_dir: old.clone(),
            },
        );
        assert!(result
            .unwrap_err()
            .to_string()
            .contains("dataset action schema differs"));
        assert!(old.join("data/chunk-000/episode_000001.parquet").is_file());
        fs::remove_dir_all(old).unwrap();
        fs::remove_dir_all(root).unwrap();
    }

    #[test]
    fn store_episode_local_moves_files_and_updates_info() {
        let root = temp_dir("storage-root");
        let staging = write_staged_episode(temp_dir("storage-stage"), 0, 10);
        let config = test_config(root.clone());
        let request = EpisodeReadyRequest {
            episode_index: 0,
            staging_dir: staging.clone(),
        };

        let (output, dataset_index) =
            store_episode_local(&config, &request).expect("episode should store");
        assert_eq!(output, root);
        assert_eq!(dataset_index, 0);
        assert!(root.join("data/chunk-000/episode_000000.parquet").exists());
        assert!(root
            .join("videos/chunk-000/camera_top/episode_000000.mp4")
            .exists());
        // Phase 6c raw dump must reach the merged dataset alongside
        // `data/` and `videos/`. Without the explicit `raw/` merge in
        // `store_episode_local` this file would be wiped with the
        // staging dir and silently disappear.
        assert!(
            root.join("raw/chunk-000/episode_000000/robot_a__arm__joint_position.parquet")
                .exists(),
            "raw/ tree should be merged into the dataset"
        );
        assert!(root.join("meta/info.json").exists());
        assert!(
            !staging.exists(),
            "staging dir should be removed after store"
        );

        let info = read_dataset_info(&root.join("meta/info.json")).expect("info should parse");
        assert_eq!(info.total_episodes, 1);
        assert_eq!(info.total_frames, 10);
        assert_eq!(
            info.raw_path.as_deref(),
            Some("raw/chunk-{chunk_index:03d}/episode_{episode_index:06d}"),
            "info.json should advertise the raw_path template"
        );
    }

    #[test]
    fn store_episode_local_unions_features_across_episodes() {
        // Episode 0 stages with a populated feature set (e.g. observation
        // present); episode 1 stages with no features (e.g. robot was
        // disconnected during recording). After both land, the merged
        // info.json should keep the richer schema from episode 0 instead
        // of being clobbered by episode 1's empty set.
        let root = temp_dir("storage-root-union");
        let config = test_config(root.clone());

        let stage_full = temp_dir("storage-stage-full");
        let mut full_features = BTreeMap::new();
        full_features.insert(
            "observation.state.airbot_play__arm.joint_position".into(),
            FeatureSpec {
                dtype: "float64".into(),
                shape: vec![6],
                names: Some((0..6).map(|i| format!("joint_{i}")).collect()),
                video_info: None,
            },
        );
        let stage_full_root =
            write_staged_episode_with_features(stage_full, 0, 10, full_features.clone());
        store_episode_local(
            &config,
            &EpisodeReadyRequest {
                episode_index: 0,
                staging_dir: stage_full_root,
            },
        )
        .expect("first episode should store");

        let stage_empty = write_staged_episode_with_features(
            temp_dir("storage-stage-empty"),
            1,
            20,
            BTreeMap::new(),
        );
        store_episode_local(
            &config,
            &EpisodeReadyRequest {
                episode_index: 1,
                staging_dir: stage_empty,
            },
        )
        .expect("second episode should store");

        let info = read_dataset_info(&root.join("meta/info.json")).expect("info should parse");
        assert!(
            info.features
                .contains_key("observation.state.airbot_play__arm.joint_position"),
            "richer feature set from earlier episode should survive a later \
             episode with an empty feature set, got features: {:?}",
            info.features.keys().collect::<Vec<_>>()
        );
        assert_eq!(info.total_episodes, 2);
        assert_eq!(info.total_frames, 30);
    }

    #[test]
    fn unified_state_schema_changes_are_rejected_before_moving_artifacts() {
        let root = temp_dir("aligned-schema-root");
        let features = BTreeMap::from([(
            "observation.state".into(),
            FeatureSpec {
                dtype: "float32".into(),
                shape: vec![14],
                names: Some(vec!["left".into(), "right".into()]),
                video_info: None,
            },
        )]);
        let first = write_staged_episode_with_features(
            temp_dir("aligned-schema-first"),
            0,
            10,
            features.clone(),
        );
        store_episode_local(
            &test_config(root.clone()),
            &EpisodeReadyRequest {
                episode_index: 0,
                staging_dir: first,
            },
        )
        .unwrap();
        let mut changed = features;
        changed.get_mut("observation.state").unwrap().shape = vec![7];
        let second =
            write_staged_episode_with_features(temp_dir("aligned-schema-second"), 1, 10, changed);
        let error = store_episode_local(
            &test_config(root.clone()),
            &EpisodeReadyRequest {
                episode_index: 1,
                staging_dir: second.clone(),
            },
        )
        .unwrap_err();
        assert!(error.to_string().contains("incompatible"));
        assert!(second
            .join("data/chunk-000/episode_000001.parquet")
            .exists());
        assert_eq!(
            read_dataset_info(&root.join("meta/info.json"))
                .unwrap()
                .total_episodes,
            1
        );
        fs::remove_dir_all(root).unwrap();
        fs::remove_dir_all(second).unwrap();
    }

    #[test]
    fn read_dataset_info_accepts_current_video_info_container_field() {
        let root = temp_dir("storage-info-container");
        let info_path = root.join("info.json");
        fs::write(
            &info_path,
            r#"{
  "codebase_version": "1.0.0",
  "robot_type": null,
  "total_episodes": 1,
  "total_frames": 10,
  "total_tasks": 1,
  "chunks_size": 1000,
  "fps": 30,
  "splits": {"train": "0:1"},
  "data_path": "data/chunk-000/episode_000000.parquet",
  "video_path": "videos/chunk-000/{video_key}/episode_000000.mp4",
  "features": {
    "observation.images.camera_top__color": {
      "dtype": "video",
      "shape": [480, 640, 3],
      "names": null,
      "video_info": {
        "codec": "h264",
        "container": "mp4",
        "width": 640,
        "height": 480,
        "fps": 30
      }
    }
  },
  "embedded_config_toml": ""
}"#,
        )
        .expect("info fixture should be written");

        let info = read_dataset_info(&info_path).expect("current info should parse");
        let video_info = info
            .features
            .get("observation.images.camera_top__color")
            .and_then(|feature| feature.video_info.as_ref())
            .expect("video feature should include metadata");
        assert_eq!(video_info.container, "mp4");
    }

    #[test]
    fn read_dataset_info_accepts_legacy_video_info_artifact_format_field() {
        let root = temp_dir("storage-info-artifact-format");
        let info_path = root.join("info.json");
        fs::write(
            &info_path,
            r#"{
  "codebase_version": "1.0.0",
  "robot_type": null,
  "total_episodes": 1,
  "total_frames": 10,
  "total_tasks": 1,
  "chunks_size": 1000,
  "fps": 30,
  "splits": {"train": "0:1"},
  "data_path": "data/chunk-000/episode_000000.parquet",
  "video_path": "videos/chunk-000/{video_key}/episode_000000.mp4",
  "features": {
    "observation.images.camera_top__color": {
      "dtype": "video",
      "shape": [480, 640, 3],
      "names": null,
      "video_info": {
        "codec": "h264",
        "artifact_format": "mp4",
        "width": 640,
        "height": 480,
        "fps": 30
      }
    }
  },
  "embedded_config_toml": ""
}"#,
        )
        .expect("info fixture should be written");

        let info = read_dataset_info(&info_path).expect("legacy info should parse");
        let video_info = info
            .features
            .get("observation.images.camera_top__color")
            .and_then(|feature| feature.video_info.as_ref())
            .expect("video feature should include metadata");
        assert_eq!(video_info.container, "mp4");
    }

    #[test]
    fn store_episode_local_accumulates_episode_counts() {
        let root = temp_dir("storage-root-accum");
        let config = test_config(root.clone());
        let first = EpisodeReadyRequest {
            episode_index: 0,
            staging_dir: write_staged_episode(temp_dir("storage-stage-one"), 0, 10),
        };
        let second = EpisodeReadyRequest {
            episode_index: 1,
            staging_dir: write_staged_episode(temp_dir("storage-stage-two"), 1, 20),
        };

        store_episode_local(&config, &first).expect("first episode should store");
        store_episode_local(&config, &second).expect("second episode should store");

        let info = read_dataset_info(&root.join("meta/info.json")).expect("info should parse");
        assert_eq!(info.total_episodes, 2);
        assert_eq!(info.total_frames, 30);
    }

    #[test]
    fn shutdown_waits_until_episode_ready_publishers_disconnect() {
        assert!(!should_shutdown_worker_after_drain(false, false, 0));
        assert!(!should_shutdown_worker_after_drain(true, false, 1));
        assert!(should_shutdown_worker_after_drain(true, false, 0));
        assert!(!should_shutdown_worker_after_drain(true, true, 0));
    }

    fn test_config(output_path: PathBuf) -> StorageRuntimeConfig {
        StorageRuntimeConfig {
            process_id: "storage-local-lerobot".into(),
            backend: StorageBackend::Local,
            state_id: None,
            output_path: Some(output_path.to_string_lossy().into_owned()),
            endpoint: None,
            queue_size: 2,
            dataloop_token: None,
            dataloop_project_id: None,
            spill_dir: None,
        }
    }

    fn write_staged_episode_with_features(
        root: PathBuf,
        episode_index: u32,
        frame_count: u64,
        features: BTreeMap<String, FeatureSpec>,
    ) -> PathBuf {
        let staged = write_staged_episode(root, episode_index, frame_count);
        // Overwrite the meta/info.json the helper just wrote with one that
        // carries the requested feature set. Everything else (paths, sizes,
        // etc.) stays the same.
        let info_path = staged.join("meta/info.json");
        let mut info = read_dataset_info(&info_path).expect("staged info should parse");
        info.features = features;
        fs::write(
            &info_path,
            serde_json::to_vec_pretty(&info).expect("info should serialize"),
        )
        .expect("info should be rewritten");
        staged
    }

    fn write_staged_episode(root: PathBuf, episode_index: u32, frame_count: u64) -> PathBuf {
        let data_path = root.join(format!("data/chunk-000/episode_{episode_index:06}.parquet"));
        let video_path = root.join(format!(
            "videos/chunk-000/camera_top/episode_{episode_index:06}.mp4"
        ));
        // Per-channel raw Parquet (Phase 6c). Storage now merges this tree
        // alongside `data/` and `videos/`, so the test fixture mirrors a
        // realistic staging dir that includes one raw observation file.
        let raw_path = root.join(format!(
            "raw/chunk-000/episode_{episode_index:06}/robot_a__arm__joint_position.parquet"
        ));
        let meta_path = root.join("meta");
        fs::create_dir_all(data_path.parent().unwrap()).expect("data dir should exist");
        fs::create_dir_all(video_path.parent().unwrap()).expect("video dir should exist");
        fs::create_dir_all(raw_path.parent().unwrap()).expect("raw dir should exist");
        fs::create_dir_all(&meta_path).expect("meta dir should exist");
        fs::write(&data_path, b"parquet").expect("parquet should be written");
        fs::write(&video_path, b"video").expect("video should be written");
        fs::write(&raw_path, b"raw_parquet").expect("raw parquet should be written");
        let info = DatasetInfo {
            codebase_version: "v2.1".into(),
            robot_type: Some("leader_arm".into()),
            total_episodes: 1,
            total_frames: frame_count,
            total_videos: 1,
            total_chunks: 1,
            total_tasks: 1,
            chunks_size: 1000,
            fps: 30,
            splits: BTreeMap::new(),
            data_path: "data/chunk-{chunk_index:03d}/episode_{episode_index:06d}.parquet".into(),
            video_path: Some(
                "videos/chunk-{chunk_index:03d}/{video_key}/episode_{episode_index:06d}.mp4".into(),
            ),
            raw_path: Some("raw/chunk-{chunk_index:03d}/episode_{episode_index:06d}".into()),
            features: BTreeMap::new(),
            embedded_config_toml: "fps = 30".into(),
        };
        fs::write(
            meta_path.join("info.json"),
            serde_json::to_vec_pretty(&info).expect("info should serialize"),
        )
        .expect("info should be written");
        fs::write(
            meta_path.join("tasks.jsonl"),
            "{\"task_index\":0,\"task\":\"collect\"}\n",
        )
        .expect("tasks should be written");
        fs::write(
            meta_path.join("episodes.jsonl"),
            format!("{{\"episode_index\":{episode_index},\"length\":{frame_count}}}\n"),
        )
        .expect("episodes should be written");
        fs::write(
            meta_path.join("episodes_stats.jsonl"),
            format!("{{\"episode_index\":{episode_index},\"frame_count\":{frame_count}}}\n"),
        )
        .expect("stats should be written");
        root
    }

    fn temp_dir(prefix: &str) -> PathBuf {
        let suffix = SystemTime::now()
            .duration_since(UNIX_EPOCH)
            .unwrap_or_default()
            .as_nanos();
        let path = std::env::temp_dir().join(format!("{prefix}-{suffix}"));
        fs::create_dir_all(&path).expect("temp dir should exist");
        path
    }
}
