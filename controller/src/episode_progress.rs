//! User-visible lifecycle feedback. A Keep request is never a saved receipt.
use rollio_types::messages::{ControlEvent, EpisodeDropped, EpisodeStored};
use std::collections::BTreeMap;
use std::fs::{self, File, OpenOptions};
use std::io::{self, Write};
use std::path::{Path, PathBuf};
use std::time::{Duration, Instant, SystemTime, UNIX_EPOCH};

const SAVE_WARNING_AFTER: Duration = Duration::from_secs(10);

pub(crate) struct EpisodeProgress {
    log: Option<File>,
    awaiting: BTreeMap<u32, (Instant, bool)>,
    dataset: Option<DatasetProgress>,
}

struct DatasetProgress {
    root: PathBuf,
    next_index: u32,
    // Keys remain unique IPC attempt IDs; values are user-visible saved IDs.
    attempts: BTreeMap<u32, u32>,
}

impl EpisodeProgress {
    pub(crate) fn new(log_dir: &Path) -> io::Result<Self> {
        fs::create_dir_all(log_dir)?;
        let log = OpenOptions::new()
            .create(true)
            .append(true)
            .open(log_dir.join("controller-episodes.log"))?;
        Ok(Self {
            log: Some(log),
            awaiting: BTreeMap::new(),
            dataset: None,
        })
    }

    pub(crate) fn track_dataset(
        &mut self,
        root: PathBuf,
    ) -> Result<(), Box<dyn std::error::Error>> {
        let next_index = next_dataset_index(&root)?;
        self.dataset = Some(DatasetProgress {
            root,
            next_index,
            attempts: BTreeMap::new(),
        });
        Ok(())
    }

    fn episode_label(&self, attempt: u32) -> String {
        match &self.dataset {
            Some(dataset) => match dataset.attempts.get(&attempt) {
                Some(index) => format!("dataset_episode={index}"),
                None => "dataset_episode=unknown".into(),
            },
            None => format!("episode={attempt}"),
        }
    }

    fn prepare_dataset_episode(&mut self, attempt: u32) {
        let Some(dataset) = &mut self.dataset else {
            return;
        };
        // Re-read disk so discards, failed saves and deletions never consume an ID.
        let scan = next_dataset_index(&dataset.root);
        if let Ok(index) = &scan {
            dataset.next_index = *index;
        }
        let mut index = dataset.next_index;
        // A prior Keep may still be in flight when another recording starts.
        for pending in self.awaiting.keys() {
            if let Some(reserved) = dataset.attempts.get(pending) {
                index = index.max(reserved.saturating_add(1));
            }
        }
        dataset.attempts.insert(attempt, index);
        if let Err(error) = scan {
            self.report(format!(
                "WARNING cannot refresh dataset episode number: {error}"
            ));
        }
    }

    pub(crate) fn report(&mut self, message: impl AsRef<str>) {
        let stamp = SystemTime::now()
            .duration_since(UNIX_EPOCH)
            .unwrap_or_default()
            .as_micros();
        let line = format!("rollio: timestamp_us={stamp} {}", message.as_ref());
        eprintln!("{line}");
        if let Some(log) = &mut self.log {
            if let Err(error) = writeln!(log, "{line}") {
                eprintln!("rollio: WARNING cannot write controller-episodes.log: {error}");
                self.log = None;
            }
        }
    }

    pub(crate) fn control(&mut self, event: ControlEvent, now: Instant) {
        match event {
            ControlEvent::RecordingStart {
                episode_index,
                controller_ts_us,
            } => {
                self.prepare_dataset_episode(episode_index);
                let mut label = self.episode_label(episode_index);
                if self.dataset.is_some() {
                    label.push_str(&format!(" recording_attempt={episode_index}"));
                }
                self.report(format!(
                    "[RECORDING] {label} start_us={controller_ts_us}; X stops recording"
                ));
            }
            ControlEvent::RecordingStop {
                episode_index,
                controller_ts_us,
            } => {
                self.report(format!(
                    "[PENDING] {} stop_us={controller_ts_us}; recording stopped; X confirms save",
                    self.episode_label(episode_index)
                ));
            }
            ControlEvent::EpisodeKeep { episode_index } => {
                self.awaiting.entry(episode_index).or_insert((now, false));
                self.report(format!(
                    "[SAVING] {}; save requested; waiting for storage confirmation",
                    self.episode_label(episode_index)
                ));
            }
            ControlEvent::EpisodeDiscard { episode_index } => {
                self.awaiting.remove(&episode_index);
                self.report(format!("[DISCARDED] {}", self.episode_label(episode_index)));
                if let Some(dataset) = &mut self.dataset {
                    dataset.attempts.remove(&episode_index);
                }
            }
            _ => {}
        }
    }

    pub(crate) fn stored(&mut self, event: &EpisodeStored) {
        self.awaiting.remove(&event.episode_index);
        let label = match &mut self.dataset {
            Some(dataset) => {
                dataset.attempts.remove(&event.episode_index);
                dataset.next_index = event.dataset_episode_index.saturating_add(1);
                format!(
                    "dataset_episode={} recording_attempt={}",
                    event.dataset_episode_index, event.episode_index
                )
            }
            None => format!("episode={}", event.dataset_episode_index),
        };
        self.report(format!(
            "[SAVED] {label} output={}",
            event.output_path.as_str()
        ));
    }

    pub(crate) fn dropped(&mut self, event: &EpisodeDropped) {
        self.awaiting.remove(&event.episode_index);
        self.report(format!(
            "[NOT SAVED] {} assembler_reason={}; inspect assembler.log",
            self.episode_label(event.episode_index),
            event.reason.as_str()
        ));
        if let Some(dataset) = &mut self.dataset {
            dataset.attempts.remove(&event.episode_index);
        }
    }

    pub(crate) fn check_waiting(&mut self, now: Instant) {
        let mut notices = Vec::new();
        for (index, (requested, warned)) in &mut self.awaiting {
            if !*warned && now.saturating_duration_since(*requested) >= SAVE_WARNING_AFTER {
                *warned = true;
                notices.push(*index);
            }
        }
        for index in notices {
            self.report(format!("[SAVING] {}; no storage confirmation after 10s; save not yet confirmed; inspect assembler.log and storage.log", self.episode_label(index)));
        }
    }

    pub(crate) fn report_unfinished(&mut self) {
        for index in self.awaiting.keys().copied().collect::<Vec<_>>() {
            self.report(format!("[UNCONFIRMED] {}; shutdown started before storage confirmation; preserve staging data and logs", self.episode_label(index)));
        }
    }
}

fn next_dataset_index(root: &Path) -> Result<u32, Box<dyn std::error::Error>> {
    if !root.is_dir() {
        return Ok(0);
    }
    Ok(
        crate::dataset_resume::lerobot_resume_hint_if_episodes_exist(root)?
            .map_or(0, |hint| hint.next_dataset_index),
    )
}

#[cfg(test)]
mod tests {
    use super::*;
    use rollio_types::messages::{FixedString256, FixedString64};

    fn start(feedback: &mut EpisodeProgress, attempt: u32, now: Instant) {
        feedback.control(
            ControlEvent::RecordingStart {
                episode_index: attempt,
                controller_ts_us: 100,
            },
            now,
        );
    }

    fn persist(root: &Path, attempt: u32, saved: u32) {
        fs::create_dir_all(root.join("meta")).unwrap();
        let mut file = OpenOptions::new()
            .create(true)
            .append(true)
            .open(root.join("meta/episodes.jsonl"))
            .unwrap();
        writeln!(
            file,
            "{}",
            serde_json::json!({
                "episode_index": saved, "controller_episode_index": attempt,
            })
        )
        .unwrap();
    }

    #[test]
    fn discarded_and_failed_attempts_keep_zero_until_a_successful_save() {
        let dir = tempfile::tempdir().unwrap();
        let root = dir.path().join("dataset");
        let mut feedback = EpisodeProgress::new(dir.path()).unwrap();
        feedback.track_dataset(root.clone()).unwrap();
        let now = Instant::now();
        // Use the real lifecycle: IPC IDs advance even though dataset IDs do not.
        let mut lifecycle = crate::episode::EpisodeLifecycle::default();
        for _ in 0..2 {
            for command in [
                rollio_types::messages::EpisodeCommand::Trigger,
                rollio_types::messages::EpisodeCommand::Abort,
            ] {
                for event in lifecycle.handle_command(command, now) {
                    feedback.control(event, now);
                }
            }
        }
        assert_eq!(lifecycle.next_episode_index(), 2);
        for _ in 0..3 {
            for event in
                lifecycle.handle_command(rollio_types::messages::EpisodeCommand::Trigger, now)
            {
                feedback.control(event, now);
            }
        }
        feedback.check_waiting(now + Duration::from_secs(11));
        feedback.dropped(&EpisodeDropped {
            episode_index: 2,
            reason: FixedString64::new("stage_error"),
        });
        for _ in 0..3 {
            for event in
                lifecycle.handle_command(rollio_types::messages::EpisodeCommand::Trigger, now)
            {
                feedback.control(event, now);
            }
        }
        persist(&root, 3, 0);
        feedback.stored(&EpisodeStored {
            episode_index: 3,
            dataset_episode_index: 0,
            output_path: FixedString256::new(root.to_str().unwrap()),
        });
        for event in lifecycle.handle_command(rollio_types::messages::EpisodeCommand::Trigger, now)
        {
            feedback.control(event, now);
        }
        let text = fs::read_to_string(dir.path().join("controller-episodes.log")).unwrap();
        assert_eq!(text.matches("[RECORDING] dataset_episode=0 ").count(), 4);
        for state in ["PENDING", "DISCARDED", "SAVING", "NOT SAVED", "SAVED"] {
            assert!(
                text.contains(&format!("[{state}] dataset_episode=0")),
                "{text}"
            );
        }
        assert!(text.contains("[RECORDING] dataset_episode=1 "));
        assert!(!text.contains("dataset_episode=unknown"));
        assert!(!text.contains(" episode="));
    }

    #[test]
    fn resume_uses_sparse_max_and_refreshes_after_removal() {
        let dir = tempfile::tempdir().unwrap();
        let root = dir.path().join("dataset");
        let chunk = root.join("data/chunk-000");
        fs::create_dir_all(&chunk).unwrap();
        let artifact = chunk.join("episode_000008.parquet");
        fs::write(&artifact, []).unwrap();
        let mut feedback = EpisodeProgress::new(dir.path()).unwrap();
        feedback.track_dataset(root).unwrap();
        let now = Instant::now();
        start(&mut feedback, 42, now);
        feedback.control(ControlEvent::EpisodeDiscard { episode_index: 42 }, now);
        fs::remove_file(artifact).unwrap();
        start(&mut feedback, 43, now);
        let text = fs::read_to_string(dir.path().join("controller-episodes.log")).unwrap();
        assert!(text.contains("[RECORDING] dataset_episode=9 "));
        assert!(text.contains("[RECORDING] dataset_episode=0 "));
    }

    #[test]
    fn resumed_episode_number_ignores_prior_recording_attempt_gaps() {
        let dir = tempfile::tempdir().unwrap();
        let root = dir.path().join("dataset");
        persist(&root, 7, 0);
        persist(&root, 8, 1);
        let mut feedback = EpisodeProgress::new(dir.path()).unwrap();
        feedback.track_dataset(root).unwrap();
        let now = Instant::now();
        start(&mut feedback, 9, now);
        feedback.control(ControlEvent::EpisodeDiscard { episode_index: 9 }, now);
        start(&mut feedback, 10, now);
        let text = fs::read_to_string(dir.path().join("controller-episodes.log")).unwrap();
        assert!(text.contains("[RECORDING] dataset_episode=2 recording_attempt=9"));
        assert!(text.contains("[RECORDING] dataset_episode=2 recording_attempt=10"));
    }

    #[test]
    fn actual_saved_mapping_wins_and_late_failure_keeps_its_own_number() {
        let dir = tempfile::tempdir().unwrap();
        let root = dir.path().join("dataset");
        let mut feedback = EpisodeProgress::new(dir.path()).unwrap();
        feedback.track_dataset(root.clone()).unwrap();
        let now = Instant::now();
        start(&mut feedback, 100, now);
        feedback.control(ControlEvent::EpisodeKeep { episode_index: 100 }, now);
        start(&mut feedback, 101, now);
        // A late failure belongs to the previous attempt, not the current one.
        feedback.dropped(&EpisodeDropped {
            episode_index: 100,
            reason: FixedString64::new("stage_error"),
        });
        feedback.control(ControlEvent::EpisodeKeep { episode_index: 101 }, now);
        persist(&root, 101, 0);
        feedback.stored(&EpisodeStored {
            episode_index: 101,
            dataset_episode_index: 0,
            output_path: FixedString256::new(root.to_str().unwrap()),
        });
        start(&mut feedback, 102, now);
        let text = fs::read_to_string(dir.path().join("controller-episodes.log")).unwrap();
        assert!(text.contains("[NOT SAVED] dataset_episode=0 "));
        assert!(text.contains("[SAVED] dataset_episode=0 "));
        assert_eq!(text.matches("[RECORDING] dataset_episode=1 ").count(), 2);
    }

    #[test]
    fn save_receipt_reports_the_number_assigned_by_storage() {
        let dir = tempfile::tempdir().unwrap();
        let root = dir.path().join("dataset");
        let mut feedback = EpisodeProgress::new(dir.path()).unwrap();
        feedback.track_dataset(root.clone()).unwrap();
        start(&mut feedback, 8, Instant::now());
        feedback.stored(&EpisodeStored {
            episode_index: 8,
            dataset_episode_index: 4,
            output_path: FixedString256::new(root.to_str().unwrap()),
        });
        let text = fs::read_to_string(dir.path().join("controller-episodes.log")).unwrap();
        assert!(text.contains("[SAVED] dataset_episode=4 recording_attempt=8 output="));
    }

    #[test]
    fn keep_is_not_reported_saved_and_wait_is_visible_until_real_receipt() {
        let dir = tempfile::tempdir().unwrap();
        let mut feedback = EpisodeProgress::new(dir.path()).unwrap();
        let now = Instant::now();
        feedback.control(
            ControlEvent::RecordingStart {
                episode_index: 0,
                controller_ts_us: 100,
            },
            now,
        );
        feedback.control(
            ControlEvent::RecordingStop {
                episode_index: 0,
                controller_ts_us: 200,
            },
            now,
        );
        feedback.control(ControlEvent::EpisodeKeep { episode_index: 0 }, now);
        let path = dir.path().join("controller-episodes.log");
        let text = fs::read_to_string(&path).unwrap();
        assert!(
            text.contains("[RECORDING]") && text.contains("[PENDING]") && text.contains("[SAVING]")
        );
        assert!(!text.contains("[SAVED]"));
        feedback.check_waiting(now + Duration::from_secs(9));
        assert!(!fs::read_to_string(&path).unwrap().contains("after 10s"));
        feedback.check_waiting(now + Duration::from_secs(10));
        feedback.check_waiting(now + Duration::from_secs(30));
        assert_eq!(
            fs::read_to_string(&path)
                .unwrap()
                .matches("after 10s")
                .count(),
            1
        );
        feedback.stored(&EpisodeStored {
            episode_index: 0,
            dataset_episode_index: 0,
            output_path: FixedString256::new("/test/output"),
        });
        feedback.report_unfinished();
        let text = fs::read_to_string(path).unwrap();
        assert!(text.contains("[SAVED] episode=0 output=/test/output"));
        assert!(!text.contains("[UNCONFIRMED]"));
        assert!(feedback.awaiting.is_empty());
    }

    #[test]
    fn dropped_and_discarded_saves_do_not_warn_or_claim_success() {
        let dir = tempfile::tempdir().unwrap();
        let mut feedback = EpisodeProgress::new(dir.path()).unwrap();
        let now = Instant::now();
        feedback.control(ControlEvent::EpisodeKeep { episode_index: 0 }, now);
        feedback.dropped(&EpisodeDropped {
            episode_index: 0,
            reason: FixedString64::new("stage_error"),
        });
        feedback.control(ControlEvent::EpisodeKeep { episode_index: 1 }, now);
        feedback.control(ControlEvent::EpisodeDiscard { episode_index: 1 }, now);
        feedback.check_waiting(now + Duration::from_secs(20));
        feedback.report_unfinished();
        let text = fs::read_to_string(dir.path().join("controller-episodes.log")).unwrap();
        assert!(text.contains("[NOT SAVED] episode=0 assembler_reason=stage_error"));
        assert!(text.contains("[DISCARDED] episode=1"));
        assert!(!text.contains("after 10s") && !text.contains("[SAVED]"));
    }

    #[test]
    fn shutdown_reports_each_unconfirmed_request_and_log_is_appended() {
        let dir = tempfile::tempdir().unwrap();
        for index in 0..2 {
            let mut feedback = EpisodeProgress::new(dir.path()).unwrap();
            feedback.control(
                ControlEvent::EpisodeKeep {
                    episode_index: index,
                },
                Instant::now(),
            );
            feedback.report_unfinished();
        }
        let text = fs::read_to_string(dir.path().join("controller-episodes.log")).unwrap();
        assert_eq!(text.matches("[UNCONFIRMED]").count(), 2);
        assert!(!text.contains("[SAVED]"));
    }
}
