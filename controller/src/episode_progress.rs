//! User-visible lifecycle feedback. A Keep request is never a saved receipt.
use rollio_types::messages::{ControlEvent, EpisodeDropped, EpisodeStored};
use std::collections::BTreeMap;
use std::fs::{self, File, OpenOptions};
use std::io::{self, Write};
use std::path::Path;
use std::time::{Duration, Instant, SystemTime, UNIX_EPOCH};

const SAVE_WARNING_AFTER: Duration = Duration::from_secs(10);

pub(crate) struct EpisodeProgress {
    log: Option<File>,
    awaiting: BTreeMap<u32, (Instant, bool)>,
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
        })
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
                self.report(format!("[RECORDING] episode={episode_index} start_us={controller_ts_us}; X stops recording"));
            }
            ControlEvent::RecordingStop {
                episode_index,
                controller_ts_us,
            } => {
                self.report(format!("[PENDING] episode={episode_index} stop_us={controller_ts_us}; recording stopped; X confirms save"));
            }
            ControlEvent::EpisodeKeep { episode_index } => {
                self.awaiting.entry(episode_index).or_insert((now, false));
                self.report(format!("[SAVING] episode={episode_index}; save requested; waiting for storage confirmation"));
            }
            ControlEvent::EpisodeDiscard { episode_index } => {
                self.awaiting.remove(&episode_index);
                self.report(format!("[DISCARDED] episode={episode_index}"));
            }
            _ => {}
        }
    }

    pub(crate) fn stored(&mut self, event: &EpisodeStored) {
        self.awaiting.remove(&event.episode_index);
        self.report(format!(
            "[SAVED] episode={} output={}",
            event.episode_index,
            event.output_path.as_str()
        ));
    }

    pub(crate) fn dropped(&mut self, event: &EpisodeDropped) {
        self.awaiting.remove(&event.episode_index);
        self.report(format!(
            "[NOT SAVED] episode={} assembler_reason={}; inspect assembler.log",
            event.episode_index,
            event.reason.as_str()
        ));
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
            self.report(format!("[SAVING] episode={index}; no storage confirmation after 10s; save not yet confirmed; inspect assembler.log and storage.log"));
        }
    }

    pub(crate) fn report_unfinished(&mut self) {
        for index in self.awaiting.keys().copied().collect::<Vec<_>>() {
            self.report(format!("[UNCONFIRMED] episode={index}; shutdown started before storage confirmation; preserve staging data and logs"));
        }
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use rollio_types::messages::{FixedString256, FixedString64};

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
