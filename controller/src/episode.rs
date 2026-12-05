use rollio_types::messages::{ControlEvent, EpisodeCommand, EpisodeState, EpisodeStatus};
use std::collections::BTreeSet;
use std::time::{Instant, SystemTime, UNIX_EPOCH};

#[derive(Debug, Clone)]
pub struct EpisodeLifecycle {
    state: EpisodeState,
    episode_count: u32,
    next_episode_index: u32,
    recording_started_at: Option<Instant>,
    pending_elapsed_ms: u64,
    stored_episode_indices: BTreeSet<u32>,
    removed_episode_indices: BTreeSet<u32>,
}

impl Default for EpisodeLifecycle {
    fn default() -> Self {
        Self {
            state: EpisodeState::Idle,
            episode_count: 0,
            next_episode_index: 0,
            recording_started_at: None,
            pending_elapsed_ms: 0,
            stored_episode_indices: BTreeSet::new(),
            removed_episode_indices: BTreeSet::new(),
        }
    }
}

impl EpisodeLifecycle {
    pub fn state(&self) -> EpisodeState {
        self.state
    }

    pub fn next_episode_index(&self) -> u32 {
        self.next_episode_index
    }

    pub fn status(&self, now: Instant) -> EpisodeStatus {
        EpisodeStatus {
            state: self.state,
            episode_count: self.episode_count,
            elapsed_ms: self.elapsed_ms(now),
        }
    }

    /// After probing an on-disk dataset, align the in-memory counters so new
    /// recordings continue past the last stored episode instead of restarting
    /// at index 0 (which would overwrite merged LeRobot shards).
    pub fn resume_from_prior_recordings(
        &mut self,
        next_episode_index: u32,
        prior_stored_episode_count: u32,
    ) {
        self.next_episode_index = next_episode_index;
        self.episode_count = prior_stored_episode_count;
    }

    pub fn record_episode_stored(&mut self, episode_index: u32) -> bool {
        if episode_index >= self.next_episode_index {
            return false;
        }
        if !self.stored_episode_indices.insert(episode_index) {
            return false;
        }
        self.episode_count = self.episode_count.saturating_add(1);
        true
    }

    pub(crate) fn record_episode_removed(&mut self, episode_index: u32) {
        if self.stored_episode_indices.contains(&episode_index)
            && self.removed_episode_indices.insert(episode_index)
        {
            self.episode_count = self.episode_count.saturating_sub(1);
        }
    }

    /// Apply a UI command to the FSM and return every event the
    /// transition produced.
    ///
    /// Two-button model — `Trigger` advances the FSM one step
    /// (Idle→Recording→Pending→Idle); `Abort` rewinds the in-flight
    /// episode (Recording or Pending → Idle, discarding any data).
    /// The only multi-event case is `Recording + Abort`, which fires
    /// the same `RecordingStop` + `EpisodeDiscard` pair an operator
    /// would produce manually under the old four-button model. The
    /// `Idle + Abort` no-op returns an empty vec so callers can treat
    /// it uniformly without special-casing.
    pub fn handle_command(&mut self, command: EpisodeCommand, now: Instant) -> Vec<ControlEvent> {
        use EpisodeCommand::*;
        use EpisodeState::*;
        match (self.state, command) {
            (Recording, Stop) => vec![self.stop_recording(now)],
            (Idle | Pending, Stop) => vec![],
            (Idle, Trigger) => vec![self.start_recording(now)],
            (Recording, Trigger) => vec![self.stop_recording(now)],
            (Pending, Trigger) => vec![self.keep_pending()],
            (Idle, Abort) => vec![],
            (Recording, Abort) => vec![self.stop_recording(now), self.discard_pending()],
            (Pending, Abort) => vec![self.discard_pending()],
        }
    }

    fn start_recording(&mut self, now: Instant) -> ControlEvent {
        self.state = EpisodeState::Recording;
        self.recording_started_at = Some(now);
        self.pending_elapsed_ms = 0;
        ControlEvent::RecordingStart {
            episode_index: self.next_episode_index,
            controller_ts_us: controller_now_us(),
        }
    }

    fn stop_recording(&mut self, now: Instant) -> ControlEvent {
        self.state = EpisodeState::Pending;
        self.pending_elapsed_ms = self.elapsed_ms(now);
        self.recording_started_at = None;
        ControlEvent::RecordingStop {
            episode_index: self.next_episode_index,
            controller_ts_us: controller_now_us(),
        }
    }

    fn keep_pending(&mut self) -> ControlEvent {
        let episode_index = self.consume_pending_index();
        ControlEvent::EpisodeKeep { episode_index }
    }

    fn discard_pending(&mut self) -> ControlEvent {
        let episode_index = self.consume_pending_index();
        ControlEvent::EpisodeDiscard { episode_index }
    }

    fn consume_pending_index(&mut self) -> u32 {
        self.state = EpisodeState::Idle;
        let episode_index = self.next_episode_index;
        self.next_episode_index = self.next_episode_index.saturating_add(1);
        self.pending_elapsed_ms = 0;
        episode_index
    }

    fn elapsed_ms(&self, now: Instant) -> u64 {
        match self.state {
            EpisodeState::Idle => 0,
            EpisodeState::Recording => self
                .recording_started_at
                .map(|started_at| now.saturating_duration_since(started_at).as_millis() as u64)
                .unwrap_or(0),
            EpisodeState::Pending => self.pending_elapsed_ms,
        }
    }
}

/// Returns the controller's wall-clock timestamp in UNIX-epoch microseconds.
///
/// Used as the `controller_ts_us` anchor on `ControlEvent::RecordingStart` /
/// `RecordingStop` so every downstream subscriber (encoder, `rollio-episode-lerobot`)
/// references the *same* moment instead of stamping their own clock on
/// receipt.
fn controller_now_us() -> u64 {
    SystemTime::now()
        .duration_since(UNIX_EPOCH)
        .unwrap_or_default()
        .as_micros() as u64
}

#[cfg(test)]
mod tests {
    use super::*;
    use std::time::Duration;

    fn step(
        lifecycle: &mut EpisodeLifecycle,
        command: EpisodeCommand,
        now: Instant,
    ) -> Vec<ControlEvent> {
        lifecycle.handle_command(command, now)
    }

    #[test]
    fn stop_is_idempotent_and_never_starts_or_keeps() {
        let mut lifecycle = EpisodeLifecycle::default();
        let now = Instant::now();
        assert!(lifecycle
            .handle_command(EpisodeCommand::Stop, now)
            .is_empty());
        lifecycle.handle_command(EpisodeCommand::Trigger, now);
        let events = lifecycle.handle_command(EpisodeCommand::Stop, now);
        assert!(matches!(
            events.as_slice(),
            [ControlEvent::RecordingStop { .. }]
        ));
        assert_eq!(lifecycle.state(), EpisodeState::Pending);
        assert!(lifecycle
            .handle_command(EpisodeCommand::Stop, now)
            .is_empty());
        assert_eq!(lifecycle.state(), EpisodeState::Pending);
    }

    #[test]
    fn idle_trigger_enters_recording() {
        let now = Instant::now();
        let mut lifecycle = EpisodeLifecycle::default();
        let events = step(&mut lifecycle, EpisodeCommand::Trigger, now);
        assert_eq!(lifecycle.state(), EpisodeState::Recording);
        assert!(matches!(
            events.as_slice(),
            [ControlEvent::RecordingStart {
                episode_index: 0,
                controller_ts_us,
            }] if *controller_ts_us > 0
        ));
    }

    #[test]
    fn recording_trigger_enters_pending() {
        let now = Instant::now();
        let mut lifecycle = EpisodeLifecycle::default();
        step(&mut lifecycle, EpisodeCommand::Trigger, now);
        let events = step(
            &mut lifecycle,
            EpisodeCommand::Trigger,
            now + Duration::from_secs(2),
        );
        assert_eq!(lifecycle.state(), EpisodeState::Pending);
        assert!(matches!(
            events.as_slice(),
            [ControlEvent::RecordingStop {
                episode_index: 0,
                controller_ts_us,
            }] if *controller_ts_us > 0
        ));
        assert_eq!(lifecycle.status(now).state, EpisodeState::Pending);
    }

    #[test]
    fn pending_trigger_keeps_episode() {
        let now = Instant::now();
        let mut lifecycle = EpisodeLifecycle::default();
        step(&mut lifecycle, EpisodeCommand::Trigger, now);
        step(
            &mut lifecycle,
            EpisodeCommand::Trigger,
            now + Duration::from_millis(50),
        );
        let events = step(
            &mut lifecycle,
            EpisodeCommand::Trigger,
            now + Duration::from_millis(75),
        );
        assert_eq!(lifecycle.state(), EpisodeState::Idle);
        assert_eq!(lifecycle.episode_count, 0);
        assert_eq!(events, vec![ControlEvent::EpisodeKeep { episode_index: 0 }]);
        assert!(lifecycle.record_episode_stored(0));
        assert_eq!(lifecycle.episode_count, 1);
    }

    #[test]
    fn idle_abort_is_noop() {
        let now = Instant::now();
        let mut lifecycle = EpisodeLifecycle::default();
        let events = step(&mut lifecycle, EpisodeCommand::Abort, now);
        assert!(events.is_empty());
        assert_eq!(lifecycle.state(), EpisodeState::Idle);
    }

    #[test]
    fn recording_abort_emits_stop_then_discard() {
        let now = Instant::now();
        let mut lifecycle = EpisodeLifecycle::default();
        step(&mut lifecycle, EpisodeCommand::Trigger, now);
        let events = step(
            &mut lifecycle,
            EpisodeCommand::Abort,
            now + Duration::from_millis(100),
        );
        assert_eq!(lifecycle.state(), EpisodeState::Idle);
        assert_eq!(lifecycle.episode_count, 0);
        assert!(matches!(
            events.as_slice(),
            [
                ControlEvent::RecordingStop {
                    episode_index: 0,
                    ..
                },
                ControlEvent::EpisodeDiscard { episode_index: 0 },
            ]
        ));
    }

    #[test]
    fn pending_abort_discards() {
        let now = Instant::now();
        let mut lifecycle = EpisodeLifecycle::default();
        step(&mut lifecycle, EpisodeCommand::Trigger, now);
        step(
            &mut lifecycle,
            EpisodeCommand::Trigger,
            now + Duration::from_millis(50),
        );
        let events = step(
            &mut lifecycle,
            EpisodeCommand::Abort,
            now + Duration::from_millis(75),
        );
        assert_eq!(lifecycle.state(), EpisodeState::Idle);
        assert_eq!(lifecycle.episode_count, 0);
        assert_eq!(
            events,
            vec![ControlEvent::EpisodeDiscard { episode_index: 0 }]
        );
    }

    #[test]
    fn rapid_trigger_sequence_counts_only_kept_episode() {
        let start = Instant::now();
        let mut lifecycle = EpisodeLifecycle::default();
        for offset_ms in [0, 20, 30, 40, 50] {
            step(
                &mut lifecycle,
                EpisodeCommand::Trigger,
                start + Duration::from_millis(offset_ms),
            );
        }
        // Sequence: trigger → recording, trigger → pending, trigger → idle(keep),
        // trigger → recording, trigger → pending. Now abort the pending one.
        let aborted = step(
            &mut lifecycle,
            EpisodeCommand::Abort,
            start + Duration::from_millis(60),
        );
        assert_eq!(
            aborted,
            vec![ControlEvent::EpisodeDiscard { episode_index: 1 }]
        );
        assert_eq!(lifecycle.state(), EpisodeState::Idle);
        assert!(lifecycle.record_episode_stored(0));
        assert_eq!(lifecycle.episode_count, 1);
        assert!(!lifecycle.record_episode_stored(0));
        lifecycle.record_episode_removed(0);
        lifecycle.record_episode_removed(0);
        assert_eq!(lifecycle.episode_count, 0);
        assert_eq!(lifecycle.next_episode_index, 2);
        assert!(!lifecycle.record_episode_stored(0));
    }

    #[test]
    fn record_episode_stored_ignores_unknown_episode_indices() {
        let mut lifecycle = EpisodeLifecycle::default();
        assert!(!lifecycle.record_episode_stored(0));
    }

    #[test]
    fn resume_from_prior_recordings_advances_next_index() {
        let now = Instant::now();
        let mut lifecycle = EpisodeLifecycle::default();
        lifecycle.resume_from_prior_recordings(7, 7);
        let events = step(&mut lifecycle, EpisodeCommand::Trigger, now);
        assert!(matches!(
            events.as_slice(),
            [ControlEvent::RecordingStart {
                episode_index: 7,
                ..
            }]
        ));
    }
}
