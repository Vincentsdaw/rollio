//! Pure decision logic for button-cora (ported from clapper). No I/O.
//!
//! Delayed-send double-click detection: on the first release, enter Armed
//! state and start a timer. If a second release arrives within the window
//! → emit Abort immediately. If the timer expires without a second release
//! → emit Trigger. This means Trigger has up to `double_click_window` of
//! latency, which is acceptable for episode control (the controller
//! timestamps the actual recording boundary, not the UI).

use std::collections::HashMap;
use std::time::{Duration, Instant};

use rollio_types::messages::EpisodeCommand;

/// Per-topic rising/falling edge detector — filters duplicate Bool samples
/// that some publishers emit at their nominal rate.
#[derive(Debug, Default, Clone, Copy)]
pub struct EdgeDetector {
    last: Option<bool>,
}

impl EdgeDetector {
    /// `Some(true)` on 0→1, `Some(false)` on 1→0, `None` otherwise.
    pub fn update(&mut self, raw: bool) -> Option<bool> {
        match self.last {
            None => {
                self.last = Some(raw);
                None
            }
            Some(prev) if prev == raw => None,
            Some(_) => {
                self.last = Some(raw);
                Some(raw)
            }
        }
    }
}

/// Result of processing a release or a tick.
pub enum ClapperEvent {
    /// Emit this command immediately.
    Emit(EpisodeCommand),
    /// Topic entered Armed state; caller must schedule a timer for
    /// `double_click_window` from now.
    ScheduleTimer,
}

/// Double-click detection state machine.
///
/// Per-topic states: Idle → Armed (on first release) → back to Idle.
/// - Armed + timer expires → Trigger
/// - Armed + second release within window → Abort
#[derive(Debug, Clone)]
pub struct ClapperState {
    armed: HashMap<u32, Instant>,
    has_press: HashMap<u32, ()>,
    double_click_window: Duration,
}

impl ClapperState {
    pub fn new(double_click_window: Duration) -> Self {
        Self {
            armed: HashMap::new(),
            has_press: HashMap::new(),
            double_click_window,
        }
    }

    /// Called on every edge (rising or falling). Only falling edges
    /// (release) drive the FSM; rising edges just record that a press
    /// happened so we can require a matching press before accepting a
    /// release.
    pub fn on_edge(&mut self, topic_id: u32, pressed: bool, now: Instant) -> Option<ClapperEvent> {
        if pressed {
            self.has_press.insert(topic_id, ());
            return None;
        }
        // Falling edge — only accept if a matching press was seen.
        self.has_press.remove(&topic_id)?;
        self.on_release(topic_id, now)
    }

    fn on_release(&mut self, topic_id: u32, now: Instant) -> Option<ClapperEvent> {
        if let Some(first_release) = self.armed.remove(&topic_id) {
            let elapsed = now.saturating_duration_since(first_release);
            if elapsed < self.double_click_window {
                // Second release within window → double click → Abort.
                return Some(ClapperEvent::Emit(EpisodeCommand::Abort));
            }
            // Window already expired (shouldn't normally happen if tick
            // fires on time, but handle gracefully) — emit the pending
            // Trigger, then re-arm for this new release.
            self.armed.insert(topic_id, now);
            // Caller gets Trigger from the stale first click, plus a
            // new ScheduleTimer. We can only return one event, so emit
            // Trigger and let the next tick handle the new armed state.
            return Some(ClapperEvent::Emit(EpisodeCommand::Trigger));
        }
        // Not armed → first release → arm.
        self.armed.insert(topic_id, now);
        Some(ClapperEvent::ScheduleTimer)
    }

    /// Called when the timer for `topic_id` expires. If the topic is
    /// still armed (no second release arrived), emit Trigger.
    pub fn tick(&mut self, topic_id: u32, now: Instant) -> Option<EpisodeCommand> {
        let first_release = self.armed.get(&topic_id)?;
        let elapsed = now.saturating_duration_since(*first_release);
        if elapsed >= self.double_click_window {
            self.armed.remove(&topic_id);
            Some(EpisodeCommand::Trigger)
        } else {
            None
        }
    }

    /// Returns all topic IDs currently in Armed state (for the main
    /// loop to know which timers are pending).
    pub fn armed_topics(&self) -> impl Iterator<Item = u32> + '_ {
        self.armed.keys().copied()
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    const WINDOW: Duration = Duration::from_millis(1000);

    #[test]
    fn edge_detector_suppresses_first_sample_and_repeats() {
        let mut det = EdgeDetector::default();
        assert_eq!(det.update(false), None);
        assert_eq!(det.update(false), None);
        assert_eq!(det.update(true), Some(true));
        assert_eq!(det.update(true), None);
        assert_eq!(det.update(false), Some(false));
    }

    #[test]
    fn single_click_arms_then_tick_emits_trigger() {
        let mut s = ClapperState::new(WINDOW);
        let t0 = Instant::now();
        // Press
        assert!(s.on_edge(0, true, t0).is_none());
        // Release → Armed
        let ev = s.on_edge(0, false, t0 + Duration::from_millis(100));
        assert!(matches!(ev, Some(ClapperEvent::ScheduleTimer)));
        // Timer fires after window
        let cmd = s.tick(0, t0 + Duration::from_millis(1100));
        assert_eq!(cmd, Some(EpisodeCommand::Trigger));
    }

    #[test]
    fn double_click_emits_abort_immediately() {
        let mut s = ClapperState::new(WINDOW);
        let t0 = Instant::now();
        // First click
        s.on_edge(0, true, t0);
        let ev = s.on_edge(0, false, t0 + Duration::from_millis(100));
        assert!(matches!(ev, Some(ClapperEvent::ScheduleTimer)));
        // Second click within window
        s.on_edge(0, true, t0 + Duration::from_millis(400));
        let ev = s.on_edge(0, false, t0 + Duration::from_millis(500));
        assert!(matches!(
            ev,
            Some(ClapperEvent::Emit(EpisodeCommand::Abort))
        ));
    }

    #[test]
    fn second_release_at_boundary_is_trigger_not_abort() {
        let mut s = ClapperState::new(WINDOW);
        let t0 = Instant::now();
        s.on_edge(0, true, t0);
        s.on_edge(0, false, t0 + Duration::from_millis(50));
        // Second release exactly at window boundary → NOT within window
        s.on_edge(0, true, t0 + Duration::from_millis(900));
        let ev = s.on_edge(0, false, t0 + Duration::from_millis(1050));
        // Window expired (1050 - 50 = 1000, not < 1000) → stale Trigger
        assert!(matches!(
            ev,
            Some(ClapperEvent::Emit(EpisodeCommand::Trigger))
        ));
    }

    #[test]
    fn release_without_press_emits_nothing() {
        let mut s = ClapperState::new(WINDOW);
        assert!(s.on_edge(0, false, Instant::now()).is_none());
    }

    #[test]
    fn tick_before_window_expires_does_nothing() {
        let mut s = ClapperState::new(WINDOW);
        let t0 = Instant::now();
        s.on_edge(0, true, t0);
        s.on_edge(0, false, t0 + Duration::from_millis(100));
        // Tick too early
        assert_eq!(s.tick(0, t0 + Duration::from_millis(500)), None);
        // Topic still armed
        assert_eq!(s.armed_topics().count(), 1);
    }

    #[test]
    fn multiple_topics_track_independently() {
        let mut s = ClapperState::new(WINDOW);
        let t0 = Instant::now();
        // Topic 0: single click
        s.on_edge(0, true, t0);
        s.on_edge(0, false, t0 + Duration::from_millis(50));
        // Topic 1: double click
        s.on_edge(1, true, t0 + Duration::from_millis(100));
        s.on_edge(1, false, t0 + Duration::from_millis(200));
        s.on_edge(1, true, t0 + Duration::from_millis(400));
        let ev = s.on_edge(1, false, t0 + Duration::from_millis(500));
        assert!(matches!(
            ev,
            Some(ClapperEvent::Emit(EpisodeCommand::Abort))
        ));
        // Topic 0 timer fires → Trigger
        assert_eq!(
            s.tick(0, t0 + Duration::from_millis(1100)),
            Some(EpisodeCommand::Trigger)
        );
    }
}
