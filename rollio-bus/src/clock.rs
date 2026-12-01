//! Device timestamp → UNIX-epoch conversion for foreign monotonic clocks.
//!
//! Some drivers receive sample timestamps stamped against a *monotonic* clock
//! that is **not** the recording host's `CLOCK_MONOTONIC` — e.g. the Cora/airbot
//! producer stamps `sensor_msgs` headers against its own steady clock, whose
//! origin differs from this host's boot clock by an arbitrary (and observed:
//! multi-second) constant. Recording those values verbatim lands the episode's
//! start time decades in the past; converting them with the *host's*
//! `(unix - CLOCK_MONOTONIC)` offset still leaves a constant skew (the gap
//! between the two machines' monotonic origins), so cross-modality alignment
//! against wall-clock channels (IMU, cameras) breaks.
//!
//! [`DeviceClockOffset`] sidesteps the unknown origin by anchoring against the
//! device's *own* timestamps: at the first received sample it records
//! `offset = SystemTime::now() - device_ts`, then applies that offset to every
//! sample. This pins the first sample to its host receipt time (off from truth
//! only by that one sample's transport latency, ~ms) while preserving the
//! stream's internal sample-to-sample deltas exactly. Over an episode the
//! host-vs-device oscillator drift is ppm-scale and negligible.
//!
//! Crucially, the anchor is only valid if the host wall clock itself is
//! trustworthy at anchor time. On embedded boards the system clock boots at a
//! placeholder epoch (~2000-01-01) and is only stepped to real time once
//! `systemd-timesyncd`/NTP syncs, seconds-to-minutes after boot. Since device
//! processes are launched at boot (before sync), a naive first-sample anchor
//! freezes `offset = (2000+uptime) - device_ts`, i.e. ~26 years wrong, for the
//! whole session — NTP stepping the clock afterwards cannot unfreeze it.
//! [`DeviceClockOffset::observe`] therefore *refuses to anchor* until the wall
//! clock reads at least [`SANE_EPOCH_FLOOR_US`]; callers drop pre-anchor samples
//! (which are pre-recording anyway — recording starts on operator command, well
//! after boot/sync).

use std::time::{SystemTime, UNIX_EPOCH};

/// Heuristic threshold separating monotonic microseconds (small — seconds since
/// some boot/process origin) from UNIX-epoch microseconds. `1e15 µs` ≈ year
/// 2001; any wall-clock value is far above it and any plausible uptime far
/// below, so timestamps that already look like epoch are passed through
/// unchanged (keeps the conversion safe if a future firmware stamps wall time).
const EPOCH_PLAUSIBLE_US: u64 = 1_000_000_000_000_000;

/// Wall-clock floor below which `SystemTime::now()` is presumed un-synced
/// (pre-NTP boot). `2025-01-01T00:00:00Z` in epoch µs. [`DeviceClockOffset`]
/// refuses to anchor an offset while the host clock reads below this, so the
/// gross "boot at ~2000-epoch" window can never bake a multi-decade offset.
const SANE_EPOCH_FLOOR_US: u64 = 1_735_689_600_000_000;

/// Maps a device's monotonic timestamps onto UNIX-epoch microseconds by
/// anchoring against the device clock itself (see module docs).
#[derive(Debug, Default)]
pub struct DeviceClockOffset {
    /// `unix_now - device_ts` captured at the first observed sample. `None`
    /// until the first [`observe`](Self::observe).
    offset_us: Option<i128>,
    /// Set once the clock-floor rejection has been logged, so the silent-drop
    /// warning is emitted exactly once per offset instead of per dropped sample.
    warned_clock_floor: bool,
}

impl DeviceClockOffset {
    /// New, un-anchored. The offset is fixed on the first [`observe`].
    pub fn new() -> Self {
        Self::default()
    }

    /// Anchor the offset against a freshly-received `device_ts_us` if not yet
    /// anchored. Call with every incoming sample's raw device timestamp before
    /// [`to_unix_us`](Self::to_unix_us); only the first call (per anchor) reads
    /// the wall clock, so this is cheap on the hot path.
    ///
    /// Returns `true` once the offset is anchored (now or previously), and
    /// `false` while still waiting for a trustworthy wall clock (see
    /// [`SANE_EPOCH_FLOOR_US`]). Callers MUST gate [`to_unix_us`](Self::to_unix_us)
    /// on a `true` return (or [`is_anchored`](Self::is_anchored)) and drop the
    /// sample otherwise — converting before anchoring would emit a
    /// pre-sync (decades-wrong) timestamp.
    ///
    /// Values that already look like epoch anchor to a zero offset, so
    /// [`to_unix_us`](Self::to_unix_us) passes them through unchanged.
    #[must_use]
    pub fn observe(&mut self, device_ts_us: u64) -> bool {
        let unix_us = SystemTime::now()
            .duration_since(UNIX_EPOCH)
            .map(|d| d.as_micros() as u64)
            .unwrap_or(0);
        let anchored = self.observe_with_now(device_ts_us, unix_us);
        // `observe_with_now` only returns false on the clock-floor guard, so a
        // false here means the host clock is pre-2025 and every sample is being
        // dropped. Surface that once instead of failing silently.
        if !anchored && self.note_clock_floor_rejection() {
            eprintln!(
                "rollio: ERROR — system clock reads before {} (epoch µs); it is not NTP-synced. \
                 Sensor samples are being DROPPED until the clock is corrected (anchoring a \
                 device offset against a boot-time clock would bake a decades-wrong timestamp). \
                 Fix the clock (NTP, or `date -s <correct-time>`) and restart collect. \
                 (logged once)",
                SANE_EPOCH_FLOOR_US
            );
        }
        anchored
    }

    /// Record a clock-floor rejection. Returns `true` the first time (so the
    /// caller logs the silent-drop warning once) and `false` afterwards.
    fn note_clock_floor_rejection(&mut self) -> bool {
        let first = !self.warned_clock_floor;
        self.warned_clock_floor = true;
        first
    }

    /// [`observe`](Self::observe) with the wall clock injected, for testing the
    /// pre-sync guard deterministically.
    #[must_use]
    fn observe_with_now(&mut self, device_ts_us: u64, unix_now_us: u64) -> bool {
        if self.offset_us.is_some() {
            return true;
        }
        if device_ts_us >= EPOCH_PLAUSIBLE_US {
            self.offset_us = Some(0);
            return true;
        }
        if unix_now_us < SANE_EPOCH_FLOOR_US {
            // Host clock not yet NTP-synced — refuse to bake a garbage offset.
            return false;
        }
        self.offset_us = Some(unix_now_us as i128 - device_ts_us as i128);
        true
    }

    /// True once an offset has been anchored.
    #[inline]
    pub fn is_anchored(&self) -> bool {
        self.offset_us.is_some()
    }

    /// Convert a device timestamp to UNIX-epoch microseconds using the anchored
    /// offset. Values that already look like epoch are returned unchanged. If
    /// called before any [`observe`](Self::observe) (offset still `None`), the
    /// value is returned unchanged rather than guessed.
    pub fn to_unix_us(&self, device_ts_us: u64) -> u64 {
        if device_ts_us >= EPOCH_PLAUSIBLE_US {
            return device_ts_us;
        }
        match self.offset_us {
            Some(off) => ((device_ts_us as i128) + off).max(0) as u64,
            None => device_ts_us,
        }
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    // A synced wall clock (~2026), well above the floor, for the happy-path tests.
    const SYNCED_NOW_US: u64 = 1_780_470_881_897_776;

    #[test]
    fn epoch_values_pass_through_unchanged() {
        let mut off = DeviceClockOffset::new();
        let epoch_us = 1_780_470_881_897_776; // ~2026 in epoch µs
        assert!(off.observe_with_now(epoch_us, SYNCED_NOW_US));
        assert_eq!(off.to_unix_us(epoch_us), epoch_us);
    }

    #[test]
    fn first_sample_anchors_to_wall_clock() {
        let mut off = DeviceClockOffset::new();
        // Foreign-monotonic stamp (seconds since some other origin).
        let anchor = 2_040_726_749_u64;
        assert!(off.observe_with_now(anchor, SYNCED_NOW_US));
        // First sample maps to ~now (post-2001 epoch range).
        assert!(off.to_unix_us(anchor) >= EPOCH_PLAUSIBLE_US);
    }

    #[test]
    fn intra_stream_deltas_are_preserved() {
        let mut off = DeviceClockOffset::new();
        let t0 = 2_040_726_749_u64;
        assert!(off.observe_with_now(t0, SYNCED_NOW_US));
        let base = off.to_unix_us(t0);
        // 4 ms later in device time → exactly 4 ms later in epoch time.
        assert_eq!(off.to_unix_us(t0 + 4_000) - base, 4_000);
    }

    #[test]
    fn observe_only_anchors_once() {
        let mut off = DeviceClockOffset::new();
        assert!(off.observe_with_now(1_000_000, SYNCED_NOW_US));
        let base = off.to_unix_us(1_000_000);
        // A later (larger) observe must NOT re-anchor / shift the baseline.
        assert!(off.observe_with_now(9_000_000, SYNCED_NOW_US));
        assert_eq!(off.to_unix_us(1_000_000), base);
    }

    #[test]
    fn unanchored_passes_through() {
        let off = DeviceClockOffset::new();
        assert_eq!(off.to_unix_us(2_040_726_749), 2_040_726_749);
    }

    #[test]
    fn clock_floor_rejection_warns_once() {
        let mut off = DeviceClockOffset::new();
        // First rejection should signal "log it"; every subsequent one stays
        // quiet so a flood of dropped samples logs exactly one error.
        assert!(off.note_clock_floor_rejection());
        assert!(!off.note_clock_floor_rejection());
        assert!(!off.note_clock_floor_rejection());
    }

    #[test]
    fn refuses_anchor_before_sane_epoch() {
        let mut off = DeviceClockOffset::new();
        let device_ts = 2_040_726_749_u64; // monotonic uptime-ish
                                           // Pre-NTP boot: wall clock still ~2000-01-01 + uptime → must NOT anchor.
        let pre_sync_now = 946_687_178_738_134_u64;
        assert!(!off.observe_with_now(device_ts, pre_sync_now));
        assert!(!off.is_anchored());
        // Pass-through guard: never emit the garbage anchor.
        assert_eq!(off.to_unix_us(device_ts), device_ts);
        // Once NTP steps the clock, the next observe anchors correctly.
        assert!(off.observe_with_now(device_ts, SYNCED_NOW_US));
        assert!(off.is_anchored());
        assert!(off.to_unix_us(device_ts) >= EPOCH_PLAUSIBLE_US);
    }
}
