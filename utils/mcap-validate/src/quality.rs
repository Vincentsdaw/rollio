use std::collections::{BTreeMap, BTreeSet};

use serde::Serialize;

use crate::fbs_discover::discover::Imu;
use crate::fbs_foxglove::foxglove::{CompressedVideo, Time};
use crate::mcap_scan::ScanResult;
use crate::spec::QualitySpec;

#[derive(Debug, Clone, Default)]
pub struct QualityChannelScan {
    pub topic: String,
    pub schema: Option<String>,
    pub encoding: String,
    pub count: u64,
    pub log_times_ns: Vec<u64>,
    pub embedded_times_ns: Vec<u64>,
    pub decode_errors: Vec<String>,
    pub non_monotonic: bool,
    pub monotonic_violations: Vec<MonotonicViolation>,
    pub log_time_timestamp_skew_count: u64,
    pub empty_payload_count: u64,
    pub frame_id: Option<String>,
    pub first_video_format: Option<String>,
    pub first_video_payload_len: Option<usize>,
    pub first_video_idr: Option<bool>,
    pub first_video_idr_applicable: bool,
    pub h264_frame_analysis: H264FrameAnalysisAccumulator,
}

impl QualityChannelScan {
    pub fn new(topic: String, schema: Option<String>, encoding: String) -> Self {
        Self {
            topic,
            schema,
            encoding,
            ..Self::default()
        }
    }

    pub fn is_camera(&self) -> bool {
        self.schema.as_deref() == Some("foxglove.CompressedVideo")
            || self.topic.starts_with("/camera/")
                && (self.topic.ends_with("/video") || self.topic.ends_with("/video_encoded"))
    }

    pub fn is_imu(&self) -> bool {
        self.schema.as_deref() == Some("discover.Imu") || self.topic.ends_with("/imu_accel_gyro")
    }
}

#[derive(Debug, Clone, Serialize)]
pub struct MonotonicViolation {
    /// Which timestamp series regressed: `log_time` or `embedded`.
    pub clock: String,
    /// 1-based index in that series (message order in the MCAP channel).
    pub message_index: usize,
    pub previous_ms: f64,
    pub current_ms: f64,
    pub backward_ms: f64,
}

#[derive(Debug, Clone, Default, Serialize)]
pub struct QualityReport {
    pub enabled: bool,
    pub expectation_source: String,
    pub groups: QualityGroups,
    pub metadata: MetadataQuality,
    pub counts: Vec<CountQuality>,
    pub timing: TimingQuality,
    pub videos: Vec<VideoQuality>,
    pub issues: Vec<String>,
    pub warnings: Vec<String>,
}

#[derive(Debug, Clone, Default, Serialize)]
pub struct QualityGroups {
    pub camera: QualityGroup,
    pub imu: QualityGroup,
}

#[derive(Debug, Clone, Default, Serialize)]
pub struct QualityGroup {
    pub channels: Vec<String>,
}

#[derive(Debug, Clone, Default, Serialize)]
pub struct MetadataQuality {
    pub records_present: Vec<String>,
    pub missing_episode_metadata: Vec<String>,
    pub missing_metadata_records: Vec<String>,
    pub malformed_records: Vec<String>,
}

#[derive(Debug, Clone, Serialize)]
pub struct CountQuality {
    pub group: String,
    pub channels: BTreeMap<String, u64>,
    pub min: u64,
    pub max: u64,
    pub allowed_delta: u64,
    pub ok: bool,
}

#[derive(Debug, Clone, Default, Serialize)]
pub struct TimingQuality {
    pub camera_phase: Option<PhaseQuality>,
    pub imu_phase: Option<PhaseQuality>,
    pub channel_periods: Vec<PeriodQuality>,
}

#[derive(Debug, Clone, Default, Serialize)]
pub struct PhaseQuality {
    pub method: String,
    pub compared_samples: usize,
    pub min_skew_ms: f64,
    pub p5_skew_ms: f64,
    pub median_skew_ms: f64,
    pub p95_skew_ms: f64,
    pub max_skew_ms: f64,
    pub mean_skew_ms: f64,
}

#[derive(Debug, Clone, Serialize)]
pub struct PeriodQuality {
    pub channel: String,
    pub interval_count: u64,
    pub min_ms: f64,
    pub p5_ms: f64,
    pub median_ms: f64,
    pub p95_ms: f64,
    pub max_ms: f64,
    #[serde(skip_serializing_if = "Option::is_none")]
    pub forward: Option<DirectionalPeriodStats>,
    #[serde(skip_serializing_if = "Option::is_none")]
    pub backward: Option<DirectionalPeriodStats>,
    pub large_gap_threshold_ms: f64,
    pub large_gap_factor: f64,
    pub large_gap_count: u64,
}

#[derive(Debug, Clone, Serialize)]
pub struct DirectionalPeriodStats {
    pub count: u64,
    pub min_ms: f64,
    pub median_ms: f64,
    pub p95_ms: f64,
    pub max_ms: f64,
}

#[derive(Debug, Clone, Serialize)]
pub struct VideoQuality {
    pub channel: String,
    pub format: Option<String>,
    pub first_payload_len: Option<usize>,
    pub first_frame_idr: Option<bool>,
    pub idr_applicable: bool,
    #[serde(skip_serializing_if = "Option::is_none")]
    pub h264_frame_analysis: Option<H264FrameAnalysisSummary>,
}

#[derive(Debug, Clone, Default)]
pub struct H264FrameAnalysisAccumulator {
    pub total: u64,
    pub idr_count: u64,
    pub inter_count: u64,
    pub unknown_count: u64,
    pub i_count: u64,
    last_idr_frame_index: Option<u64>,
    idr_intervals: Vec<u64>,
}

#[derive(Debug, Clone, Copy, PartialEq, Eq)]
enum H264FrameKind {
    Idr,
    Intra,
    P,
    B,
    Unknown,
}

#[derive(Debug, Clone, Copy, PartialEq, Eq)]
enum H264SliceKind {
    Idr,
    Intra,
    P,
    B,
    Unknown,
}

#[derive(Debug, Clone, Serialize)]
pub struct H264FrameAnalysisSummary {
    pub total_frames: u64,
    pub idr_count: u64,
    /// Non-IDR intra frames (NAL type 1, slice_type mod 5 == 2).
    pub i_count: u64,
    pub inter_count: u64,
    pub unknown_count: u64,
    pub pattern: String,
    #[serde(skip_serializing_if = "Option::is_none")]
    pub idr_interval_min: Option<u64>,
    #[serde(skip_serializing_if = "Option::is_none")]
    pub idr_interval_median: Option<u64>,
    #[serde(skip_serializing_if = "Option::is_none")]
    pub idr_interval_max: Option<u64>,
    pub idr_interval_gaps: u64,
    /// Inferred encoder GOP size: 1 for all-I, otherwise median spacing between IDRs.
    #[serde(skip_serializing_if = "Option::is_none")]
    pub gop_size: Option<u64>,
}

impl H264FrameAnalysisAccumulator {
    fn observe_frame(&mut self, bytes: &[u8]) {
        let frame_index = self.total;
        self.total += 1;
        match classify_h264_annexb(bytes) {
            H264FrameKind::Idr => {
                if let Some(last) = self.last_idr_frame_index {
                    self.idr_intervals.push(frame_index - last);
                }
                self.last_idr_frame_index = Some(frame_index);
                self.idr_count += 1;
            }
            H264FrameKind::Intra => self.i_count += 1,
            H264FrameKind::P | H264FrameKind::B => self.inter_count += 1,
            H264FrameKind::Unknown => self.unknown_count += 1,
        }
    }

    fn observe_unknown(&mut self) {
        self.total += 1;
        self.unknown_count += 1;
    }

    fn finalize(self) -> H264FrameAnalysisSummary {
        let pattern = if self.total == 0 {
            "empty".to_string()
        } else if self.unknown_count > 0 {
            "unknown".to_string()
        } else if self.inter_count == 0 && self.idr_count + self.i_count == self.total {
            if self.idr_count == self.total {
                "all-IDR".to_string()
            } else {
                "all-I".to_string()
            }
        } else if self.inter_count > 0 {
            "IPPP".to_string()
        } else {
            "unknown".to_string()
        };

        let (idr_interval_min, idr_interval_median, idr_interval_max) =
            if self.idr_intervals.is_empty() {
                (None, None, None)
            } else {
                let mut sorted = self.idr_intervals.clone();
                sorted.sort_unstable();
                let min = *sorted.first().unwrap();
                let max = *sorted.last().unwrap();
                let median = sorted[sorted.len() / 2];
                (Some(min), Some(median), Some(max))
            };

        let gop_size = infer_gop_size(&pattern, idr_interval_median, self.idr_count, self.total);

        H264FrameAnalysisSummary {
            total_frames: self.total,
            idr_count: self.idr_count,
            i_count: self.i_count,
            inter_count: self.inter_count,
            unknown_count: self.unknown_count,
            pattern,
            idr_interval_min,
            idr_interval_median,
            idr_interval_max,
            idr_interval_gaps: self.idr_intervals.len() as u64,
            gop_size,
        }
    }
}

fn infer_gop_size(
    pattern: &str,
    idr_interval_median: Option<u64>,
    idr_count: u64,
    total_frames: u64,
) -> Option<u64> {
    match pattern {
        "all-IDR" if total_frames > 0 => Some(1),
        "all-I" | "IPPP" => {
            idr_interval_median.or((idr_count <= 1 && total_frames > 0).then_some(total_frames))
        }
        _ => None,
    }
}

impl H264FrameAnalysisSummary {
    /// GOP structure label: `I` (all intra) or `IPPP` (contains P frames).
    pub fn gop_structure_label(&self) -> String {
        match self.pattern.as_str() {
            "all-IDR" | "all-I" => "I".to_string(),
            "IPPP" => "IPPP".to_string(),
            other => other.to_string(),
        }
    }

    pub fn frame_counts_label(&self) -> String {
        format!(
            "All/IDR/I/P/Unknown: {}/{}/{}/{}/{}",
            self.total_frames, self.idr_count, self.i_count, self.inter_count, self.unknown_count,
        )
    }

    pub fn idr_spacing_label(&self) -> String {
        if self.idr_interval_gaps == 0 {
            "IDR spacing: n/a".to_string()
        } else {
            format!(
                "IDR spacing: min={}, median={}, max={}",
                self.idr_interval_min.unwrap_or(0),
                self.idr_interval_median.unwrap_or(0),
                self.idr_interval_max.unwrap_or(0),
            )
        }
    }

    /// Number of measured gaps between consecutive IDR frames.
    pub fn idr_intervals_label(&self) -> String {
        format!("IDR intervals: {}", self.idr_interval_gaps)
    }
}

pub fn format_h264_frame_analysis_details(analysis: &H264FrameAnalysisSummary) -> Vec<String> {
    vec![
        analysis.gop_structure_label(),
        analysis.frame_counts_label(),
        analysis.idr_spacing_label(),
        analysis.idr_intervals_label(),
    ]
}

pub fn observe_message(channel: &mut QualityChannelScan, message: &mcap::Message<'_>) {
    match channel.schema.as_deref() {
        Some("foxglove.CompressedVideo") => observe_compressed_video(channel, message),
        Some("discover.Imu") => observe_imu(channel, message),
        _ => {
            channel.count += 1;
            push_times(channel, message.log_time, None);
        }
    }
}

pub fn validate(spec: &QualitySpec, scan: &ScanResult) -> QualityReport {
    let mut report = QualityReport {
        enabled: spec.enabled,
        expectation_source: expectation_source(scan),
        ..QualityReport::default()
    };
    if !spec.enabled {
        return report;
    }

    validate_metadata(spec, scan, &mut report);

    let camera_channels: Vec<&QualityChannelScan> = scan
        .quality_channels
        .values()
        .filter(|channel| channel.is_camera() && channel.count > 0)
        .collect();
    let imu_channels: Vec<&QualityChannelScan> = scan
        .quality_channels
        .values()
        .filter(|channel| channel.is_imu() && channel.count > 0)
        .collect();

    report.groups.camera.channels = camera_channels
        .iter()
        .map(|channel| channel.topic.clone())
        .collect();
    report.groups.imu.channels = imu_channels
        .iter()
        .map(|channel| channel.topic.clone())
        .collect();

    validate_count_group(
        "camera",
        &camera_channels,
        spec.counts.camera_delta,
        "camera frame count mismatch",
        &mut report,
    );
    validate_count_group(
        "imu",
        &imu_channels,
        spec.counts.imu_delta,
        "imu sample count mismatch",
        &mut report,
    );
    validate_channels(spec, &camera_channels, &imu_channels, &mut report);
    collect_timing(spec, &camera_channels, &imu_channels, &mut report);

    report
}

fn observe_compressed_video(channel: &mut QualityChannelScan, message: &mcap::Message<'_>) {
    channel.count += 1;
    let video = match flatbuffers::root::<CompressedVideo>(&message.data) {
        Ok(video) => video,
        Err(error) => {
            channel.decode_errors.push(format!(
                "{} decode error: {}",
                channel.topic,
                flatbuffer_error(error)
            ));
            push_times(channel, message.log_time, None);
            return;
        }
    };

    let embedded = video.timestamp().map(time_to_ns);
    push_times(channel, message.log_time, embedded);
    if channel.frame_id.is_none() {
        channel.frame_id = video.frame_id().map(str::to_string);
    }
    if channel.first_video_format.is_none() {
        channel.first_video_format = video.format().map(str::to_string);
    }
    let payload = video.data();
    if payload.is_none_or(|data| data.is_empty()) {
        channel.empty_payload_count += 1;
    }
    let format = video.format().unwrap_or("").to_ascii_lowercase();
    let bytes: Vec<u8> = payload
        .map(|data| data.iter().collect())
        .unwrap_or_default();
    if channel.first_video_payload_len.is_none() {
        channel.first_video_payload_len = Some(bytes.len());
        let idr = match format.as_str() {
            "h264" | "avc" => {
                channel.first_video_idr_applicable = true;
                Some(h264_annexb_has_idr(&bytes))
            }
            "h265" | "hevc" => {
                channel.first_video_idr_applicable = true;
                Some(h265_annexb_has_idr(&bytes))
            }
            _ => None,
        };
        channel.first_video_idr = idr;
    }
    if format == "h264" || format == "avc" {
        if bytes.is_empty() {
            channel.h264_frame_analysis.observe_unknown();
        } else {
            channel.h264_frame_analysis.observe_frame(&bytes);
        }
    }
}

fn observe_imu(channel: &mut QualityChannelScan, message: &mcap::Message<'_>) {
    channel.count += 1;
    let imu = match flatbuffers::root::<Imu>(&message.data) {
        Ok(imu) => imu,
        Err(error) => {
            channel.decode_errors.push(format!(
                "{} decode error: {}",
                channel.topic,
                flatbuffer_error(error)
            ));
            push_times(channel, message.log_time, None);
            return;
        }
    };
    let embedded = imu.timestamp().map(time_to_ns);
    push_times(channel, message.log_time, embedded);
    if channel.frame_id.is_none() {
        channel.frame_id = imu.frame_id().map(str::to_string);
    }
}

fn push_times(channel: &mut QualityChannelScan, log_time_ns: u64, embedded_time_ns: Option<u64>) {
    let log_message_index = channel.log_times_ns.len() + 1;
    if let Some(previous) = channel.log_times_ns.last() {
        if log_time_ns < *previous {
            channel.non_monotonic = true;
            record_monotonic_violation(
                channel,
                "log_time",
                log_message_index,
                *previous,
                log_time_ns,
            );
        }
    }
    if let (Some(previous), Some(current)) = (channel.embedded_times_ns.last(), embedded_time_ns) {
        let embedded_message_index = channel.embedded_times_ns.len() + 1;
        if current < *previous {
            channel.non_monotonic = true;
            record_monotonic_violation(
                channel,
                "embedded",
                embedded_message_index,
                *previous,
                current,
            );
        }
    }
    channel.log_times_ns.push(log_time_ns);
    if let Some(embedded) = embedded_time_ns {
        channel.embedded_times_ns.push(embedded);
    }
}

fn record_monotonic_violation(
    channel: &mut QualityChannelScan,
    clock: &str,
    message_index: usize,
    previous_ns: u64,
    current_ns: u64,
) {
    channel.monotonic_violations.push(MonotonicViolation {
        clock: clock.to_string(),
        message_index,
        previous_ms: ns_to_ms(previous_ns),
        current_ms: ns_to_ms(current_ns),
        backward_ms: ns_to_ms(previous_ns - current_ns),
    });
}

pub fn format_monotonic_violation_details(channel: &QualityChannelScan) -> Vec<String> {
    const MAX_SHOWN: usize = 10;
    if channel.monotonic_violations.is_empty() {
        return vec![format!(
            "channel {} timestamps are not monotonic",
            channel.topic
        )];
    }
    let mut lines = vec![format!(
        "{} backwards step(s) in channel `{}`:",
        channel.monotonic_violations.len(),
        channel.topic
    )];
    for violation in channel.monotonic_violations.iter().take(MAX_SHOWN) {
        lines.push(format!(
            "  message #{} {}: {:.3}ms -> {:.3}ms (backwards {:.3}ms)",
            violation.message_index,
            violation.clock,
            violation.previous_ms,
            violation.current_ms,
            violation.backward_ms
        ));
    }
    if channel.monotonic_violations.len() > MAX_SHOWN {
        lines.push(format!(
            "  ... and {} more backwards step(s)",
            channel.monotonic_violations.len() - MAX_SHOWN
        ));
    }
    lines
}

fn validate_metadata(spec: &QualitySpec, scan: &ScanResult, report: &mut QualityReport) {
    report.metadata.records_present = scan.metadata_records.keys().cloned().collect();

    let episode = scan.metadata_records.get("episode");
    for key in &spec.metadata.required_episode {
        if !episode.is_some_and(|record| record.contains_key(key)) {
            report.metadata.missing_episode_metadata.push(key.clone());
            report
                .issues
                .push(format!("missing required episode metadata: {key}"));
        }
    }
    for name in &spec.metadata.required_records {
        if !scan.metadata_records.contains_key(name) {
            report.metadata.missing_metadata_records.push(name.clone());
            report
                .issues
                .push(format!("missing required metadata record: {name}"));
        }
    }
    validate_json_metadata_record(scan, "camera_info", &["width", "height", "k", "d"], report);
    validate_json_metadata_record(
        scan,
        "tf_static",
        &[
            "parent_frame_id",
            "child_frame_id",
            "translation",
            "rotation",
        ],
        report,
    );
}

fn validate_json_metadata_record(
    scan: &ScanResult,
    record_name: &str,
    required_keys: &[&str],
    report: &mut QualityReport,
) {
    let Some(record) = scan.metadata_records.get(record_name) else {
        return;
    };
    for (key, value) in record {
        let parsed: serde_json::Value = match serde_json::from_str(value) {
            Ok(parsed) => parsed,
            Err(error) => {
                let issue =
                    format!("metadata record {record_name}/{key} is not valid JSON: {error}");
                report.metadata.malformed_records.push(issue.clone());
                report.issues.push(issue);
                continue;
            }
        };
        for required in required_keys {
            if parsed.get(*required).is_none() {
                let issue = format!("metadata record {record_name}/{key} missing field {required}");
                report.metadata.malformed_records.push(issue.clone());
                report.issues.push(issue);
            }
        }
    }
}

fn validate_count_group(
    group: &str,
    channels: &[&QualityChannelScan],
    allowed_delta: u64,
    issue_prefix: &str,
    report: &mut QualityReport,
) {
    if channels.is_empty() {
        return;
    }
    let mut counts = BTreeMap::new();
    for channel in channels {
        counts.insert(channel.topic.clone(), channel.count);
    }
    let min = counts.values().copied().min().unwrap_or(0);
    let max = counts.values().copied().max().unwrap_or(0);
    let ok = max.saturating_sub(min) <= allowed_delta;
    if !ok {
        report.issues.push(format!(
            "{issue_prefix}: min={min}, max={max}, allowed_delta={allowed_delta}"
        ));
    }
    report.counts.push(CountQuality {
        group: group.to_string(),
        channels: counts,
        min,
        max,
        allowed_delta,
        ok,
    });
}

fn validate_channels(
    spec: &QualitySpec,
    cameras: &[&QualityChannelScan],
    imus: &[&QualityChannelScan],
    report: &mut QualityReport,
) {
    for channel in cameras.iter().chain(imus.iter()) {
        for error in &channel.decode_errors {
            report.issues.push(error.clone());
        }
        if channel.non_monotonic {
            report.issues.push(format!(
                "channel {} timestamps are not monotonic ({} backwards step(s))",
                channel.topic,
                channel.monotonic_violations.len().max(1),
            ));
        }
        if channel.log_time_timestamp_skew_count > 0 {
            report.warnings.push(format!(
                "channel {} has {} log_time/timestamp skew samples above threshold",
                channel.topic, channel.log_time_timestamp_skew_count
            ));
        }
        if channel.empty_payload_count > 0 {
            report.issues.push(format!(
                "channel {} has {} empty payload messages",
                channel.topic, channel.empty_payload_count
            ));
        }
    }

    for channel in cameras {
        let h264_frame_analysis = if channel.h264_frame_analysis.total > 0 {
            Some(channel.h264_frame_analysis.clone().finalize())
        } else {
            None
        };
        let video = VideoQuality {
            channel: channel.topic.clone(),
            format: channel.first_video_format.clone(),
            first_payload_len: channel.first_video_payload_len,
            first_frame_idr: channel.first_video_idr,
            idr_applicable: channel.first_video_idr_applicable,
            h264_frame_analysis,
        };
        if spec.video.first_frame_must_be_idr
            && channel.first_video_idr_applicable
            && channel.first_video_idr != Some(true)
        {
            report
                .issues
                .push(format!("{} first video frame is not IDR", channel.topic));
        }
        report.videos.push(video);
    }
}

fn collect_timing(
    spec: &QualitySpec,
    cameras: &[&QualityChannelScan],
    imus: &[&QualityChannelScan],
    report: &mut QualityReport,
) {
    report.timing.camera_phase = phase_quality(cameras);
    if report
        .timing
        .camera_phase
        .as_ref()
        .is_some_and(|phase| phase.max_skew_ms > spec.timing_warnings.camera_phase_skew_ms)
    {
        report.warnings.push(format!(
            "camera phase skew {:.3}ms exceeds {:.3}ms",
            report.timing.camera_phase.as_ref().unwrap().max_skew_ms,
            spec.timing_warnings.camera_phase_skew_ms
        ));
    }
    report.timing.imu_phase = phase_quality(imus);
    if report
        .timing
        .imu_phase
        .as_ref()
        .is_some_and(|phase| phase.max_skew_ms > spec.timing_warnings.imu_phase_skew_ms)
    {
        report.warnings.push(format!(
            "imu phase skew {:.3}ms exceeds {:.3}ms",
            report.timing.imu_phase.as_ref().unwrap().max_skew_ms,
            spec.timing_warnings.imu_phase_skew_ms
        ));
    }

    let skew_threshold_ns = (spec.timing_warnings.log_time_timestamp_skew_ms * 1_000_000.0) as u64;
    for channel in cameras.iter().chain(imus.iter()) {
        for (log, embedded) in channel.log_times_ns.iter().zip(&channel.embedded_times_ns) {
            if log.abs_diff(*embedded) > skew_threshold_ns {
                // The scan model stores the aggregate count, but older scans may not
                // have had the threshold. Emit a direct warning here as a fallback.
                report.warnings.push(format!(
                    "channel {} log_time/timestamp skew {:.3}ms exceeds {:.3}ms",
                    channel.topic,
                    log.abs_diff(*embedded) as f64 / 1e6,
                    spec.timing_warnings.log_time_timestamp_skew_ms
                ));
                break;
            }
        }
        if let Some(period) = period_quality(channel, spec.timing_warnings.large_gap_factor) {
            if period.large_gap_count > 0 {
                report.warnings.push(format!(
                    "channel {} has {} large timestamp gaps (>{:.3}ms, median {:.3}ms, p95 {:.3}ms)",
                    channel.topic,
                    period.large_gap_count,
                    period.large_gap_threshold_ms,
                    period.median_ms,
                    period.p95_ms,
                ));
            }
            report.timing.channel_periods.push(period);
        }
    }
}

fn phase_quality(channels: &[&QualityChannelScan]) -> Option<PhaseQuality> {
    if channels.len() < 2 {
        return None;
    }
    let series: Vec<&[u64]> = channels
        .iter()
        .map(|channel| timestamp_series(channel))
        .collect();
    if series.iter().any(|times| times.is_empty()) {
        return None;
    }

    let overlap_start = series
        .iter()
        .filter_map(|times| times.first())
        .max()
        .copied()?;
    let overlap_end = series
        .iter()
        .filter_map(|times| times.last())
        .min()
        .copied()?;
    if overlap_start > overlap_end {
        return None;
    }

    let reference = series
        .iter()
        .max_by_key(|times| count_in_range(times, overlap_start, overlap_end))
        .copied()?;
    let start_idx = lower_bound(reference, overlap_start);
    let end_idx = upper_bound(reference, overlap_end);
    if start_idx >= end_idx {
        return None;
    }

    let mut skews: Vec<u64> = Vec::with_capacity(end_idx - start_idx);
    for reference_time in &reference[start_idx..end_idx] {
        let mut matched = Vec::with_capacity(series.len());
        for times in &series {
            matched.push(nearest_timestamp(times, *reference_time)?);
        }
        let min = matched.iter().min().copied().unwrap();
        let max = matched.iter().max().copied().unwrap();
        skews.push(max - min);
    }
    if skews.is_empty() {
        return None;
    }
    let compared_samples = skews.len();
    skews.sort_unstable();
    let min = *skews.first().unwrap();
    let p5_idx = ((skews.len() as f64 * 0.05).ceil() as usize).saturating_sub(1);
    let p5 = skews[p5_idx.min(skews.len() - 1)];
    let median = skews[skews.len() / 2];
    let p95_idx = ((skews.len() as f64 * 0.95).ceil() as usize).saturating_sub(1);
    let p95 = skews[p95_idx.min(skews.len() - 1)];
    let max = *skews.last().unwrap();
    let mean = skews.iter().sum::<u64>() as f64 / skews.len() as f64;
    Some(PhaseQuality {
        method: "nearest_timestamp_in_overlap".to_string(),
        compared_samples,
        min_skew_ms: ns_to_ms(min),
        p5_skew_ms: ns_to_ms(p5),
        median_skew_ms: ns_to_ms(median),
        p95_skew_ms: ns_to_ms(p95),
        max_skew_ms: ns_to_ms(max),
        mean_skew_ms: mean / 1e6,
    })
}

fn count_in_range(times: &[u64], start: u64, end: u64) -> usize {
    upper_bound(times, end).saturating_sub(lower_bound(times, start))
}

fn nearest_timestamp(times: &[u64], target: u64) -> Option<u64> {
    if times.is_empty() {
        return None;
    }
    let idx = lower_bound(times, target);
    match (idx.checked_sub(1), times.get(idx).copied()) {
        (Some(prev_idx), Some(next)) => {
            let previous = times[prev_idx];
            if previous.abs_diff(target) <= next.abs_diff(target) {
                Some(previous)
            } else {
                Some(next)
            }
        }
        (Some(prev_idx), None) => Some(times[prev_idx]),
        (None, Some(next)) => Some(next),
        (None, None) => None,
    }
}

fn lower_bound(times: &[u64], target: u64) -> usize {
    times.partition_point(|time| *time < target)
}

fn upper_bound(times: &[u64], target: u64) -> usize {
    times.partition_point(|time| *time <= target)
}

fn period_quality(channel: &QualityChannelScan, large_gap_factor: f64) -> Option<PeriodQuality> {
    let times = timestamp_series(channel);
    if times.len() < 2 {
        return None;
    }

    let mut forward_ns = Vec::new();
    let mut backward_ns = Vec::new();
    let mut all_ns = Vec::with_capacity(times.len() - 1);
    for pair in times.windows(2) {
        let delta = pair[1].abs_diff(pair[0]);
        all_ns.push(delta);
        if pair[1] >= pair[0] {
            forward_ns.push(pair[1] - pair[0]);
        } else {
            backward_ns.push(pair[0] - pair[1]);
        }
    }

    all_ns.sort_unstable();
    let median_ns = all_ns[all_ns.len() / 2];
    let threshold_ns = (median_ns as f64 * large_gap_factor) as u64;
    let large_gap_count = all_ns
        .iter()
        .filter(|interval| **interval > threshold_ns)
        .count() as u64;

    Some(PeriodQuality {
        channel: channel.topic.clone(),
        interval_count: all_ns.len() as u64,
        min_ms: ns_to_ms(*all_ns.first().unwrap()),
        p5_ms: percentile_ms(&all_ns, 0.05),
        median_ms: ns_to_ms(median_ns),
        p95_ms: percentile_ms(&all_ns, 0.95),
        max_ms: ns_to_ms(*all_ns.last().unwrap()),
        forward: directional_stats(forward_ns),
        backward: directional_stats(backward_ns),
        large_gap_threshold_ms: ns_to_ms(threshold_ns),
        large_gap_factor,
        large_gap_count,
    })
}

pub fn format_phase_quality_details(phase: &PhaseQuality, threshold_ms: f64) -> Vec<String> {
    let status = if phase.max_skew_ms > threshold_ms {
        format!("exceeds {:.3}ms threshold", threshold_ms)
    } else {
        format!("within {:.3}ms threshold", threshold_ms)
    };
    vec![
        format!("method={}", phase.method),
        format!(
            "samples={}: min={:.3}ms p5={:.3}ms median={:.3}ms p95={:.3}ms max={:.3}ms mean={:.3}ms",
            phase.compared_samples,
            phase.min_skew_ms,
            phase.p5_skew_ms,
            phase.median_skew_ms,
            phase.p95_skew_ms,
            phase.max_skew_ms,
            phase.mean_skew_ms,
        ),
        format!("  {status}"),
    ]
}

pub fn format_period_quality_details(period: &PeriodQuality) -> Vec<String> {
    let mut lines = vec![format!(
        "intervals={}: min={:.3}ms p5={:.3}ms median={:.3}ms p95={:.3}ms max={:.3}ms",
        period.interval_count,
        period.min_ms,
        period.p5_ms,
        period.median_ms,
        period.p95_ms,
        period.max_ms,
    )];
    if let Some(forward) = &period.forward {
        lines.push(format!(
            "  forward ({}): min={:.3}ms median={:.3}ms p95={:.3}ms max={:.3}ms",
            forward.count, forward.min_ms, forward.median_ms, forward.p95_ms, forward.max_ms,
        ));
    }
    if let Some(backward) = &period.backward {
        lines.push(format!(
            "  backward ({}): min={:.3}ms median={:.3}ms p95={:.3}ms max={:.3}ms",
            backward.count, backward.min_ms, backward.median_ms, backward.p95_ms, backward.max_ms,
        ));
    }
    lines.push(format!(
        "  large gaps: {} above {:.3}ms (median × {:.1})",
        period.large_gap_count, period.large_gap_threshold_ms, period.large_gap_factor,
    ));
    lines
}

fn directional_stats(mut intervals_ns: Vec<u64>) -> Option<DirectionalPeriodStats> {
    if intervals_ns.is_empty() {
        return None;
    }
    intervals_ns.sort_unstable();
    Some(DirectionalPeriodStats {
        count: intervals_ns.len() as u64,
        min_ms: ns_to_ms(*intervals_ns.first().unwrap()),
        median_ms: ns_to_ms(intervals_ns[intervals_ns.len() / 2]),
        p95_ms: percentile_ms(&intervals_ns, 0.95),
        max_ms: ns_to_ms(*intervals_ns.last().unwrap()),
    })
}

fn percentile_ms(sorted_ns: &[u64], p: f64) -> f64 {
    if sorted_ns.is_empty() {
        return 0.0;
    }
    let idx = ((sorted_ns.len() as f64 * p).ceil() as usize).saturating_sub(1);
    ns_to_ms(sorted_ns[idx.min(sorted_ns.len() - 1)])
}

fn ns_to_ms(ns: u64) -> f64 {
    ns as f64 / 1e6
}

fn timestamp_series(channel: &QualityChannelScan) -> &[u64] {
    if !channel.embedded_times_ns.is_empty() {
        &channel.embedded_times_ns
    } else {
        &channel.log_times_ns
    }
}

fn expectation_source(scan: &ScanResult) -> String {
    let Some(episode) = scan.metadata_records.get("episode") else {
        return "schema_topic_inference".to_string();
    };
    let Some(config_toml) = episode.get("config_toml") else {
        return "schema_topic_inference".to_string();
    };
    let Ok(value) = config_toml.parse::<toml::Value>() else {
        return "schema_topic_inference".to_string();
    };
    let expected = infer_expected_topics_from_config(&value);
    if expected.is_empty() {
        "schema_topic_inference".to_string()
    } else {
        "embedded_config_toml".to_string()
    }
}

fn infer_expected_topics_from_config(config: &toml::Value) -> BTreeSet<String> {
    let mut topics = BTreeSet::new();
    let Some(devices) = config.get("devices").and_then(toml::Value::as_array) else {
        return topics;
    };
    for device in devices {
        let Some(device_name) = device.get("name").and_then(toml::Value::as_str) else {
            continue;
        };
        let Some(channels) = device.get("channels").and_then(toml::Value::as_array) else {
            continue;
        };
        for channel in channels {
            let channel_type = channel
                .get("channel_type")
                .and_then(toml::Value::as_str)
                .unwrap_or("");
            let channel_kind = channel
                .get("kind")
                .and_then(toml::Value::as_str)
                .unwrap_or("");
            let record_enabled = channel
                .get("record_enabled")
                .and_then(toml::Value::as_bool)
                .unwrap_or(false);
            if !record_enabled || channel_type.is_empty() {
                continue;
            }
            let channel_id = format!("{device_name}/{channel_type}");
            if channel_kind == "camera" {
                topics.insert(format!("/camera/{channel_id}/video"));
            }
            if channel_kind == "sensor" {
                if let Some(publish_sensors) = channel
                    .get("publish_sensors")
                    .and_then(toml::Value::as_array)
                {
                    for sensor in publish_sensors {
                        if sensor.as_str() == Some("imu_accel_gyro") {
                            topics.insert(format!("/observation/{channel_id}/imu/imu_accel_gyro"));
                        }
                    }
                }
            }
        }
    }
    topics
}

fn time_to_ns(time: &Time) -> u64 {
    time.sec() as u64 * 1_000_000_000 + time.nsec() as u64
}

fn flatbuffer_error(error: flatbuffers::InvalidFlatbuffer) -> String {
    error.to_string()
}

pub fn h264_annexb_has_idr(bytes: &[u8]) -> bool {
    split_annex_b_nalus(bytes).any(|nalu| {
        !nalu.is_empty() && matches!(h264_slice_kind_from_nalu(nalu), H264SliceKind::Idr)
    })
}

/// Classify one H.264 frame from Annex B NAL units using NAL type + slice header slice_type.
fn classify_h264_annexb(bytes: &[u8]) -> H264FrameKind {
    let mut saw_idr = false;
    let mut saw_intra = false;
    let mut saw_p = false;
    let mut saw_b = false;
    let mut saw_vcl = false;

    for nalu in split_annex_b_nalus(bytes) {
        if nalu.is_empty() {
            continue;
        }
        match h264_slice_kind_from_nalu(nalu) {
            H264SliceKind::Idr => {
                saw_idr = true;
                saw_vcl = true;
            }
            H264SliceKind::Intra => {
                saw_intra = true;
                saw_vcl = true;
            }
            H264SliceKind::P => {
                saw_p = true;
                saw_vcl = true;
            }
            H264SliceKind::B => {
                saw_b = true;
                saw_vcl = true;
            }
            H264SliceKind::Unknown => {}
        }
    }

    if !saw_vcl {
        return H264FrameKind::Unknown;
    }
    if saw_idr {
        H264FrameKind::Idr
    } else if saw_intra {
        H264FrameKind::Intra
    } else if saw_p {
        H264FrameKind::P
    } else if saw_b {
        H264FrameKind::B
    } else {
        H264FrameKind::Unknown
    }
}

fn h264_slice_kind_from_nalu(nalu: &[u8]) -> H264SliceKind {
    match h264_nal_unit_type(nalu) {
        5 => H264SliceKind::Idr,
        1 => match h264_slice_type_from_nalu(nalu) {
            Some(slice_type) => match slice_type % 5 {
                0 => H264SliceKind::P,
                1 => H264SliceKind::B,
                2 => H264SliceKind::Intra,
                _ => H264SliceKind::Unknown,
            },
            None => H264SliceKind::Unknown,
        },
        _ => H264SliceKind::Unknown,
    }
}

/// Read `slice_type` from a type-1/5 NAL (after `first_mb_in_slice` ue(v)).
fn h264_slice_type_from_nalu(nalu: &[u8]) -> Option<u32> {
    if nalu.len() < 2 {
        return None;
    }
    let rbsp = h264_deemulate_rbsp(&nalu[1..]);
    let mut reader = H264BitReader::new(&rbsp);
    let _first_mb_in_slice = reader.read_ue()?;
    reader.read_ue()
}

/// Remove emulation-prevention (0x03) bytes from RBSP.
fn h264_deemulate_rbsp(data: &[u8]) -> Vec<u8> {
    let mut out = Vec::with_capacity(data.len());
    let mut i = 0;
    while i < data.len() {
        if i + 2 < data.len() && data[i] == 0 && data[i + 1] == 0 && data[i + 2] == 3 {
            out.push(0);
            out.push(0);
            i += 3;
        } else {
            out.push(data[i]);
            i += 1;
        }
    }
    out
}

struct H264BitReader<'a> {
    bytes: &'a [u8],
    bit_pos: usize,
}

impl<'a> H264BitReader<'a> {
    fn new(bytes: &'a [u8]) -> Self {
        Self { bytes, bit_pos: 0 }
    }

    fn read_bit(&mut self) -> Option<u8> {
        let byte_idx = self.bit_pos / 8;
        if byte_idx >= self.bytes.len() {
            return None;
        }
        let shift = 7 - (self.bit_pos % 8);
        self.bit_pos += 1;
        Some((self.bytes[byte_idx] >> shift) & 1)
    }

    fn read_ue(&mut self) -> Option<u32> {
        let mut leading_zeros = 0u32;
        while self.read_bit()? == 0 {
            leading_zeros += 1;
            if leading_zeros > 31 {
                return None;
            }
        }
        let mut value = (1u32 << leading_zeros).saturating_sub(1);
        for shift in (0..leading_zeros).rev() {
            value += u32::from(self.read_bit()?) << shift;
        }
        Some(value)
    }
}

fn h264_nal_unit_type(nalu: &[u8]) -> u8 {
    nalu[0] & 0x1f
}

pub fn h265_annexb_has_idr(bytes: &[u8]) -> bool {
    split_annex_b_nalus(bytes).any(|nalu| {
        if nalu.len() < 2 {
            return false;
        }
        matches!((nalu[0] >> 1) & 0x3f, 19 | 20)
    })
}

fn split_annex_b_nalus(bytes: &[u8]) -> impl Iterator<Item = &[u8]> {
    let mut starts: Vec<(usize, usize)> = Vec::new();
    let mut i = 0;
    while i + 2 < bytes.len() {
        if bytes[i] == 0 && bytes[i + 1] == 0 {
            if bytes[i + 2] == 1 {
                starts.push((i, 3));
                i += 3;
                continue;
            }
            if i + 3 < bytes.len() && bytes[i + 2] == 0 && bytes[i + 3] == 1 {
                starts.push((i, 4));
                i += 4;
                continue;
            }
        }
        i += 1;
    }
    let mut out = Vec::with_capacity(starts.len());
    for (idx, &(offset, prefix)) in starts.iter().enumerate() {
        let body_start = offset + prefix;
        let body_end = if idx + 1 < starts.len() {
            starts[idx + 1].0
        } else {
            bytes.len()
        };
        if body_start < body_end {
            out.push(&bytes[body_start..body_end]);
        }
    }
    out.into_iter()
}

#[cfg(test)]
mod tests {
    use super::*;

    fn annexb_nalu(payload: &[u8]) -> Vec<u8> {
        let mut bytes = vec![0x00, 0x00, 0x00, 0x01];
        bytes.extend_from_slice(payload);
        bytes
    }

    /// NAL type 1, slice_type 0 (P), first_mb_in_slice 0.
    fn minimal_h264_p_nalu() -> Vec<u8> {
        annexb_nalu(&[0x41, 0x9a, 0x22])
    }

    /// NAL type 1, slice_type 2 (non-IDR I), first_mb_in_slice 0.
    fn minimal_h264_i_nalu() -> Vec<u8> {
        annexb_nalu(&[0x41, 0xb0])
    }

    #[test]
    fn h264_classify_idr_p_and_non_idr_i_frames() {
        assert_eq!(
            classify_h264_annexb(&annexb_nalu(&[0x65, 0x88])),
            H264FrameKind::Idr
        );
        assert_eq!(
            classify_h264_annexb(&minimal_h264_p_nalu()),
            H264FrameKind::P
        );
        assert_eq!(
            classify_h264_annexb(&minimal_h264_i_nalu()),
            H264FrameKind::Intra
        );
    }

    #[test]
    fn h264_slice_type_parsing_distinguishes_p_from_i() {
        // slice_type may be coded as 0 or 5 for P, 2 or 7 for I (H.264 Table 7-6).
        assert_eq!(h264_slice_type_from_nalu(&[0x41, 0x9a, 0x22]), Some(5));
        assert_eq!(h264_slice_type_from_nalu(&[0x41, 0xb0]), Some(2));
    }

    #[test]
    fn h264_frame_analysis_detects_ippp_and_idr_interval() {
        let mut acc = H264FrameAnalysisAccumulator::default();
        acc.observe_frame(&annexb_nalu(&[0x65])); // IDR @0
        for _ in 0..29 {
            acc.observe_frame(&minimal_h264_p_nalu());
        }
        acc.observe_frame(&annexb_nalu(&[0x65])); // IDR @30
        for _ in 0..29 {
            acc.observe_frame(&minimal_h264_p_nalu());
        }

        let summary = acc.finalize();
        assert_eq!(summary.total_frames, 60);
        assert_eq!(summary.idr_count, 2);
        assert_eq!(summary.i_count, 0);
        assert_eq!(summary.inter_count, 58);
        assert_eq!(summary.pattern, "IPPP");
        assert_eq!(summary.gop_size, Some(30));
        assert_eq!(summary.idr_interval_min, Some(30));
        assert_eq!(summary.idr_interval_median, Some(30));
        assert_eq!(summary.idr_interval_max, Some(30));
    }

    #[test]
    fn h264_frame_analysis_counts_non_idr_i_frames() {
        let mut acc = H264FrameAnalysisAccumulator::default();
        acc.observe_frame(&annexb_nalu(&[0x65]));
        acc.observe_frame(&minimal_h264_i_nalu());
        for _ in 0..3 {
            acc.observe_frame(&minimal_h264_p_nalu());
        }

        let summary = acc.finalize();
        assert_eq!(summary.idr_count, 1);
        assert_eq!(summary.i_count, 1);
        assert_eq!(summary.inter_count, 3);
        assert_eq!(summary.pattern, "IPPP");
    }

    #[test]
    fn h264_frame_analysis_all_intra_without_p_is_i_not_ippp() {
        let mut acc = H264FrameAnalysisAccumulator::default();
        acc.observe_frame(&annexb_nalu(&[0x65]));
        for _ in 0..3 {
            acc.observe_frame(&minimal_h264_i_nalu());
        }

        let summary = acc.finalize();
        assert_eq!(summary.idr_count, 1);
        assert_eq!(summary.i_count, 3);
        assert_eq!(summary.inter_count, 0);
        assert_eq!(summary.pattern, "all-I");
        assert_eq!(summary.gop_structure_label(), "I");
    }

    #[test]
    fn h264_frame_analysis_detects_all_idr() {
        let mut acc = H264FrameAnalysisAccumulator::default();
        for _ in 0..5 {
            acc.observe_frame(&[0x00, 0x00, 0x00, 0x01, 0x65]);
        }
        let summary = acc.finalize();
        assert_eq!(summary.pattern, "all-IDR");
        assert_eq!(summary.gop_size, Some(1));
        assert_eq!(summary.gop_structure_label(), "I");
        assert_eq!(
            summary.frame_counts_label(),
            "All/IDR/I/P/Unknown: 5/5/0/0/0"
        );
        assert_eq!(
            summary.idr_spacing_label(),
            "IDR spacing: min=1, median=1, max=1"
        );
        assert_eq!(summary.idr_intervals_label(), "IDR intervals: 4");
    }

    #[test]
    fn h264_info_labels_cover_gop_structure_and_intervals() {
        let summary = H264FrameAnalysisSummary {
            total_frames: 9,
            idr_count: 1,
            i_count: 0,
            inter_count: 8,
            unknown_count: 0,
            pattern: "IPPP".to_string(),
            idr_interval_min: None,
            idr_interval_median: None,
            idr_interval_max: None,
            idr_interval_gaps: 0,
            gop_size: Some(9),
        };
        assert_eq!(summary.gop_structure_label(), "IPPP");
        assert_eq!(
            summary.frame_counts_label(),
            "All/IDR/I/P/Unknown: 9/1/0/8/0"
        );
        assert_eq!(summary.idr_spacing_label(), "IDR spacing: n/a");
        assert_eq!(summary.idr_intervals_label(), "IDR intervals: 0");
    }
}
