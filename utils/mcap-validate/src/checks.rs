//! Structured pass/fail checks for colored CLI output.

use serde::Serialize;

use crate::mcap_scan::ScanResult;
use crate::quality::{
    format_h264_frame_analysis_details, format_monotonic_violation_details,
    format_period_quality_details, format_phase_quality_details, QualityReport,
};
use crate::spec::{QualityGate, QualitySpec, Spec};
use crate::validate;

#[derive(Debug, Clone, Copy, PartialEq, Eq, Serialize)]
#[serde(rename_all = "snake_case")]
pub enum CheckStatus {
    Pass,
    Fail,
    Warn,
    Info,
    Skip,
    Error,
}

#[derive(Debug, Clone, Serialize)]
pub struct CheckResult {
    pub id: String,
    pub name: String,
    pub status: CheckStatus,
    /// Human-readable explanation of what this check verifies.
    pub caption: String,
    #[serde(skip_serializing_if = "Vec::is_empty")]
    pub details: Vec<String>,
}

impl CheckResult {
    fn pass(id: impl Into<String>, name: impl Into<String>, caption: impl Into<String>) -> Self {
        Self {
            id: id.into(),
            name: name.into(),
            status: CheckStatus::Pass,
            caption: caption.into(),
            details: Vec::new(),
        }
    }

    fn fail(
        id: impl Into<String>,
        name: impl Into<String>,
        caption: impl Into<String>,
        details: Vec<String>,
    ) -> Self {
        Self {
            id: id.into(),
            name: name.into(),
            status: CheckStatus::Fail,
            caption: caption.into(),
            details,
        }
    }

    fn warn(
        id: impl Into<String>,
        name: impl Into<String>,
        caption: impl Into<String>,
        details: Vec<String>,
    ) -> Self {
        Self {
            id: id.into(),
            name: name.into(),
            status: CheckStatus::Warn,
            caption: caption.into(),
            details,
        }
    }

    fn info(
        id: impl Into<String>,
        name: impl Into<String>,
        caption: impl Into<String>,
        details: Vec<String>,
    ) -> Self {
        Self {
            id: id.into(),
            name: name.into(),
            status: CheckStatus::Info,
            caption: caption.into(),
            details,
        }
    }

    fn skip(
        id: impl Into<String>,
        name: impl Into<String>,
        caption: impl Into<String>,
        reason: impl Into<String>,
    ) -> Self {
        Self {
            id: id.into(),
            name: name.into(),
            status: CheckStatus::Skip,
            caption: caption.into(),
            details: vec![reason.into()],
        }
    }

    fn error(
        id: impl Into<String>,
        name: impl Into<String>,
        caption: impl Into<String>,
        detail: impl Into<String>,
    ) -> Self {
        Self {
            id: id.into(),
            name: name.into(),
            status: CheckStatus::Error,
            caption: caption.into(),
            details: vec![detail.into()],
        }
    }
}

pub fn build_checks(
    spec: &Spec,
    scan: Option<&ScanResult>,
    quality: Option<&QualityReport>,
    skip_constraints: bool,
    scan_error: Option<&str>,
) -> Vec<CheckResult> {
    let Some(scan) = scan else {
        return vec![CheckResult::error(
            "scan",
            "open and parse MCAP",
            "File must open and parse as a valid MCAP container",
            scan_error.unwrap_or("unknown scan error"),
        )];
    };

    let mut checks = Vec::new();
    checks.extend(metadata_checks(spec, scan));
    checks.extend(channel_checks(spec, scan));
    if skip_constraints {
        checks.push(CheckResult::skip(
            "constraints",
            "sync_group and tf_pair constraints",
            "Message-level sync and TF pair checks (--no-constraints)",
            "skipped (--no-constraints)",
        ));
    } else {
        checks.extend(sync_group_checks(spec, scan));
        checks.extend(tf_pair_checks(spec, scan));
    }
    if let Some(quality_spec) = spec.quality.as_ref() {
        checks.extend(quality_checks(quality_spec, scan, quality));
    } else {
        checks.push(CheckResult::skip(
            "quality",
            "episode quality checks",
            "Episode metadata, counts, video, and timing quality rules",
            "quality section not configured in spec",
        ));
    }
    checks
}

fn metadata_checks(spec: &Spec, scan: &ScanResult) -> Vec<CheckResult> {
    if spec.metadata.is_empty() {
        return Vec::new();
    }
    spec.metadata
        .iter()
        .map(|(key, rule)| {
            let id = format!("metadata.{key}");
            let name = format!("metadata `{key}`");
            let caption = rule.description.clone().unwrap_or_else(|| {
                format!("MCAP header metadata `{key}` must be present and match the spec")
            });
            let Some(actual) = scan.metadata.get(key) else {
                return CheckResult::fail(
                    id,
                    name,
                    caption,
                    vec![format!(
                        "missing required metadata: {}",
                        validate::pyrepr(key)
                    )],
                );
            };
            if let Some(allowed) = &rule.allowed {
                if !allowed.iter().any(|v| v == actual) {
                    return CheckResult::fail(
                        id,
                        name,
                        caption,
                        vec![format!(
                            "metadata {}={} not in enum {}",
                            validate::pyrepr(key),
                            validate::pyrepr(actual),
                            validate::pyrepr_list(allowed),
                        )],
                    );
                }
            }
            CheckResult::pass(id, name, caption)
        })
        .collect()
}

fn channel_checks(spec: &Spec, scan: &ScanResult) -> Vec<CheckResult> {
    if spec.channels.is_empty() {
        return Vec::new();
    }
    spec.channels
        .iter()
        .map(|ch| {
            let id = format!("channel.{}", ch.name);
            let name = format!("channel `{}`", ch.name);
            let caption = ch.description.clone().unwrap_or_else(|| {
                format!(
                    "Topic `{}` must exist with the schema and encoding declared in the spec",
                    ch.name
                )
            });
            let Some(actual) = scan.channels.get(ch.name.as_str()) else {
                return CheckResult::fail(
                    id,
                    name,
                    caption,
                    vec![format!(
                        "missing required channel: {}",
                        validate::pyrepr(&ch.name)
                    )],
                );
            };
            let mut details = Vec::new();
            if let Some(want) = &ch.schema {
                let got = actual.schema.as_deref().unwrap_or("");
                if want != got {
                    details.push(format!(
                        "channel {} schema mismatch: spec={}, actual={}",
                        validate::pyrepr(&ch.name),
                        validate::pyrepr(want),
                        validate::pyrepr(got),
                    ));
                }
            }
            if let Some(want) = &ch.encoding {
                if want != &actual.encoding {
                    details.push(format!(
                        "channel {} encoding mismatch: spec={}, actual={}",
                        validate::pyrepr(&ch.name),
                        validate::pyrepr(want),
                        validate::pyrepr(&actual.encoding),
                    ));
                }
            }
            if details.is_empty() {
                CheckResult::pass(id, name, caption)
            } else {
                CheckResult::fail(id, name, caption, details)
            }
        })
        .collect()
}

fn sync_group_checks(spec: &Spec, scan: &ScanResult) -> Vec<CheckResult> {
    spec.constraints
        .sync_group
        .iter()
        .enumerate()
        .map(|(index, sg)| {
            let id = format!("constraints.sync_group.{index}");
            let name = format!("sync_group {}", validate::fmt_channel_list(&sg.channels));
            let caption = format!(
                "Messages sharing a sequence id across {} must be within {:.3} ms",
                validate::fmt_channel_list(&sg.channels),
                sg.max_time_diff_ms
            );
            let details = validate::validate_sync_group(sg, scan);
            if details.is_empty() {
                CheckResult::pass(id, name, caption)
            } else {
                CheckResult::fail(id, name, caption, details)
            }
        })
        .collect()
}

fn tf_pair_checks(spec: &Spec, scan: &ScanResult) -> Vec<CheckResult> {
    if spec.constraints.tf_pair.is_empty() {
        return Vec::new();
    }
    let mut by_channel: std::collections::BTreeMap<&str, Vec<&crate::spec::TfPair>> =
        std::collections::BTreeMap::new();
    for pair in &spec.constraints.tf_pair {
        by_channel
            .entry(pair.channel.as_str())
            .or_default()
            .push(pair);
    }
    by_channel
        .into_iter()
        .map(|(channel, pairs)| {
            let id = format!("constraints.tf_pair.{channel}");
            let name = format!("tf_pair on `{channel}`");
            let caption = format!(
                "Transform messages on `{channel}` must include the required parent→child frame pairs"
            );
            let details = validate::validate_tf_pairs_on_channel(channel, &pairs, scan);
            if details.is_empty() {
                CheckResult::pass(id, name, caption)
            } else {
                CheckResult::fail(id, name, caption, details)
            }
        })
        .collect()
}

fn quality_checks(
    spec: &QualitySpec,
    scan: &ScanResult,
    quality: Option<&QualityReport>,
) -> Vec<CheckResult> {
    let Some(report) = quality else {
        return vec![CheckResult::skip(
            "quality",
            "episode quality checks",
            "Episode metadata, counts, video, and timing quality rules",
            "quality report not produced",
        )];
    };
    if !spec.enabled {
        return vec![CheckResult::skip(
            "quality",
            "episode quality checks",
            "Episode metadata, counts, video, and timing quality rules",
            "quality.enabled = false",
        )];
    }

    let mut checks = Vec::new();

    let episode = scan.metadata_records.get("episode");
    let missing_episode: Vec<String> = spec
        .metadata
        .required_episode
        .iter()
        .filter(|key| !episode.is_some_and(|record| record.contains_key(key.as_str())))
        .cloned()
        .collect();
    checks.push(if missing_episode.is_empty() {
        CheckResult::pass(
            "quality.episode_metadata",
            "episode metadata keys",
            "Episode metadata record must contain every required key",
        )
    } else {
        CheckResult::fail(
            "quality.episode_metadata",
            "episode metadata keys",
            "Episode metadata record must contain every required key",
            missing_episode
                .iter()
                .map(|key| format!("missing required episode metadata: {key}"))
                .collect(),
        )
    });

    let missing_records: Vec<String> = spec
        .metadata
        .required_records
        .iter()
        .filter(|name| !scan.metadata_records.contains_key(name.as_str()))
        .cloned()
        .collect();
    checks.push(if missing_records.is_empty() {
        CheckResult::pass(
            "quality.metadata_records",
            "metadata records",
            "Required top-level metadata records must be present",
        )
    } else {
        CheckResult::fail(
            "quality.metadata_records",
            "metadata records",
            "Required top-level metadata records must be present",
            missing_records
                .iter()
                .map(|name| format!("missing required metadata record: {name}"))
                .collect(),
        )
    });

    let camera_info_issues: Vec<String> = report
        .metadata
        .malformed_records
        .iter()
        .filter(|issue| issue.contains("camera_info"))
        .cloned()
        .collect();
    if scan.metadata_records.contains_key("camera_info") {
        checks.push(if camera_info_issues.is_empty() {
            CheckResult::pass(
                "quality.camera_info",
                "camera_info JSON",
                "camera_info entries must be valid JSON with width, height, k, and d fields",
            )
        } else {
            CheckResult::fail(
                "quality.camera_info",
                "camera_info JSON",
                "camera_info entries must be valid JSON with width, height, k, and d fields",
                camera_info_issues,
            )
        });
    }

    let tf_static_issues: Vec<String> = report
        .metadata
        .malformed_records
        .iter()
        .filter(|issue| issue.contains("tf_static"))
        .cloned()
        .collect();
    if scan.metadata_records.contains_key("tf_static") {
        checks.push(if tf_static_issues.is_empty() {
            CheckResult::pass(
                "quality.tf_static",
                "tf_static JSON",
                "tf_static entries must be valid JSON with parent_frame_id, child_frame_id, translation, and rotation",
            )
        } else {
            CheckResult::fail(
                "quality.tf_static",
                "tf_static JSON",
                "tf_static entries must be valid JSON with parent_frame_id, child_frame_id, translation, and rotation",
                tf_static_issues,
            )
        });
    }

    for count in &report.counts {
        let id = format!("quality.{}_counts", count.group);
        let name = format!("{} frame/sample counts", count.group);
        let caption = format!(
            "All {group} channels must have counts within allowed_delta={delta}",
            group = count.group,
            delta = count.allowed_delta
        );
        checks.push(if count.ok {
            CheckResult::pass(&id, name, caption)
        } else {
            let mut details = vec![format!(
                "{} count mismatch: min={}, max={}, allowed_delta={}",
                count.group, count.min, count.max, count.allowed_delta
            )];
            for (topic, frames) in &count.channels {
                details.push(format!("  {topic}: {frames}"));
            }
            CheckResult::fail(&id, name, caption, details)
        });
    }

    for issue in &report.issues {
        if issue.contains("decode error") {
            let topic = issue.split_whitespace().next().unwrap_or("channel");
            checks.push(CheckResult::fail(
                format!("quality.channel.{topic}.decode"),
                format!("decode `{topic}`"),
                "FlatBuffer payloads must decode without error",
                vec![issue.clone()],
            ));
        } else if issue.contains("timestamps are not monotonic") {
            continue;
        } else if issue.contains("empty payload") {
            let topic = issue.split_whitespace().nth(1).unwrap_or("channel");
            checks.push(CheckResult::fail(
                format!("quality.channel.{topic}.payload"),
                format!("non-empty payload `{topic}`"),
                "Messages must carry a non-empty payload",
                vec![issue.clone()],
            ));
        }
    }

    for channel in scan.quality_channels.values() {
        if channel.count == 0 || (!channel.is_camera() && !channel.is_imu()) {
            continue;
        }
        if !channel.non_monotonic {
            continue;
        }
        checks.push(CheckResult::fail(
            format!("quality.channel.{}.monotonic", channel.topic),
            format!("monotonic timestamps `{}`", channel.topic),
            "Timestamps must increase monotonically within each channel (log_time and embedded payload time)",
            format_monotonic_violation_details(channel),
        ));
    }

    for video in &report.videos {
        if !video.idr_applicable {
            continue;
        }
        let id = format!("quality.channel.{}.first_idr", video.channel);
        if checks.iter().any(|c| c.id == id) {
            continue;
        }
        let caption =
            "First H.264/H.265 frame must be an IDR keyframe so decoders can start playback";
        if spec.video.first_frame_must_be_idr && video.first_frame_idr != Some(true) {
            checks.push(CheckResult::fail(
                id,
                format!("first frame IDR `{}`", video.channel),
                caption,
                vec![format!("{} first video frame is not IDR", video.channel)],
            ));
        } else {
            checks.push(CheckResult::pass(
                id,
                format!("first frame IDR `{}`", video.channel),
                caption,
            ));
        }
    }

    for video in &report.videos {
        if let Some(analysis) = &video.h264_frame_analysis {
            checks.push(CheckResult::info(
                format!("quality.channel.{}.h264_frame_types", video.channel),
                format!("H.264 frame types `{}`", video.channel),
                "H.264 GOP structure from Annex B NAL types (informational only)",
                format_h264_frame_analysis_details(analysis),
            ));
        }
    }

    let warn_is_fail = matches!(spec.gate, QualityGate::All);
    for warning in &report.warnings {
        if warning.contains("large timestamp gaps")
            || warning.contains("camera phase skew")
            || warning.contains("imu phase skew")
        {
            continue;
        }
        let (id, name, caption) = if warning.contains("log_time/timestamp skew") {
            let topic = warning
                .strip_prefix("channel ")
                .and_then(|rest| rest.split_whitespace().next())
                .unwrap_or("channel");
            (
                format!("quality.timing.{topic}.log_time_skew"),
                format!("log_time vs payload timestamp `{topic}`"),
                format!(
                    "MCAP log_time and embedded payload timestamp must agree within {:.3} ms",
                    spec.timing_warnings.log_time_timestamp_skew_ms
                ),
            )
        } else {
            (
                "quality.timing".to_string(),
                "timing warning".to_string(),
                "Timing thresholds from quality.timing_warnings".to_string(),
            )
        };
        if warn_is_fail {
            checks.push(CheckResult::fail(id, name, caption, vec![warning.clone()]));
        } else {
            checks.push(CheckResult::warn(id, name, caption, vec![warning.clone()]));
        }
    }

    if let Some(phase) = &report.timing.camera_phase {
        push_phase_check(
            &mut checks,
            "quality.timing.camera_phase",
            "camera phase skew",
            phase,
            spec.timing_warnings.camera_phase_skew_ms,
            format!(
                "Multi-camera sync in overlap (min/p5/median/p95/max skew); threshold {:.3} ms",
                spec.timing_warnings.camera_phase_skew_ms
            ),
            warn_is_fail,
        );
    }
    if let Some(phase) = &report.timing.imu_phase {
        push_phase_check(
            &mut checks,
            "quality.timing.imu_phase",
            "imu phase skew",
            phase,
            spec.timing_warnings.imu_phase_skew_ms,
            format!(
                "Multi-IMU sync in overlap (min/p5/median/p95/max skew); threshold {:.3} ms",
                spec.timing_warnings.imu_phase_skew_ms
            ),
            warn_is_fail,
        );
    }

    for period in &report.timing.channel_periods {
        let id = format!("quality.timing.{}.gaps", period.channel);
        let name = format!("timestamp gaps `{}`", period.channel);
        let caption = format!(
            "Per-channel inter-message intervals (min/p5/median/p95/max); large gap if > median × {:.1}",
            spec.timing_warnings.large_gap_factor
        );
        let details = format_period_quality_details(period);
        if period.large_gap_count > 0 {
            if warn_is_fail {
                checks.push(CheckResult::fail(id, name, caption, details));
            } else {
                checks.push(CheckResult::warn(id, name, caption, details));
            }
        } else {
            checks.push(CheckResult {
                id,
                name,
                status: CheckStatus::Pass,
                caption,
                details,
            });
        }
    }

    checks
}

fn push_phase_check(
    checks: &mut Vec<CheckResult>,
    id: &str,
    name: &str,
    phase: &crate::quality::PhaseQuality,
    threshold_ms: f64,
    caption: String,
    warn_is_fail: bool,
) {
    let details = format_phase_quality_details(phase, threshold_ms);
    let exceeded = phase.max_skew_ms > threshold_ms;
    if exceeded {
        if warn_is_fail {
            checks.push(CheckResult::fail(id, name, caption, details));
        } else {
            checks.push(CheckResult::warn(id, name, caption, details));
        }
    } else {
        checks.push(CheckResult {
            id: id.to_string(),
            name: name.to_string(),
            status: CheckStatus::Pass,
            caption,
            details,
        });
    }
}
