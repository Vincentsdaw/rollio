//! Spec TOML model. Each spec is self-contained — no inheritance / merging.
//! See `spec_template.toml` for every supported option.

use std::path::Path;

use anyhow::{Context, Result};
use indexmap::IndexMap;
use serde::Deserialize;

const DEFAULT_QUALITY_SPEC_TOML: &str = r#"[quality]
enabled = true
gate = "core"

[quality.metadata]
required_episode = ["episode_index", "start_time_us", "stop_time_us", "config_toml"]
required_records = ["camera_info", "tf_static"]

[quality.counts]
camera_delta = 0
imu_delta = 0

[quality.video]
first_frame_must_be_idr = true

[quality.timing_warnings]
camera_phase_skew_ms = 10.0
imu_phase_skew_ms = 5.0
log_time_timestamp_skew_ms = 1.0
large_gap_factor = 1.5
"#;

const SPEC_TEMPLATE_TOML: &str = include_str!("../spec_template.toml");

#[derive(Debug, Deserialize)]
pub struct Spec {
    #[serde(default)]
    pub name: Option<String>,
    #[serde(default)]
    pub version: Option<String>,
    #[serde(default)]
    pub metadata: IndexMap<String, MetadataRule>,
    #[serde(default)]
    pub channels: Vec<ChannelRule>,
    #[serde(default)]
    pub constraints: Constraints,
    #[serde(default)]
    pub quality: Option<QualitySpec>,
}

#[derive(Debug, Deserialize)]
pub struct MetadataRule {
    #[serde(rename = "enum", default)]
    pub allowed: Option<Vec<String>>,
    #[serde(default)]
    pub description: Option<String>,
}

#[derive(Debug, Deserialize)]
pub struct ChannelRule {
    pub name: String,
    #[serde(default)]
    pub schema: Option<String>,
    #[serde(default)]
    pub encoding: Option<String>,
    #[serde(default)]
    pub description: Option<String>,
}

#[derive(Debug, Default, Deserialize)]
pub struct Constraints {
    #[serde(default)]
    pub sync_group: Vec<SyncGroup>,
    #[serde(default)]
    pub tf_pair: Vec<TfPair>,
}

#[derive(Debug, Deserialize)]
pub struct SyncGroup {
    pub channels: Vec<String>,
    #[serde(default)]
    pub max_time_diff_ms: f64,
}

#[derive(Debug, Deserialize)]
pub struct TfPair {
    pub channel: String,
    pub parent: String,
    pub child: String,
}

#[derive(Debug, Clone, Deserialize)]
pub struct QualitySpec {
    #[serde(default = "default_true")]
    pub enabled: bool,
    #[serde(default)]
    pub gate: QualityGate,
    #[serde(default, flatten)]
    pub metadata: QualityMetadataSpec,
    #[serde(default, flatten)]
    pub counts: QualityCountsSpec,
    #[serde(default, flatten)]
    pub video: QualityVideoSpec,
    #[serde(default)]
    pub timing_warnings: TimingWarningSpec,
}

#[derive(Debug, Clone, Default, Deserialize)]
pub struct QualityMetadataSpec {
    #[serde(
        default = "default_required_episode_metadata",
        alias = "required_episode_metadata"
    )]
    pub required_episode: Vec<String>,
    #[serde(
        default = "default_required_metadata_records",
        alias = "required_metadata_records"
    )]
    pub required_records: Vec<String>,
}

#[derive(Debug, Clone, Default, Deserialize)]
pub struct QualityCountsSpec {
    #[serde(default, alias = "camera_count_delta")]
    pub camera_delta: u64,
    #[serde(default, alias = "imu_count_delta")]
    pub imu_delta: u64,
}

#[derive(Debug, Clone, Deserialize)]
pub struct QualityVideoSpec {
    #[serde(default = "default_true", alias = "first_video_must_be_idr")]
    pub first_frame_must_be_idr: bool,
}

impl Default for QualityVideoSpec {
    fn default() -> Self {
        Self {
            first_frame_must_be_idr: true,
        }
    }
}

#[derive(Debug, Clone, Copy, Default, Deserialize, PartialEq, Eq)]
#[serde(rename_all = "snake_case")]
pub enum QualityGate {
    #[default]
    Core,
    All,
    ReportOnly,
}

#[derive(Debug, Clone, Deserialize, PartialEq)]
pub struct TimingWarningSpec {
    #[serde(default = "default_camera_phase_skew_ms")]
    pub camera_phase_skew_ms: f64,
    #[serde(default = "default_imu_phase_skew_ms")]
    pub imu_phase_skew_ms: f64,
    #[serde(default = "default_log_time_timestamp_skew_ms")]
    pub log_time_timestamp_skew_ms: f64,
    #[serde(default = "default_large_gap_factor")]
    pub large_gap_factor: f64,
}

impl Default for TimingWarningSpec {
    fn default() -> Self {
        Self {
            camera_phase_skew_ms: default_camera_phase_skew_ms(),
            imu_phase_skew_ms: default_imu_phase_skew_ms(),
            log_time_timestamp_skew_ms: default_log_time_timestamp_skew_ms(),
            large_gap_factor: default_large_gap_factor(),
        }
    }
}

impl Spec {
    pub fn default_quality_toml() -> &'static str {
        DEFAULT_QUALITY_SPEC_TOML
    }

    pub fn template_toml() -> &'static str {
        SPEC_TEMPLATE_TOML
    }

    pub fn write_default_quality_spec(path: &Path) -> Result<()> {
        std::fs::write(path, Self::default_quality_toml())
            .with_context(|| format!("writing default quality spec {}", path.display()))
    }

    pub fn write_template(path: &Path) -> Result<()> {
        std::fs::write(path, Self::template_toml())
            .with_context(|| format!("writing spec template {}", path.display()))
    }

    pub fn load(path: &Path) -> Result<Self> {
        let bytes =
            std::fs::read(path).with_context(|| format!("reading spec file {}", path.display()))?;
        let text = std::str::from_utf8(&bytes)
            .with_context(|| format!("spec file {} is not valid UTF-8", path.display()))?;
        toml::from_str(text).with_context(|| format!("parsing spec TOML {}", path.display()))
    }

    pub fn name_or_default(&self) -> &str {
        self.name.as_deref().unwrap_or("<unnamed>")
    }
}

fn default_true() -> bool {
    true
}

fn default_required_episode_metadata() -> Vec<String> {
    [
        "episode_index",
        "start_time_us",
        "stop_time_us",
        "config_toml",
    ]
    .into_iter()
    .map(str::to_string)
    .collect()
}

fn default_required_metadata_records() -> Vec<String> {
    ["camera_info", "tf_static"]
        .into_iter()
        .map(str::to_string)
        .collect()
}

fn default_camera_phase_skew_ms() -> f64 {
    10.0
}

fn default_imu_phase_skew_ms() -> f64 {
    5.0
}

fn default_log_time_timestamp_skew_ms() -> f64 {
    1.0
}

fn default_large_gap_factor() -> f64 {
    1.5
}
