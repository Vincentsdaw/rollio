use crate::messages::{PixelFormat, MAX_DOF, MAX_PARALLEL};
use serde::{Deserialize, Serialize};
use std::collections::{HashMap, HashSet};
use std::path::Path;
use std::str::FromStr;
use thiserror::Error;

// ---------------------------------------------------------------------------
// Errors
// ---------------------------------------------------------------------------

#[derive(Debug, Error)]
pub enum ConfigError {
    #[error("failed to read config file: {0}")]
    Io(#[from] std::io::Error),

    #[error("TOML parse error: {0}")]
    Parse(#[from] toml::de::Error),

    #[error("validation error: {0}")]
    Validation(String),
}

// ---------------------------------------------------------------------------
// Top-level config (legacy `Config` removed; use `ProjectConfig` instead).
// ---------------------------------------------------------------------------

fn default_project_name() -> String {
    "default".into()
}

#[derive(Debug, Clone, Copy, Serialize, Deserialize, PartialEq, Eq)]
#[serde(rename_all = "kebab-case")]
pub enum CollectionMode {
    Teleop,
    Intervention,
}

// ---------------------------------------------------------------------------
// Episode
// ---------------------------------------------------------------------------

/// Opt-in aligned LeRobot export. Field order is the training state order.
#[derive(Debug, Clone, Serialize, Deserialize)]
#[serde(deny_unknown_fields)]
pub struct LeRobotExportConfig {
    pub state_fields: Vec<String>,
    pub camera_max_age_ms: u64,
    pub state_max_age_ms: u64,
}

impl LeRobotExportConfig {
    pub fn validate(&self) -> Result<(), ConfigError> {
        let unique: HashSet<_> = self.state_fields.iter().collect();
        if self.state_fields.is_empty()
            || unique.len() != self.state_fields.len()
            || self.state_fields.iter().any(|s| s.trim().is_empty())
            || self.camera_max_age_ms == 0
            || self.state_max_age_ms == 0
        {
            return Err(ConfigError::Validation(
                "lerobot export requires unique nonempty state_fields and positive age limits"
                    .into(),
            ));
        }
        Ok(())
    }
}

#[derive(Debug, Clone, Serialize, Deserialize)]
pub struct EpisodeConfig {
    pub format: EpisodeFormat,
    pub fps: u32,
    #[serde(default = "default_chunk_size")]
    pub chunk_size: u32,
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub lerobot: Option<LeRobotExportConfig>,
}

fn default_chunk_size() -> u32 {
    1000
}

impl Default for EpisodeConfig {
    fn default() -> Self {
        Self {
            format: EpisodeFormat::default(),
            fps: 30,
            chunk_size: default_chunk_size(),
            lerobot: None,
        }
    }
}

impl EpisodeConfig {
    fn validate(&self) -> Result<(), ConfigError> {
        if let Some(export) = &self.lerobot {
            export.validate()?;
            if self.format != EpisodeFormat::LeRobotV2_1 {
                return Err(ConfigError::Validation(
                    "episode.lerobot requires lerobot-v2.1".into(),
                ));
            }
        }
        if self.fps == 0 || self.fps > 1000 {
            return Err(ConfigError::Validation(format!(
                "episode: fps must be 1..1000, got {}",
                self.fps
            )));
        }
        if self.chunk_size == 0 {
            return Err(ConfigError::Validation(
                "episode: chunk_size must be > 0".into(),
            ));
        }
        Ok(())
    }
}

#[derive(Debug, Clone, Copy, Default, Serialize, Deserialize, PartialEq, Eq)]
#[serde(rename_all = "kebab-case")]
pub enum EpisodeFormat {
    #[serde(rename = "lerobot-v2.1")]
    LeRobotV2_1,
    #[serde(rename = "lerobot-v3.0")]
    LeRobotV3_0,
    #[default]
    Mcap,
}

// (Legacy `DeviceConfig` removed; use `BinaryDeviceConfig` instead.)

#[derive(Debug, Clone, Copy, Default, Serialize, Deserialize, PartialEq, Eq)]
#[serde(rename_all = "lowercase")]
pub enum DeviceType {
    Camera,
    #[default]
    Robot,
    Sensor,
}

/// Sample kinds a sensor channel can publish.
///
/// Each variant has a fixed memory layout consumers can rely on without
/// re-reading the schema:
/// - `ImuAccelGyro` is a 6-float packet `[ax, ay, az, gx, gy, gz]`.
///   Accel + gyro are combined so consumers cannot observe cross-topic
///   skew between halves of the same IMU sample. shape = `[6]`.
/// - `TactilePointCloud2` is `N_points × 6` floats per sample, each
///   point being `[x, y, z, fx, fy, fz]` (3D position + 3D contact
///   force). `N_points` is fixed per channel and reported by the driver
///   via `query --json` so the assembler can pre-allocate Parquet
///   columns. shape = `[N_points, 6]`.
#[derive(Debug, Clone, Copy, Serialize, Deserialize, PartialEq, Eq, Hash, PartialOrd, Ord)]
#[serde(rename_all = "snake_case")]
pub enum SensorStateKind {
    ImuAccelGyro,
    TactilePointCloud2,
}

/// Phase 1 tactile layout, fixed in the `tactile-cora` driver (5×5 heatmap =
/// 25 points). The driver hardcodes this and no longer emits
/// `tactile_point_count` into the generated channel config, so the visualizer
/// source builder and IPC reader fall back to it when the config omits the
/// field — otherwise an unset count silently drops every tactile sample.
pub const TACTILE_DEFAULT_POINT_COUNT: u32 = 25;
/// Grid that renders [`TACTILE_DEFAULT_POINT_COUNT`] as a square heatmap.
pub const TACTILE_DEFAULT_GRID: [u32; 2] = [5, 5];

impl SensorStateKind {
    /// Stable string segment used in IPC topic names (and elsewhere we
    /// need a canonical lowercase identifier).
    pub fn topic_suffix(self) -> &'static str {
        match self {
            Self::ImuAccelGyro => "imu_accel_gyro",
            Self::TactilePointCloud2 => "tactile_point_cloud2",
        }
    }

    /// Number of scalar values per sample, when fixed by the kind alone.
    /// `None` for variable-shape kinds (tactile clouds) where the
    /// driver reports the shape per channel.
    pub fn fixed_value_len(self) -> Option<u32> {
        match self {
            Self::ImuAccelGyro => Some(6),
            Self::TactilePointCloud2 => None,
        }
    }

    pub fn is_variable_shape(self) -> bool {
        self.fixed_value_len().is_none()
    }
}

#[derive(Debug, Clone, Copy, Serialize, Deserialize, PartialEq, Eq)]
#[serde(rename_all = "kebab-case")]
pub enum RobotMode {
    FreeDrive,
    CommandFollowing,
    Identifying,
    Disabled,
}

impl RobotMode {
    pub fn control_mode_value(self) -> u32 {
        match self {
            Self::FreeDrive => 0,
            Self::CommandFollowing => 1,
            Self::Identifying => 2,
            Self::Disabled => 3,
        }
    }

    pub fn from_control_mode_value(value: u32) -> Option<Self> {
        match value {
            0 => Some(Self::FreeDrive),
            1 => Some(Self::CommandFollowing),
            2 => Some(Self::Identifying),
            3 => Some(Self::Disabled),
            _ => None,
        }
    }

    pub fn as_str(self) -> &'static str {
        match self {
            Self::FreeDrive => "free-drive",
            Self::CommandFollowing => "command-following",
            Self::Identifying => "identifying",
            Self::Disabled => "disabled",
        }
    }
}

// ---------------------------------------------------------------------------
// Pairing
// ---------------------------------------------------------------------------
//
// Legacy `PairConfig` (device-name pairing built on `DeviceConfig`) was
// removed alongside the legacy `Config`/`DeviceConfig`. Channel-level
// pairing now goes through `ChannelPairingConfig`, validated against the
// per-channel `direct_joint_compatibility` blob refreshed from the
// driver's `query --json` response (see `ChannelPairingConfig::validate`).

#[derive(Debug, Clone, Copy, Serialize, Deserialize, PartialEq, Eq)]
#[serde(rename_all = "kebab-case")]
pub enum MappingStrategy {
    /// Identity (or operator-supplied joint_index_map / joint_scales)
    /// joint-position teleop. Requires both drivers to opt in via
    /// `direct_joint_compatibility` and matching DOF.
    DirectJoint,
    /// End-effector pose passthrough (FK on leader, IK on follower).
    Cartesian,
    /// Single-DOF parallel-gripper position teleop with a configurable
    /// linear scaling ratio stored as `joint_scales = [ratio]`. Both
    /// channels must have `dof == 1`.
    Parallel,
}

fn default_mapping() -> MappingStrategy {
    MappingStrategy::DirectJoint
}

/// Coordinate frame used for clutch-gated relative Cartesian orientation.
#[derive(Debug, Clone, Copy, Default, Serialize, Deserialize, PartialEq, Eq)]
#[serde(rename_all = "kebab-case")]
pub enum CartesianOrientationFrame {
    /// Apply `R_anchor^-1 * R_current` in the follower tool frame.
    #[default]
    Tool,
    /// Apply `R_current * R_anchor^-1` in the follower base frame.
    Base,
}

fn cartesian_orientation_frame_is_tool(frame: &CartesianOrientationFrame) -> bool {
    *frame == CartesianOrientationFrame::Tool
}

fn default_cartesian_position_scales() -> [f64; 3] {
    [1.0; 3]
}

fn cartesian_position_scales_are_identity(scales: &[f64; 3]) -> bool {
    *scales == default_cartesian_position_scales()
}

fn default_cartesian_base_transform() -> [f64; 7] {
    [0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 1.0]
}

fn cartesian_base_transform_is_identity(transform: &[f64; 7]) -> bool {
    *transform == default_cartesian_base_transform()
}

fn cartesian_base_transform_has_nonzero_quaternion(transform: &[f64; 7]) -> bool {
    transform[3..].iter().any(|value| *value != 0.0)
}

fn default_relative_hold_timeout_ms() -> u64 {
    30
}

fn default_relative_fault_timeout_ms() -> u64 {
    100
}

// (Legacy `TeleopRuntimeConfig` removed; use `TeleopRuntimeConfigV2` instead.)

// ---------------------------------------------------------------------------
// Assembler
// ---------------------------------------------------------------------------

#[derive(Debug, Clone, Serialize, Deserialize)]
pub struct AssemblerConfig {
    /// Maximum wait, in milliseconds, after the controller publishes
    /// `RecordingStop` for every camera's recording packet stream to
    /// emit `EndOfStream`. The encoder normally sends EOS within a
    /// frame interval; the timeout bounds how long a crashed encoder
    /// can pin an episode in the assembler before it is removed.
    #[serde(
        alias = "missing_video_timeout_ms",
        default = "default_missing_eos_timeout_ms"
    )]
    pub missing_eos_timeout_ms: u64,
    #[serde(default = "default_staging_dir")]
    pub staging_dir: String,
    /// Deprecated and unused. The assembler no longer bounds staging-directory
    /// occupancy or tracks in-flight episodes — storage owns the staged file
    /// once `EpisodeReady` is published. Kept only so existing TOML configs that
    /// still set it continue to parse.
    #[serde(default = "default_staging_slots")]
    pub staging_slots: u32,
}

fn default_missing_eos_timeout_ms() -> u64 {
    30_000
}

fn default_staging_slots() -> u32 {
    4
}

fn default_staging_dir() -> String {
    #[cfg(target_os = "linux")]
    {
        return "/dev/shm/rollio".into();
    }

    #[allow(unreachable_code)]
    std::env::temp_dir()
        .join("rollio")
        .to_string_lossy()
        .into_owned()
}

impl Default for AssemblerConfig {
    fn default() -> Self {
        Self {
            missing_eos_timeout_ms: default_missing_eos_timeout_ms(),
            staging_dir: default_staging_dir(),
            staging_slots: default_staging_slots(),
        }
    }
}

impl AssemblerConfig {
    fn validate(&self) -> Result<(), ConfigError> {
        if self.missing_eos_timeout_ms == 0 {
            return Err(ConfigError::Validation(
                "assembler: missing_eos_timeout_ms must be > 0".into(),
            ));
        }
        if self.staging_dir.trim().is_empty() {
            return Err(ConfigError::Validation(
                "assembler: staging_dir must not be empty".into(),
            ));
        }
        if self.staging_slots == 0 {
            return Err(ConfigError::Validation(
                "assembler: staging_slots must be > 0".into(),
            ));
        }
        if self.staging_slots > 64 {
            return Err(ConfigError::Validation(
                "assembler: staging_slots must be <= 64".into(),
            ));
        }
        Ok(())
    }
}

// (Legacy V1 assembler runtime types removed; use the V2 variants in the
// `AssemblerRuntimeConfigV2` family instead.)

// ---------------------------------------------------------------------------
// Encoder
// ---------------------------------------------------------------------------

#[derive(Debug, Clone, Copy, Default, Serialize, Deserialize, PartialEq, Eq)]
#[serde(rename_all = "kebab-case")]
pub enum EncoderCodec {
    #[serde(alias = "libx264", alias = "h264_nvenc", alias = "h264_vaapi")]
    #[default]
    H264,
    #[serde(alias = "libx265", alias = "hevc_nvenc", alias = "hevc_vaapi")]
    H265,
    #[serde(
        alias = "libsvtav1",
        alias = "librav1e",
        alias = "av1_nvenc",
        alias = "av1_vaapi"
    )]
    Av1,
    /// Motion JPEG. Stores one self-contained JPEG per frame; useful as
    /// a low-CPU recording option and for camera-native MJPG passthrough.
    #[serde(alias = "mjpeg")]
    Mjpg,
    Rvl,
}

impl EncoderCodec {
    pub fn as_str(self) -> &'static str {
        match self {
            Self::H264 => "h264",
            Self::H265 => "h265",
            Self::Av1 => "av1",
            Self::Mjpg => "mjpg",
            Self::Rvl => "rvl",
        }
    }
}

#[derive(Debug, Clone, Copy, Serialize, Deserialize, PartialEq, Eq, Default)]
#[serde(rename_all = "kebab-case")]
pub enum EncoderBackend {
    #[default]
    Auto,
    Cpu,
    Nvidia,
    Vaapi,
    /// Bytes-verbatim relay for pre-encoded camera streams (today
    /// only `PixelFormat::H264AnnexB` qualifies). No decode, no scale,
    /// no encode — the session rewrites packet headers (PTS, sequence,
    /// `source_timestamp_us`) and forwards NAL units as-is. Selected
    /// automatically by `Auto` when the input codec matches the
    /// configured output codec; selecting it explicitly without that
    /// match is a session-open error.
    Passthrough,
    /// Horizon Robotics X5 SoC hardware codec backend. Uses the
    /// `libmultimedia` codec API (`hb_mm_mc_*`) for H.264, H.265, and
    /// MJPEG encoding. Camera-native MJPG is normalized and decoded by
    /// the JPU directly to NV12 before encode; BSP-owned decoder planes
    /// are copied into encoder input buffers. Only available on aarch64
    /// boards running the Horizon Linux BSP.
    HorizonX5,
}

/// Final container the assembler muxes encoded packets into for one
/// camera. Derived from the codec via [`container_for`]; not a config
/// knob (the operator picks the codec, the container follows).
#[derive(Debug, Clone, Copy, Serialize, Deserialize, PartialEq, Eq)]
#[serde(rename_all = "kebab-case")]
pub enum ContainerKind {
    Mp4,
    Mkv,
    /// Custom RVL container produced by [`rollio_episode_lerobot::muxer::rvl_frame`].
    /// Byte-identical to the file written by the legacy `RvlSession`.
    RvlNative,
}

impl ContainerKind {
    pub fn extension(self) -> &'static str {
        match self {
            Self::Mp4 => "mp4",
            Self::Mkv => "mkv",
            Self::RvlNative => "rvl",
        }
    }
}

/// Map an `EncoderCodec` to the standard container the assembler uses
/// when muxing its packets. `H264 / H265 / Mjpg` go into MP4 (mov),
/// `Av1` into MKV (matroska), `Rvl` into the in-repo `.rvl` container.
pub fn container_for(codec: EncoderCodec) -> ContainerKind {
    match codec {
        EncoderCodec::H264 | EncoderCodec::H265 | EncoderCodec::Mjpg => ContainerKind::Mp4,
        EncoderCodec::Av1 => ContainerKind::Mkv,
        EncoderCodec::Rvl => ContainerKind::RvlNative,
    }
}

/// Chroma subsampling for the codec input pixel format. `S422` (the
/// default) preserves the native chroma resolution of YUYV / MJPG-422
/// camera sources at the cost of slightly larger files; `S420` mirrors
/// the legacy behaviour and downsamples chroma vertically by 2x.
///
/// The encoder will silently fall back to `S420` when the resolved
/// libav codec / backend pair can't accept 4:2:2 input (older NVENC
/// hardware, libsvtav1, certain VAAPI drivers); the configured default
/// only kicks in where the encoder actually advertises 4:2:2 support.
#[derive(Debug, Clone, Copy, Serialize, Deserialize, PartialEq, Eq, Default)]
#[serde(rename_all = "kebab-case")]
pub enum ChromaSubsampling {
    /// 4:2:0 chroma (legacy default, smallest files, broadest player
    /// compatibility, codec input is YUV420P / NV12).
    #[serde(alias = "420", alias = "yuv420p", alias = "s420")]
    S420,
    /// 4:2:2 chroma (preserves native chroma resolution from YUYV and
    /// MJPG-422 sources, codec input is YUV422P / NV16).
    #[default]
    #[serde(alias = "422", alias = "yuv422p", alias = "s422")]
    S422,
}

/// Color metadata written into the encoded bitstream so downstream
/// players know which color primaries / transfer / matrix to use when
/// converting YUV back to RGB. `Auto` (the default) leaves the fields
/// unset and lets each player guess from the resolution (typically
/// BT.709 for >=720p, BT.601 for SD).
#[derive(Debug, Clone, Copy, Serialize, Deserialize, PartialEq, Eq, Default)]
#[serde(rename_all = "kebab-case")]
pub enum EncoderColorSpace {
    /// Don't write color metadata. Matches the pre-config behaviour and
    /// keeps existing recordings reproducible after this change rolls
    /// out.
    #[default]
    Auto,
    /// BT.709 limited-range (modern HD; recommended for >= 720p).
    #[serde(alias = "bt709", alias = "rec709")]
    Bt709Limited,
    /// BT.601 limited-range (SD; recommended for <= 480p webcam modes).
    #[serde(alias = "bt601", alias = "smpte170m", alias = "rec601")]
    Bt601Limited,
}

#[derive(Debug, Clone, Copy, Serialize, Deserialize, PartialEq, Eq)]
#[serde(rename_all = "kebab-case")]
pub enum EncoderImplementationFamily {
    Libav,
    Rvl,
    HorizonX5,
}

#[derive(Debug, Clone, Copy, Serialize, Deserialize, PartialEq, Eq)]
#[serde(rename_all = "kebab-case")]
pub enum EncoderCapabilityDirection {
    Encode,
    Decode,
}

#[derive(Debug, Clone, Serialize, Deserialize, PartialEq, Eq)]
pub struct EncoderCapability {
    pub codec: EncoderCodec,
    pub implementation: EncoderImplementationFamily,
    pub direction: EncoderCapabilityDirection,
    pub backend: EncoderBackend,
    pub pixel_formats: Vec<PixelFormat>,
    pub available: bool,
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub codec_name: Option<String>,
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub note: Option<String>,
}

#[derive(Debug, Clone, Serialize, Deserialize, PartialEq, Eq, Default)]
pub struct EncoderCapabilityReport {
    #[serde(default)]
    pub codecs: Vec<EncoderCapability>,
}

#[derive(Debug, Clone, Serialize, Deserialize)]
#[serde(from = "EncoderConfigSerde")]
pub struct EncoderConfig {
    pub video_codec: EncoderCodec,
    pub depth_codec: EncoderCodec,
    /// Legacy global backend hint. New code should prefer `video_backend`
    /// and `depth_backend`; this field is preserved so older configs keep
    /// loading and so the per-codec backends fall back to it when unset.
    #[serde(default)]
    pub backend: EncoderBackend,
    /// Backend used for color (and Gray8 fallback) streams. Defaults to
    /// `backend` when omitted from the saved TOML so existing configs keep
    /// the same semantics.
    #[serde(default)]
    pub video_backend: EncoderBackend,
    /// Backend used for depth streams. RVL is CPU-only by construction;
    /// validation rejects non-CPU pairings with `Rvl` to catch
    /// misconfiguration early.
    #[serde(default)]
    pub depth_backend: EncoderBackend,
    /// Codec input chroma subsampling. Default `S422` preserves YUYV /
    /// MJPG-422 chroma; the encoder falls back to `S420` for codec /
    /// backend combinations that can't ingest 4:2:2.
    #[serde(default)]
    pub chroma_subsampling: ChromaSubsampling,
    /// Constant-quality target. Lower = better quality, larger files.
    /// Typical x264/x265 useful range is `0..=51` (`0` = lossless,
    /// `18` ≈ visually lossless, `23` is the libavcodec default,
    /// `28` is "OK for streaming"). Mapped to `cq` for NVENC and to
    /// `qp` (CQP rate-control) for VAAPI. `None` keeps the encoder's
    /// built-in default and matches the pre-config behaviour.
    #[serde(default)]
    pub crf: Option<u8>,
    /// Encoder preset (e.g. `"ultrafast"..="veryslow"` for x264/x265,
    /// numeric `"0".."13"` for SVT-AV1, `"p1".."p7"` for NVENC).
    /// Slower presets trade encoder CPU for either smaller files or
    /// higher quality at the same `crf`. `None` keeps the libavcodec
    /// default (typically `medium` for x264/x265).
    #[serde(default)]
    pub preset: Option<String>,
    /// Codec-specific psychovisual tuning hint (e.g. `"film"`,
    /// `"animation"`, `"grain"`, `"stillimage"` for x264; `"grain"`
    /// or `"psnr"` for x265). `None` keeps the libavcodec default.
    #[serde(default)]
    pub tune: Option<String>,
    /// Codec input bit depth. Currently `8` (default) and `10` are
    /// supported. 10-bit eliminates banding in dark scenes at the cost
    /// of ~25% larger files; requires the host's `libx264` / `libx265`
    /// to be the 10-bit build (most distros ship one that handles
    /// both).
    #[serde(default = "default_bit_depth")]
    pub bit_depth: u8,
    /// Color metadata to write into the bitstream. `Auto` (default)
    /// leaves the fields unset; pick `Bt709Limited` or `Bt601Limited`
    /// to give downstream players a definitive answer.
    #[serde(default)]
    pub color_space: EncoderColorSpace,
    #[serde(default = "default_queue_size")]
    pub queue_size: u32,
    /// `[encoder.preview]` sub-block. Owns every preview-only
    /// production knob (size, fps, codec, jpeg_quality, output_mode).
    #[serde(default)]
    pub preview: EncoderPreviewConfig,
}

#[derive(Debug, Deserialize)]
struct EncoderConfigSerde {
    #[serde(default)]
    codec: Option<EncoderCodec>,
    #[serde(default)]
    video_codec: Option<EncoderCodec>,
    #[serde(default)]
    depth_codec: Option<EncoderCodec>,
    #[serde(default)]
    backend: EncoderBackend,
    #[serde(default)]
    video_backend: Option<EncoderBackend>,
    #[serde(default)]
    depth_backend: Option<EncoderBackend>,
    #[serde(default)]
    chroma_subsampling: ChromaSubsampling,
    #[serde(default)]
    crf: Option<u8>,
    #[serde(default)]
    preset: Option<String>,
    #[serde(default)]
    tune: Option<String>,
    #[serde(default = "default_bit_depth")]
    bit_depth: u8,
    #[serde(default)]
    color_space: EncoderColorSpace,
    #[serde(default = "default_queue_size")]
    queue_size: u32,
    #[serde(default)]
    preview: EncoderPreviewConfig,
}

impl From<EncoderConfigSerde> for EncoderConfig {
    fn from(value: EncoderConfigSerde) -> Self {
        let legacy_codec = value.codec;
        let video_codec = value.video_codec.or(legacy_codec).unwrap_or_default();
        let depth_codec = value
            .depth_codec
            .or(legacy_codec)
            .unwrap_or_else(default_depth_codec);
        // Per-codec backends inherit from the legacy global field so
        // existing TOML files keep producing exactly the same encoder
        // configuration. The wizard always fills the per-codec fields
        // explicitly going forward.
        let video_backend = value.video_backend.unwrap_or(value.backend);
        let depth_backend = value
            .depth_backend
            .unwrap_or_else(|| default_backend_for_codec(depth_codec, value.backend));
        Self {
            video_codec,
            depth_codec,
            backend: value.backend,
            video_backend,
            depth_backend,
            chroma_subsampling: value.chroma_subsampling,
            crf: value.crf,
            preset: value.preset,
            tune: value.tune,
            bit_depth: value.bit_depth,
            color_space: value.color_space,
            queue_size: value.queue_size,
            preview: value.preview,
        }
    }
}

/// Pick a default backend for a codec when the saved TOML does not specify
/// one explicitly. RVL has no GPU acceleration path, so we force CPU even
/// when the legacy global `backend` requests something else; this avoids a
/// validation error on a project that was migrated from the
/// pre-per-codec-backend schema.
fn default_backend_for_codec(codec: EncoderCodec, fallback: EncoderBackend) -> EncoderBackend {
    if codec == EncoderCodec::Rvl
        && matches!(fallback, EncoderBackend::Nvidia | EncoderBackend::Vaapi)
    {
        EncoderBackend::Cpu
    } else {
        fallback
    }
}

fn default_queue_size() -> u32 {
    32
}

fn default_bit_depth() -> u8 {
    8
}

impl Default for EncoderConfig {
    fn default() -> Self {
        let video_codec = EncoderCodec::default();
        let depth_codec = default_depth_codec();
        let backend = EncoderBackend::default();
        Self {
            video_codec,
            depth_codec,
            backend,
            video_backend: backend,
            depth_backend: default_backend_for_codec(depth_codec, backend),
            chroma_subsampling: ChromaSubsampling::default(),
            crf: None,
            preset: None,
            tune: None,
            bit_depth: default_bit_depth(),
            color_space: EncoderColorSpace::default(),
            queue_size: default_queue_size(),
            preview: EncoderPreviewConfig::default(),
        }
    }
}

impl EncoderConfig {
    pub fn codec_for_pixel_format(&self, pixel_format: PixelFormat) -> EncoderCodec {
        match pixel_format {
            PixelFormat::Depth16 => self.depth_codec,
            // Gray8 (e.g. RealSense infrared) is plain monochrome video.
            // It nominally shares depth_codec, but the RVL encoder is
            // depth-specific and physically rejects non-depth16 frames, so
            // fall back to video_codec when depth_codec=rvl. Without this
            // fallback the infrared encoder process exits at episode start
            // with `rvl requires depth16 frames, got Gray8`.
            PixelFormat::Gray8 => self.depth_codec_with_gray8_fallback(),
            _ => self.video_codec,
        }
    }

    /// Resolve the encoder backend that should be paired with the codec
    /// produced by [`Self::codec_for_pixel_format`]. Color streams use
    /// `video_backend`; depth streams use `depth_backend`. Gray8 fallbacks
    /// follow the same rule as the codec fallback so an infrared channel
    /// re-routed to the video codec also gets the video backend.
    pub fn backend_for_pixel_format(&self, pixel_format: PixelFormat) -> EncoderBackend {
        match pixel_format {
            PixelFormat::Depth16 => self.depth_backend,
            PixelFormat::Gray8 => {
                if self.depth_codec == EncoderCodec::Rvl {
                    self.video_backend
                } else {
                    self.depth_backend
                }
            }
            _ => self.video_backend,
        }
    }

    fn depth_codec_with_gray8_fallback(&self) -> EncoderCodec {
        if self.depth_codec == EncoderCodec::Rvl {
            self.video_codec
        } else {
            self.depth_codec
        }
    }

    /// Container that the assembler will mux this encoder's video
    /// codec into. Derived from the codec via [`container_for`]; not a
    /// configurable knob anymore (the operator picks the codec, the
    /// container follows).
    pub fn resolved_container(&self) -> ContainerKind {
        container_for(self.video_codec)
    }

    pub fn resolved_depth_container(&self) -> ContainerKind {
        container_for(self.depth_codec)
    }

    fn validate(&self) -> Result<(), ConfigError> {
        if self.queue_size == 0 {
            return Err(ConfigError::Validation(
                "encoder: queue_size must be > 0".into(),
            ));
        }
        if let Some(crf) = self.crf {
            if crf > 51 {
                return Err(ConfigError::Validation(format!(
                    "encoder: crf must be in 0..=51, got {crf}"
                )));
            }
        }
        if !(self.bit_depth == 8 || self.bit_depth == 10) {
            return Err(ConfigError::Validation(format!(
                "encoder: bit_depth must be 8 or 10, got {}",
                self.bit_depth
            )));
        }
        if let Some(preset) = self.preset.as_deref() {
            if preset.trim().is_empty() {
                return Err(ConfigError::Validation(
                    "encoder: preset must not be an empty string (omit the field to use the libavcodec default)".into(),
                ));
            }
        }
        if let Some(tune) = self.tune.as_deref() {
            if tune.trim().is_empty() {
                return Err(ConfigError::Validation(
                    "encoder: tune must not be an empty string (omit the field to use the libavcodec default)".into(),
                ));
            }
        }
        // The previous `Rvl + (Nvidia|Vaapi) → error` validation lived
        // here; it was removed once the encoder crate split depth and
        // color into separate backend traits (see
        // `encoder/src/backend/{color,depth}`). RVL now flows through
        // `DepthBackendRegistry` and never sees `EncoderBackend`, so
        // the pairing isn't representable. Don't reintroduce this
        // check unless the runtime regains a unified backend axis.
        self.preview.validate()?;
        Ok(())
    }
}

fn default_depth_codec() -> EncoderCodec {
    EncoderCodec::Rvl
}

// ---------------------------------------------------------------------------
// Encoder role + preview block
// ---------------------------------------------------------------------------

/// Selects which runtime an instance of `rollio-encoder` runs. The
/// controller spawns up to two encoders per camera channel (one
/// recording, one preview); the role discriminator decides which
/// fields on `EncoderRuntimeConfigV2` are required.
#[derive(Debug, Clone, Copy, PartialEq, Eq, Serialize, Deserialize, Default)]
#[serde(rename_all = "kebab-case")]
pub enum EncoderRole {
    /// Episode-scoped encoder: subscribes to ControlEvent, opens a
    /// codec session on `RecordingStart`, publishes packets to the
    /// per-camera `recording-packets` topic, and emits `EndOfStream` on
    /// `RecordingStop`.
    #[default]
    Recording,
    /// Always-on encoder: ignores RecordingStart/Stop, listens to the
    /// per-camera `preview-control` topic, and publishes either
    /// encoded preview packets or JPEG bytes depending on
    /// `[encoder.preview] output_mode`.
    Preview,
}

impl EncoderRole {
    pub fn as_str(self) -> &'static str {
        match self {
            Self::Recording => "recording",
            Self::Preview => "preview",
        }
    }
}

/// Project-level preview output mode. Selects which preview transport
/// the encoder emits and which iceoryx2 topic the visualizer
/// subscribes to.
#[derive(Debug, Clone, Copy, PartialEq, Eq, Serialize, Deserialize, Default)]
#[serde(rename_all = "kebab-case")]
pub enum PreviewOutputMode {
    /// Encoder publishes one self-contained JPEG per preview frame on
    /// `…/preview-jpeg`. Visualizer bridges JPEG bytes verbatim; web
    /// UI renders via `<img>`.
    Jpeg,
    /// Encoder publishes encoded packets (H.264 for color channels,
    /// RVL for depth) on `…/preview-config` + `…/preview-packets`.
    /// Visualizer relays as new binary WS message kinds; web UI
    /// decodes via WebCodecs.
    #[default]
    Encoded,
}

impl PreviewOutputMode {
    pub fn as_str(self) -> &'static str {
        match self {
            Self::Jpeg => "jpeg",
            Self::Encoded => "encoded",
        }
    }
}

#[derive(Debug, Clone, Copy, PartialEq, Eq, Serialize, Deserialize, Default)]
#[serde(rename_all = "kebab-case")]
pub enum PreviewResizePolicy {
    #[default]
    Dynamic,
    FixedSource,
}

impl PreviewResizePolicy {
    pub fn as_str(self) -> &'static str {
        match self {
            Self::Dynamic => "dynamic",
            Self::FixedSource => "fixed-source",
        }
    }

    pub fn is_resizable(self) -> bool {
        self == Self::Dynamic
    }
}

/// `[encoder.preview]` project-config block. Owns every preview-only
/// production setting (size, fps, quality, codec). Recording knobs
/// stay on `[encoder]`.
#[derive(Debug, Clone, Serialize, Deserialize)]
pub struct EncoderPreviewConfig {
    #[serde(default)]
    pub output_mode: PreviewOutputMode,
    /// Color/IR preview codec. Only `H264` is allowed when
    /// `output_mode = Encoded` (validated). Ignored when
    /// `output_mode = Jpeg` (the encoder always JPEG-encodes its
    /// internal RGB24 buffer).
    #[serde(default = "default_preview_color_codec")]
    pub color_codec: EncoderCodec,
    /// Depth preview codec. Only `Rvl` is allowed when
    /// `output_mode = Encoded` (validated). Ignored when
    /// `output_mode = Jpeg` (depth → grayscale RGB24 → JPEG).
    #[serde(default = "default_preview_depth_codec")]
    pub depth_codec: EncoderCodec,
    #[serde(default)]
    pub backend: EncoderBackend,
    #[serde(default = "default_preview_width")]
    pub width: u32,
    #[serde(default = "default_preview_height")]
    pub height: u32,
    #[serde(default = "default_preview_fps")]
    pub fps: u32,
    #[serde(default = "default_preview_gop_seconds")]
    pub gop_seconds: u32,
    /// CRF / quality knob for the preview codec. Tuned to favour
    /// low-CPU low-latency encoding rather than archival quality.
    #[serde(default = "default_preview_crf")]
    pub crf: Option<u8>,
    #[serde(default = "default_preview_jpeg_quality")]
    pub jpeg_quality: i32,
}

fn default_preview_color_codec() -> EncoderCodec {
    EncoderCodec::H264
}

fn default_preview_depth_codec() -> EncoderCodec {
    EncoderCodec::Rvl
}

fn default_preview_width() -> u32 {
    320
}

fn default_preview_height() -> u32 {
    240
}

fn default_preview_fps() -> u32 {
    15
}

fn default_preview_gop_seconds() -> u32 {
    1
}

fn default_preview_crf() -> Option<u8> {
    Some(26)
}

fn default_preview_jpeg_quality() -> i32 {
    50
}

impl Default for EncoderPreviewConfig {
    fn default() -> Self {
        Self {
            output_mode: PreviewOutputMode::default(),
            color_codec: default_preview_color_codec(),
            depth_codec: default_preview_depth_codec(),
            backend: EncoderBackend::default(),
            width: default_preview_width(),
            height: default_preview_height(),
            fps: default_preview_fps(),
            gop_seconds: default_preview_gop_seconds(),
            crf: default_preview_crf(),
            jpeg_quality: default_preview_jpeg_quality(),
        }
    }
}

impl EncoderPreviewConfig {
    fn validate(&self) -> Result<(), ConfigError> {
        if self.width == 0 || self.height == 0 {
            return Err(ConfigError::Validation(
                "encoder.preview: width and height must be > 0".into(),
            ));
        }
        if self.fps == 0 || self.fps > 1000 {
            return Err(ConfigError::Validation(format!(
                "encoder.preview: fps must be 1..1000, got {}",
                self.fps
            )));
        }
        if self.gop_seconds == 0 {
            return Err(ConfigError::Validation(
                "encoder.preview: gop_seconds must be > 0".into(),
            ));
        }
        if let Some(crf) = self.crf {
            if crf > 51 {
                return Err(ConfigError::Validation(format!(
                    "encoder.preview: crf must be 0..=51, got {crf}"
                )));
            }
        }
        if !(1..=100).contains(&self.jpeg_quality) {
            return Err(ConfigError::Validation(
                "encoder.preview: jpeg_quality must be 1..100".into(),
            ));
        }
        if self.output_mode == PreviewOutputMode::Encoded && self.color_codec != EncoderCodec::H264
        {
            return Err(ConfigError::Validation(format!(
                "encoder.preview: output_mode=encoded requires color_codec=h264, got {}",
                self.color_codec.as_str()
            )));
        }
        if self.output_mode == PreviewOutputMode::Encoded && self.depth_codec != EncoderCodec::Rvl {
            return Err(ConfigError::Validation(format!(
                "encoder.preview: output_mode=encoded requires depth_codec=rvl, got {}",
                self.depth_codec.as_str()
            )));
        }
        Ok(())
    }
}

// (Legacy `EncoderRuntimeConfig` removed; use `EncoderRuntimeConfigV2`.)

// ---------------------------------------------------------------------------
// Storage
// ---------------------------------------------------------------------------

#[derive(Debug, Clone, Serialize, Deserialize)]
pub struct StorageConfig {
    pub backend: StorageBackend,
    pub output_path: Option<String>,
    pub endpoint: Option<String>,
    #[serde(default = "default_storage_queue_size")]
    pub queue_size: u32,
    pub dataloop_token: Option<String>,
    pub dataloop_project_id: Option<String>,
    /// Persistent local directory the dataloop backend spills episodes into
    /// when a direct upload from the (RAM-backed) staging dir fails.
    /// `rollio-storage-dataloop` drains it while the storage process is
    /// running. Defaults to `/var/lib/rollio/upload-spool`.
    #[serde(default = "default_spill_dir")]
    pub spill_dir: Option<String>,
}

fn default_storage_queue_size() -> u32 {
    32
}

fn default_spill_dir() -> Option<String> {
    Some("/var/lib/rollio/upload-spool".into())
}

impl Default for StorageConfig {
    fn default() -> Self {
        Self {
            backend: StorageBackend::default(),
            output_path: Some("./output".into()),
            endpoint: None,
            queue_size: default_storage_queue_size(),
            dataloop_token: None,
            dataloop_project_id: None,
            spill_dir: default_spill_dir(),
        }
    }
}

impl StorageConfig {
    fn validate(&self) -> Result<(), ConfigError> {
        if self.queue_size == 0 {
            return Err(ConfigError::Validation(
                "storage: queue_size must be > 0".into(),
            ));
        }
        match self.backend {
            StorageBackend::Local => {
                if self
                    .output_path
                    .as_deref()
                    .is_none_or(|path| path.trim().is_empty())
                {
                    return Err(ConfigError::Validation(
                        "storage: local backend requires output_path".into(),
                    ));
                }
            }
            StorageBackend::Http => {
                if self
                    .endpoint
                    .as_deref()
                    .is_none_or(|endpoint| endpoint.trim().is_empty())
                {
                    return Err(ConfigError::Validation(
                        "storage: http backend requires endpoint".into(),
                    ));
                }
            }
            StorageBackend::Dataloop => {}
        }

        Ok(())
    }
}

#[derive(Debug, Clone, Copy, Default, Serialize, Deserialize, PartialEq, Eq)]
#[serde(rename_all = "lowercase")]
pub enum StorageBackend {
    #[default]
    Local,
    Http,
    Dataloop,
}

#[derive(Debug, Clone, Serialize, Deserialize)]
pub struct StorageRuntimeConfig {
    pub process_id: String,
    pub backend: StorageBackend,
    #[serde(default)]
    pub state_id: Option<String>,
    pub output_path: Option<String>,
    pub endpoint: Option<String>,
    #[serde(default = "default_storage_queue_size")]
    pub queue_size: u32,
    pub dataloop_token: Option<String>,
    pub dataloop_project_id: Option<String>,
    /// See `StorageConfig::spill_dir`.
    #[serde(default = "default_spill_dir")]
    pub spill_dir: Option<String>,
}

impl StorageRuntimeConfig {
    pub fn from_file(path: &Path) -> Result<Self, ConfigError> {
        let text = std::fs::read_to_string(path)?;
        text.parse()
    }

    pub fn validate(&self) -> Result<(), ConfigError> {
        if self.process_id.trim().is_empty() {
            return Err(ConfigError::Validation(
                "storage runtime: process_id must not be empty".into(),
            ));
        }
        StorageConfig {
            backend: self.backend,
            output_path: self.output_path.clone(),
            endpoint: self.endpoint.clone(),
            queue_size: self.queue_size,
            dataloop_token: self.dataloop_token.clone(),
            dataloop_project_id: self.dataloop_project_id.clone(),
            spill_dir: self.spill_dir.clone(),
        }
        .validate()
    }
}

impl FromStr for StorageRuntimeConfig {
    type Err = ConfigError;

    fn from_str(s: &str) -> Result<Self, Self::Err> {
        let config: StorageRuntimeConfig = toml::from_str(s)?;
        config.validate()?;
        Ok(config)
    }
}

// ---------------------------------------------------------------------------
// Monitor
// ---------------------------------------------------------------------------

#[derive(Debug, Clone, Serialize, Deserialize)]
pub struct ControllerConfig {
    #[serde(default = "default_shutdown_timeout_ms")]
    pub shutdown_timeout_ms: u64,
    #[serde(default = "default_child_poll_interval_ms")]
    pub child_poll_interval_ms: u64,
}

fn default_shutdown_timeout_ms() -> u64 {
    30_000
}

fn default_child_poll_interval_ms() -> u64 {
    100
}

impl Default for ControllerConfig {
    fn default() -> Self {
        Self {
            shutdown_timeout_ms: default_shutdown_timeout_ms(),
            child_poll_interval_ms: default_child_poll_interval_ms(),
        }
    }
}

impl ControllerConfig {
    pub fn validate(&self) -> Result<(), ConfigError> {
        if self.shutdown_timeout_ms == 0 {
            return Err(ConfigError::Validation(
                "controller: shutdown_timeout_ms must be > 0".into(),
            ));
        }
        if self.child_poll_interval_ms == 0 {
            return Err(ConfigError::Validation(
                "controller: child_poll_interval_ms must be > 0".into(),
            ));
        }
        Ok(())
    }
}

#[derive(Debug, Clone, Serialize, Deserialize)]
pub struct VisualizerRuntimeConfig {
    #[serde(default = "default_visualizer_port")]
    pub port: u16,
    #[serde(default)]
    pub cameras: Vec<String>,
    #[serde(default)]
    pub robots: Vec<String>,
    /// Preview transport this visualizer is wired up to bridge.
    /// Must match the project-level `[encoder.preview] output_mode`
    /// chosen by the controller; cross-validated by the controller.
    #[serde(default)]
    pub preview_output_mode: PreviewOutputMode,
}

fn default_visualizer_port() -> u16 {
    19090
}

impl Default for VisualizerRuntimeConfig {
    fn default() -> Self {
        Self {
            port: default_visualizer_port(),
            cameras: Vec::new(),
            robots: Vec::new(),
            preview_output_mode: PreviewOutputMode::default(),
        }
    }
}

impl VisualizerRuntimeConfig {
    pub fn validate(&self) -> Result<(), ConfigError> {
        if self.port == 0 {
            return Err(ConfigError::Validation(
                "visualizer: port must be > 0".into(),
            ));
        }
        Ok(())
    }
}

impl FromStr for VisualizerRuntimeConfig {
    type Err = ConfigError;

    fn from_str(s: &str) -> Result<Self, Self::Err> {
        let config: VisualizerRuntimeConfig = toml::from_str(s)?;
        config.validate()?;
        Ok(config)
    }
}

#[derive(Debug, Clone, Copy, Default, Serialize, Deserialize, PartialEq, Eq)]
#[serde(rename_all = "kebab-case")]
pub enum UiAppMode {
    #[default]
    Collect,
    Setup,
}

fn default_ui_app_mode() -> UiAppMode {
    UiAppMode::Collect
}

#[derive(Debug, Clone, Serialize, Deserialize)]
pub struct UiRuntimeConfig {
    /// Optional explicit upstream URL for the control plane WebSocket
    /// (proxied at `/ws/control`). Defaults to
    /// `ws://127.0.0.1:<controller-control-port>` when the controller
    /// derives the runtime config; runtime callers must populate it before
    /// passing into `rollio-web-gateway`.
    pub control_websocket_url: Option<String>,
    /// Optional explicit upstream URL for the preview plane WebSocket
    /// (proxied at `/ws/preview`). Defaults to
    /// `ws://127.0.0.1:<visualizer-port>`.
    pub preview_websocket_url: Option<String>,
    #[serde(default = "default_ui_app_mode")]
    pub app_mode: UiAppMode,
    #[serde(default = "default_ui_http_host")]
    pub http_host: String,
    #[serde(default = "default_ui_http_port")]
    pub http_port: u16,
    /// Single-click action key (FSM advance). Default `"s"`.
    #[serde(default = "default_ui_trigger_key")]
    pub trigger_key: String,
    /// Double-click action key (cancel/abort). Default `"x"`.
    #[serde(default = "default_ui_abort_key")]
    pub abort_key: String,
}

fn default_ui_http_host() -> String {
    // `0.0.0.0` so the web gateway is reachable from every interface by
    // default. Operators that want to lock it down to loopback can edit
    // the field in the wizard's settings step (or the saved TOML).
    "0.0.0.0".into()
}

fn default_ui_http_port() -> u16 {
    3000
}

fn default_ui_trigger_key() -> String {
    "s".into()
}

fn default_ui_abort_key() -> String {
    "x".into()
}

impl Default for UiRuntimeConfig {
    fn default() -> Self {
        Self {
            control_websocket_url: None,
            preview_websocket_url: None,
            app_mode: default_ui_app_mode(),
            http_host: default_ui_http_host(),
            http_port: default_ui_http_port(),
            trigger_key: default_ui_trigger_key(),
            abort_key: default_ui_abort_key(),
        }
    }
}

impl UiRuntimeConfig {
    pub fn validate(&self) -> Result<(), ConfigError> {
        for (label, url) in [
            ("control_websocket_url", &self.control_websocket_url),
            ("preview_websocket_url", &self.preview_websocket_url),
        ] {
            if let Some(url) = url {
                if url.trim().is_empty() {
                    return Err(ConfigError::Validation(format!(
                        "ui: {label} must not be empty"
                    )));
                }
            }
        }

        if self.http_host.trim().is_empty() {
            return Err(ConfigError::Validation(
                "ui: http_host must not be empty".into(),
            ));
        }
        if self.http_port == 0 {
            return Err(ConfigError::Validation(
                "ui: http_port must be greater than zero".into(),
            ));
        }

        let mut seen = HashSet::new();
        for (label, key) in [
            ("trigger_key", &self.trigger_key),
            ("abort_key", &self.abort_key),
        ] {
            let normalized = normalize_ui_key(label, key)?;
            if normalized == "d" || normalized == "r" {
                return Err(ConfigError::Validation(format!(
                    "ui: {label} conflicts with reserved UI shortcut \"{normalized}\""
                )));
            }
            if !seen.insert(normalized.clone()) {
                return Err(ConfigError::Validation(format!(
                    "ui: duplicate key binding \"{normalized}\""
                )));
            }
        }
        Ok(())
    }
}

fn normalize_ui_key(label: &str, raw: &str) -> Result<String, ConfigError> {
    let trimmed = raw.trim();
    if trimmed.is_empty() {
        return Err(ConfigError::Validation(format!(
            "ui: {label} must not be empty"
        )));
    }

    let mut chars = trimmed.chars();
    let ch = chars.next().ok_or_else(|| {
        ConfigError::Validation(format!("ui: {label} must be a single printable character"))
    })?;
    if chars.next().is_some() {
        return Err(ConfigError::Validation(format!(
            "ui: {label} must be a single printable character"
        )));
    }
    if ch.is_control() {
        return Err(ConfigError::Validation(format!(
            "ui: {label} must be a printable character"
        )));
    }
    Ok(ch.to_ascii_lowercase().to_string())
}

impl FromStr for UiRuntimeConfig {
    type Err = ConfigError;

    fn from_str(s: &str) -> Result<Self, Self::Err> {
        let config: UiRuntimeConfig = toml::from_str(s)?;
        config.validate()?;
        Ok(config)
    }
}

// (Legacy V1 topic / process-id helpers removed; the V2 equivalents
// (`encoder_process_id_v2`, `camera_frames_topic_v2`, etc.) live further
// down in this file alongside the channel-aware bus contract.)

#[derive(Debug, Clone, Serialize, Deserialize)]
pub struct MonitorConfig {
    #[serde(default = "default_metrics_freq")]
    pub metrics_frequency_hz: f64,
    #[serde(default)]
    pub thresholds: std::collections::HashMap<String, ThresholdGroup>,
}

fn default_metrics_freq() -> f64 {
    1.0
}

impl Default for MonitorConfig {
    fn default() -> Self {
        Self {
            metrics_frequency_hz: default_metrics_freq(),
            thresholds: HashMap::new(),
        }
    }
}

impl MonitorConfig {
    fn validate(&self) -> Result<(), ConfigError> {
        if !self.metrics_frequency_hz.is_finite() || self.metrics_frequency_hz <= 0.0 {
            return Err(ConfigError::Validation(
                "monitor: metrics_frequency_hz must be a positive finite number".into(),
            ));
        }

        for (process_id, thresholds) in &self.thresholds {
            if process_id.trim().is_empty() {
                return Err(ConfigError::Validation(
                    "monitor: threshold group names must not be empty".into(),
                ));
            }
            for (metric_name, threshold) in thresholds {
                if metric_name.trim().is_empty() {
                    return Err(ConfigError::Validation(format!(
                        "monitor: threshold metric name must not be empty in group \"{process_id}\""
                    )));
                }
                threshold.validate(process_id, metric_name)?;
            }
        }

        Ok(())
    }
}

/// Thresholds keyed by metric name within a given process.
pub type ThresholdGroup = HashMap<String, ThresholdDef>;

#[derive(Debug, Clone, Serialize, Deserialize)]
pub struct ThresholdDef {
    pub explanation: String,
    pub gt: Option<f64>,
    pub lt: Option<f64>,
    pub gte: Option<f64>,
    pub lte: Option<f64>,
    pub outside: Option<[f64; 2]>,
    pub inside: Option<[f64; 2]>,
    pub occurred: Option<bool>,
    pub gap: Option<f64>,
    pub repeated: Option<bool>,
}

impl ThresholdDef {
    fn validate(&self, process_id: &str, metric_name: &str) -> Result<(), ConfigError> {
        if self.explanation.trim().is_empty() {
            return Err(ConfigError::Validation(format!(
                "monitor: threshold \"{process_id}.{metric_name}\" requires an explanation"
            )));
        }

        let configured_conditions = [
            self.gt.is_some(),
            self.lt.is_some(),
            self.gte.is_some(),
            self.lte.is_some(),
            self.outside.is_some(),
            self.inside.is_some(),
            self.occurred.is_some(),
            self.gap.is_some(),
            self.repeated.is_some(),
        ]
        .into_iter()
        .filter(|value| *value)
        .count();

        if configured_conditions == 0 {
            return Err(ConfigError::Validation(format!(
                "monitor: threshold \"{process_id}.{metric_name}\" must declare at least one condition"
            )));
        }

        Ok(())
    }
}

// ---------------------------------------------------------------------------
// Sprint Extra A hierarchical device-binary config
// ---------------------------------------------------------------------------

/// Configuration for the single `rollio-cora-bridge` participant.
///
/// `publish_episode_state` opts the bridge into mirroring the controller's
/// `control/episode-status` onto the Cora DDS topic `rt/web_recorder/states`
/// (`std_msgs/String`: `"idle"`/`"recording"`/`"pending"`). When set, the
/// controller starts the bridge even in setups without a relay-based cora
/// device and passes `--publish-recorder-state` to it. Interactive setup
/// enables the option by default; configs loaded without this section retain
/// the disabled default for backward compatibility.
#[derive(Debug, Clone, Default, Serialize, Deserialize, PartialEq, Eq)]
#[serde(rename_all = "kebab-case")]
pub struct CoraBridgeConfig {
    #[serde(default)]
    pub publish_episode_state: bool,
}

#[derive(Debug, Clone, Serialize, Deserialize)]
#[serde(from = "ProjectConfigSerde")]
pub struct ProjectConfig {
    pub project_name: String,
    pub mode: CollectionMode,
    pub episode: EpisodeConfig,
    pub devices: Vec<BinaryDeviceConfig>,
    #[serde(default)]
    pub pairings: Vec<ChannelPairingConfig>,
    #[serde(default)]
    pub control_groups: Vec<TeleopControlGroupConfig>,
    #[serde(default)]
    pub assembler: AssemblerConfig,
    pub storage: StorageConfig,
    #[serde(default)]
    pub monitor: MonitorConfig,
    #[serde(default)]
    pub controller: ControllerConfig,
    #[serde(default)]
    pub visualizer: VisualizerConfig,
    #[serde(default)]
    pub ui: UiRuntimeConfig,
    #[serde(default)]
    pub runtime: RuntimeConfig,
    #[serde(default)]
    pub cora_bridge: CoraBridgeConfig,
}

/// Process-wide runtime knobs that aren't tied to a single subsystem.
///
/// Currently just `advanced_pipeline_logs`, a switch the encoder /
/// visualizer / assembler consult to decide whether to emit verbose
/// per-frame telemetry. The controller forwards the value to child
/// processes via the `ROLLIO_ADVANCED_PIPELINE_LOGS` env var so the
/// subsystems don't need to re-parse the project TOML.
#[derive(Debug, Clone, Default, Serialize, Deserialize, PartialEq, Eq)]
pub struct RuntimeConfig {
    #[serde(default)]
    pub advanced_pipeline_logs: bool,
}

impl RuntimeConfig {
    pub const ENV_ADVANCED_PIPELINE_LOGS: &'static str = "ROLLIO_ADVANCED_PIPELINE_LOGS";

    /// True if the calling process inherited `ROLLIO_ADVANCED_PIPELINE_LOGS`
    /// set to a truthy value (`1`, `true`, `yes`, case-insensitive).
    pub fn advanced_pipeline_logs_enabled() -> bool {
        std::env::var(Self::ENV_ADVANCED_PIPELINE_LOGS)
            .ok()
            .map(|v| matches!(v.trim().to_ascii_lowercase().as_str(), "1" | "true" | "yes"))
            .unwrap_or(false)
    }
}

#[derive(Debug, Deserialize)]
struct ProjectConfigSerde {
    #[serde(default = "default_project_name")]
    project_name: String,
    #[serde(default)]
    mode: Option<CollectionMode>,
    episode: EpisodeConfig,
    devices: Vec<BinaryDeviceConfig>,
    #[serde(default)]
    pairings: Vec<ChannelPairingConfig>,
    #[serde(default)]
    control_groups: Vec<TeleopControlGroupConfig>,
    #[serde(default)]
    assembler: AssemblerConfig,
    storage: StorageConfig,
    #[serde(default)]
    monitor: MonitorConfig,
    #[serde(default)]
    controller: ControllerConfig,
    #[serde(default)]
    visualizer: VisualizerConfig,
    #[serde(default)]
    ui: UiRuntimeConfig,
    #[serde(default)]
    runtime: RuntimeConfig,
    #[serde(default)]
    cora_bridge: CoraBridgeConfig,
}

impl From<ProjectConfigSerde> for ProjectConfig {
    fn from(value: ProjectConfigSerde) -> Self {
        let mode = value
            .mode
            .unwrap_or_else(|| infer_collection_mode_v2(&value.pairings));
        Self {
            project_name: value.project_name,
            mode,
            episode: value.episode,
            devices: value.devices,
            pairings: value.pairings,
            control_groups: value.control_groups,
            assembler: value.assembler,
            storage: value.storage,
            monitor: value.monitor,
            controller: value.controller,
            visualizer: value.visualizer,
            ui: value.ui,
            runtime: value.runtime,
            cora_bridge: value.cora_bridge,
        }
    }
}

fn infer_collection_mode_v2(_pairings: &[ChannelPairingConfig]) -> CollectionMode {
    // Teleop is the only collection mode the setup wizard exposes; the
    // implicit default for any project (with or without pairings) is
    // teleop. Intervention configs left over from older saves still
    // round-trip through the explicit `mode = "intervention"` TOML key.
    CollectionMode::Teleop
}

#[derive(Debug, Clone, Serialize, Deserialize)]
pub struct BinaryDeviceConfig {
    pub name: String,
    #[serde(default)]
    pub executable: Option<String>,
    pub driver: String,
    pub id: String,
    pub bus_root: String,
    /// DDS domain id (Cora bridge only). When `None` the bridge consults
    /// `ROLLIO_DDS_DOMAIN_ID` and finally the SDK default.
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub dds_domain_id: Option<u32>,
    /// DDS shared-memory transport segment size in bytes; 0 is rejected.
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub dds_shm_segment_size: Option<u32>,
    /// Cora DDS callback thread pool size; 0 keeps the SDK default.
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub dds_callback_threads: Option<u32>,
    #[serde(default)]
    pub channels: Vec<DeviceChannelConfigV2>,
    #[serde(flatten, default)]
    pub extra: toml::Table,
}

impl BinaryDeviceConfig {
    pub fn from_file(path: &Path) -> Result<Self, ConfigError> {
        let text = std::fs::read_to_string(path)?;
        text.parse()
    }

    pub fn validate(&self) -> Result<(), ConfigError> {
        if self.name.trim().is_empty() {
            return Err(ConfigError::Validation(
                "device: name must not be empty".into(),
            ));
        }
        if self.driver.trim().is_empty() {
            return Err(ConfigError::Validation(format!(
                "device \"{}\": driver must not be empty",
                self.name
            )));
        }
        if self
            .executable
            .as_deref()
            .is_some_and(|value| value.trim().is_empty())
        {
            return Err(ConfigError::Validation(format!(
                "device \"{}\": executable must not be empty when set",
                self.name
            )));
        }
        if self.id.trim().is_empty() {
            return Err(ConfigError::Validation(format!(
                "device \"{}\": id must not be empty",
                self.name
            )));
        }
        if self.bus_root.trim().is_empty() {
            return Err(ConfigError::Validation(format!(
                "device \"{}\": bus_root must not be empty",
                self.name
            )));
        }
        if self.channels.is_empty() {
            return Err(ConfigError::Validation(format!(
                "device \"{}\": at least one [[devices.channels]] entry is required",
                self.name
            )));
        }
        let mut channel_types = HashSet::new();
        for channel in &self.channels {
            if !channel_types.insert(channel.channel_type.as_str()) {
                return Err(ConfigError::Validation(format!(
                    "device \"{}\": duplicate channel_type \"{}\"",
                    self.name, channel.channel_type
                )));
            }
            channel.validate(self)?;
        }
        Ok(())
    }

    pub fn channel_named(&self, channel_type: &str) -> Option<&DeviceChannelConfigV2> {
        self.channels
            .iter()
            .find(|channel| channel.channel_type == channel_type)
    }
}

impl FromStr for BinaryDeviceConfig {
    type Err = ConfigError;

    fn from_str(s: &str) -> Result<Self, Self::Err> {
        let config: BinaryDeviceConfig = toml::from_str(s)?;
        config.validate()?;
        Ok(config)
    }
}

/// Per-channel recording encoder configuration. All fields are optional;
/// omitted fields use sensible defaults matching the old global `[encoder]`
/// defaults.
#[derive(Debug, Clone, Serialize, Deserialize, Default)]
pub struct ChannelRecordConfig {
    #[serde(default)]
    pub video_codec: Option<EncoderCodec>,
    #[serde(default)]
    pub depth_codec: Option<EncoderCodec>,
    #[serde(default)]
    pub backend: Option<EncoderBackend>,
    #[serde(default)]
    pub video_backend: Option<EncoderBackend>,
    #[serde(default)]
    pub depth_backend: Option<EncoderBackend>,
    #[serde(default)]
    pub chroma_subsampling: Option<ChromaSubsampling>,
    #[serde(default)]
    pub crf: Option<u8>,
    #[serde(default)]
    pub preset: Option<String>,
    #[serde(default)]
    pub tune: Option<String>,
    #[serde(default)]
    pub bit_depth: Option<u8>,
    #[serde(default)]
    pub color_space: Option<EncoderColorSpace>,
    #[serde(default)]
    pub queue_size: Option<u32>,
}

impl ChannelRecordConfig {
    /// Resolve into a full EncoderConfig using defaults for any unset field.
    pub fn resolve(&self) -> EncoderConfig {
        EncoderConfig {
            video_codec: self.video_codec.unwrap_or_default(),
            depth_codec: self.depth_codec.unwrap_or(EncoderCodec::Rvl),
            backend: self.backend.unwrap_or_default(),
            video_backend: self
                .video_backend
                .unwrap_or(self.backend.unwrap_or_default()),
            depth_backend: self
                .depth_backend
                .unwrap_or(self.backend.unwrap_or_default()),
            chroma_subsampling: self.chroma_subsampling.unwrap_or_default(),
            crf: self.crf,
            preset: self.preset.clone(),
            tune: self.tune.clone(),
            bit_depth: self.bit_depth.unwrap_or(8),
            color_space: self.color_space.unwrap_or_default(),
            queue_size: self.queue_size.unwrap_or(default_queue_size()),
            preview: EncoderPreviewConfig::default(),
        }
    }
}

/// Per-channel preview encoder configuration. All fields are optional;
/// omitted fields use sensible defaults matching the old global
/// `[encoder.preview]` defaults.
#[derive(Debug, Clone, Serialize, Deserialize, Default)]
pub struct ChannelPreviewConfig {
    #[serde(default)]
    pub output_mode: Option<PreviewOutputMode>,
    #[serde(default)]
    pub color_codec: Option<EncoderCodec>,
    #[serde(default)]
    pub depth_codec: Option<EncoderCodec>,
    #[serde(default)]
    pub backend: Option<EncoderBackend>,
    #[serde(default)]
    pub width: Option<u32>,
    #[serde(default)]
    pub height: Option<u32>,
    #[serde(default)]
    pub fps: Option<u32>,
    #[serde(default)]
    pub gop_seconds: Option<u32>,
    #[serde(default)]
    pub crf: Option<u8>,
    #[serde(default)]
    pub jpeg_quality: Option<i32>,
}

impl ChannelPreviewConfig {
    /// Resolve into a full EncoderPreviewConfig using defaults for unset fields.
    pub fn resolve(&self) -> EncoderPreviewConfig {
        EncoderPreviewConfig {
            output_mode: self.output_mode.unwrap_or_default(),
            color_codec: self.color_codec.unwrap_or(default_preview_color_codec()),
            depth_codec: self.depth_codec.unwrap_or(default_preview_depth_codec()),
            backend: self.backend.unwrap_or_default(),
            width: self.width.unwrap_or(default_preview_width()),
            height: self.height.unwrap_or(default_preview_height()),
            fps: self.fps.unwrap_or(default_preview_fps()),
            gop_seconds: self.gop_seconds.unwrap_or(default_preview_gop_seconds()),
            crf: self.crf.or(default_preview_crf()),
            jpeg_quality: self.jpeg_quality.unwrap_or(default_preview_jpeg_quality()),
        }
    }
}

/// Key in a channel's `extra` table marking a non-sample role
/// (button/metadata). See [`DeviceChannelConfigV2::channel_role`].
pub const CHANNEL_EXTRA_ROLE_KEY: &str = "role";
/// Role value for button-cora channels (emit `EpisodeCommand`, not samples).
pub const CHANNEL_ROLE_EPISODE: &str = "episode";
/// Role value for metadata-cora channels (emit latched `RecordingMetadata`,
/// not samples).
pub const CHANNEL_ROLE_METADATA: &str = "metadata";

#[derive(Debug, Clone, Serialize, Deserialize)]
pub struct DeviceChannelConfigV2 {
    pub channel_type: String,
    pub kind: DeviceType,
    #[serde(default = "default_enabled_true")]
    pub enabled: bool,
    /// Optional legacy/user-defined alias for this channel. Fresh setup
    /// configs leave it unset: physical identity lives on
    /// `BinaryDeviceConfig::name`, while `channel_type` identifies the
    /// channel inside that device. Kept for backward compatibility and
    /// special channel-level naming workflows.
    #[serde(default)]
    pub name: Option<String>,
    /// Human-readable label for this channel as reported by the device
    /// executable's `query --json` response (e.g. "AIRBOT E2", "V4L2 Camera").
    /// Used purely for display; the controller no longer derives this from
    /// the driver name.
    #[serde(default)]
    pub channel_label: Option<String>,
    #[serde(default)]
    pub mode: Option<RobotMode>,
    #[serde(default)]
    pub dof: Option<u32>,
    #[serde(default)]
    pub publish_states: Vec<RobotStateKind>,
    /// States recorded into the episode dataset. An omitted field preserves
    /// the legacy default of recording every published state; an explicit
    /// empty array records none while leaving the live state topics intact.
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub recorded_states: Option<Vec<RobotStateKind>>,
    #[serde(default)]
    pub control_frequency_hz: Option<f64>,
    #[serde(default)]
    pub profile: Option<CameraChannelProfile>,
    /// Per-camera opt-in for the always-on preview encoder. When `true`
    /// (default), the controller spawns a `role=preview` `rollio-encoder`
    /// alongside the `role=recording` one for this channel; when
    /// `false`, no preview is produced for this channel and the
    /// visualizer omits it from its camera list.
    /// Validation rejects a non-default value on robot channels.
    #[serde(default = "default_enabled_true")]
    pub preview_enabled: bool,
    /// Whether this channel's streams are recorded to the episode dataset.
    /// When `false`, the channel is live-only (preview still works if
    /// `preview_enabled` is true). Default: `true`.
    #[serde(default = "default_enabled_true")]
    pub record_enabled: bool,
    /// Camera-cora raw-only compatibility switch. The default leaves native
    /// NV12 frames untouched; set true only for legacy BGR consumers and pair
    /// it with `profile.pixel_format = "bgr24"`.
    #[serde(default, skip_serializing_if = "is_false")]
    pub convert_to_bgr8: bool,
    /// Passthrough-only: when the upstream camera emits an all-intra H.264
    /// stream (every frame is an I-slice, but most are non-IDR NAL type 1),
    /// let the passthrough encoder synthesize a true IDR from the next intra
    /// frame on a keyframe request, using SPS/PPS cached from the last real
    /// IDR. Ignored unless the channel resolves to the passthrough backend
    /// (pre-encoded H.264 in -> H.264 out). Default: `false`.
    #[serde(default, skip_serializing_if = "is_false")]
    pub passthrough_idr_synthesis: bool,
    /// Per-channel recording encoder settings. When `None`, sensible
    /// defaults are used (H264/Rvl, CPU backend, crf=None, etc.).
    #[serde(default)]
    pub record: Option<ChannelRecordConfig>,
    /// Per-channel preview encoder settings. When `None`, sensible
    /// defaults are used (Encoded mode, H264, 320×240@15fps, etc.).
    #[serde(default, rename = "preview_config")]
    pub preview_settings: Option<ChannelPreviewConfig>,
    #[serde(default)]
    pub command_defaults: ChannelCommandDefaults,
    /// Hardware-reported value limits for each published state kind.
    /// Skipped during (de)serialization: the controller refreshes these from
    /// a fresh `query` invocation on every startup (setup and `collect`)
    /// and feeds them to downstream consumers (visualizer) in-memory only.
    /// Storing them in the TOML caused stale limits when drivers updated
    /// and offered no operator value (operators never edit them).
    ///
    /// Virtual drivers (`cmd`) whose channels are user-defined have no
    /// hardware to query; the controller forwards the device's inline
    /// config to such drivers via the `ROLLIO_DEVICE_CONFIG_INLINE` env
    /// var at query time so they can synthesize matching limits.
    #[serde(skip)]
    pub value_limits: Vec<StateValueLimitsEntry>,
    /// Per-DoF kinematic limits (velocity/acceleration/jerk + cartesian)
    /// reported by the driver's `query --json`. Required for command-capable
    /// robot channels and consumed by the teleop router's ruckig trajectory
    /// generator. Read-only channels do not need to report them.
    /// Skipped during (de)serialization for the same reason as
    /// `value_limits`: the controller refreshes them from a fresh `query`
    /// on every startup and operators never hand-edit them.
    #[serde(skip)]
    pub motion_limits: MotionLimits,
    /// Direct-joint pairing peers as reported by the device's `query --json`
    /// response. Refreshed on every controller startup so pairing legality
    /// follows the live driver schema instead of any hard-coded vendor table.
    /// Skipped during (de)serialization for the same reason `value_limits`
    /// is: stale TOML caused subtle pairing breakages when drivers shipped
    /// new compatibility metadata, and operators never hand-edit it.
    #[serde(skip)]
    pub direct_joint_compatibility: DirectJointCompatibility,
    /// Robot command kinds the channel accepts, as reported by the driver's
    /// `query --json`. Refreshed on every controller startup; not persisted.
    #[serde(skip)]
    pub supported_commands: Vec<RobotCommandKind>,
    /// Sensor sample kinds this channel publishes. Only meaningful when
    /// `kind = "sensor"`; rejected by validation otherwise. Robot
    /// channels keep using `publish_states`.
    #[serde(default, skip_serializing_if = "Vec::is_empty")]
    pub publish_sensors: Vec<SensorStateKind>,
    /// Optional display hint for legacy/generated sensor configs. Passthrough
    /// sensors are callback-driven and must not use this to pace forwarding.
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub sample_rate_hz: Option<f64>,
    /// Shape per published sensor kind. The driver reports this in
    /// `query --json`; not persisted because operators never hand-edit
    /// it and a stale shape silently corrupts downstream Parquet.
    #[serde(skip)]
    pub sensor_shape_hints: std::collections::BTreeMap<SensorStateKind, Vec<u32>>,
    #[serde(flatten, default)]
    pub extra: toml::Table,
}

fn default_enabled_true() -> bool {
    true
}

fn is_false(value: &bool) -> bool {
    !*value
}

impl DeviceChannelConfigV2 {
    /// Role marker carried in `extra["role"]`. Role-marked Sensor channels
    /// (`"episode"` for button-cora, `"metadata"` for metadata-cora) reuse the
    /// Sensor channel plumbing for setup/probe/discovery but emit their own
    /// service stream (`EpisodeCommand` / `RecordingMetadata`) rather than
    /// sensor samples, so they legitimately carry `publish_sensors = []`.
    fn channel_role(&self) -> Option<&str> {
        self.extra
            .get(CHANNEL_EXTRA_ROLE_KEY)
            .and_then(toml::Value::as_str)
    }

    fn validate(&self, device: &BinaryDeviceConfig) -> Result<(), ConfigError> {
        if self.channel_type.trim().is_empty() {
            return Err(ConfigError::Validation(format!(
                "device \"{}\": channel_type must not be empty",
                device.name
            )));
        }
        match self.kind {
            DeviceType::Camera => {
                if self.mode.is_some() {
                    return Err(ConfigError::Validation(format!(
                        "device \"{}\" channel \"{}\": camera channels do not accept mode",
                        device.name, self.channel_type
                    )));
                }
                if self.dof.is_some() {
                    return Err(ConfigError::Validation(format!(
                        "device \"{}\" channel \"{}\": camera channels do not accept dof",
                        device.name, self.channel_type
                    )));
                }
                if !self.publish_states.is_empty()
                    || self
                        .recorded_states
                        .as_ref()
                        .is_some_and(|states| !states.is_empty())
                {
                    return Err(ConfigError::Validation(format!(
                        "device \"{}\" channel \"{}\": camera channels do not accept publish_states or recorded_states",
                        device.name, self.channel_type
                    )));
                }
                if self.control_frequency_hz.is_some() {
                    return Err(ConfigError::Validation(format!(
                        "device \"{}\" channel \"{}\": camera channels do not accept control_frequency_hz",
                        device.name, self.channel_type
                    )));
                }
                self.profile.as_ref().ok_or_else(|| {
                    ConfigError::Validation(format!(
                        "device \"{}\" channel \"{}\": enabled camera channels require profile",
                        device.name, self.channel_type
                    ))
                })?;
                if let Some(profile) = &self.profile {
                    profile.validate(device, &self.channel_type)?;
                }
                self.command_defaults
                    .validate(device, &self.channel_type, 0)?;
            }
            DeviceType::Robot => {
                if self.convert_to_bgr8 {
                    return Err(ConfigError::Validation(format!(
                        "device \"{}\" channel \"{}\": convert_to_bgr8 is camera-only",
                        device.name, self.channel_type
                    )));
                }
                if !self.preview_enabled {
                    return Err(ConfigError::Validation(format!(
                        "device \"{}\" channel \"{}\": robot channels do not accept preview_enabled = false",
                        device.name, self.channel_type
                    )));
                }
                let dof = self.dof.ok_or_else(|| {
                    ConfigError::Validation(format!(
                        "device \"{}\" channel \"{}\": robot channels require dof",
                        device.name, self.channel_type
                    ))
                })?;
                if dof == 0 || dof as usize > MAX_DOF {
                    return Err(ConfigError::Validation(format!(
                        "device \"{}\" channel \"{}\": dof must be 1..{}, got {}",
                        device.name, self.channel_type, MAX_DOF, dof
                    )));
                }
                if self.enabled && self.mode.is_none() {
                    return Err(ConfigError::Validation(format!(
                        "device \"{}\" channel \"{}\": enabled robot channels require mode",
                        device.name, self.channel_type
                    )));
                }
                if self.enabled && self.publish_states.is_empty() {
                    return Err(ConfigError::Validation(format!(
                        "device \"{}\" channel \"{}\": enabled robot channels require publish_states",
                        device.name, self.channel_type
                    )));
                }
                if self.recorded_states.as_ref().is_some_and(|states| {
                    states
                        .iter()
                        .any(|state| !self.publish_states.contains(state))
                }) {
                    return Err(ConfigError::Validation(format!(
                        "device \"{}\" channel \"{}\": recorded_states must be a subset of publish_states",
                        device.name, self.channel_type
                    )));
                }
                if let Some(profile) = &self.profile {
                    return Err(ConfigError::Validation(format!(
                        "device \"{}\" channel \"{}\": robot channels do not accept profile ({:?})",
                        device.name, self.channel_type, profile
                    )));
                }
                if let Some(freq) = self.control_frequency_hz {
                    if !freq.is_finite() || freq <= 0.0 {
                        return Err(ConfigError::Validation(format!(
                            "device \"{}\" channel \"{}\": control_frequency_hz must be a positive finite number",
                            device.name, self.channel_type
                        )));
                    }
                }
                self.command_defaults
                    .validate(device, &self.channel_type, dof as usize)?;
            }
            DeviceType::Sensor => {
                if self.convert_to_bgr8 {
                    return Err(ConfigError::Validation(format!(
                        "device \"{}\" channel \"{}\": convert_to_bgr8 is camera-only",
                        device.name, self.channel_type
                    )));
                }
                if self.mode.is_some() {
                    return Err(ConfigError::Validation(format!(
                        "device \"{}\" channel \"{}\": sensor channels do not accept mode",
                        device.name, self.channel_type
                    )));
                }
                if self.dof.is_some() {
                    return Err(ConfigError::Validation(format!(
                        "device \"{}\" channel \"{}\": sensor channels do not accept dof",
                        device.name, self.channel_type
                    )));
                }
                if self.control_frequency_hz.is_some() {
                    return Err(ConfigError::Validation(format!(
                        "device \"{}\" channel \"{}\": sensor channels do not accept control_frequency_hz",
                        device.name, self.channel_type
                    )));
                }
                if !self.publish_states.is_empty()
                    || self
                        .recorded_states
                        .as_ref()
                        .is_some_and(|states| !states.is_empty())
                {
                    return Err(ConfigError::Validation(format!(
                        "device \"{}\" channel \"{}\": sensor channels use publish_sensors, not publish_states/recorded_states",
                        device.name, self.channel_type
                    )));
                }
                if let Some(profile) = &self.profile {
                    return Err(ConfigError::Validation(format!(
                        "device \"{}\" channel \"{}\": sensor channels do not accept profile ({:?})",
                        device.name, self.channel_type, profile
                    )));
                }
                // Role-marked non-sample channels (button-cora emits
                // `EpisodeCommand`, metadata-cora emits latched
                // `RecordingMetadata`) reuse the Sensor plumbing but never
                // produce a sample stream, so they keep `publish_sensors = []`.
                // Every other enabled sensor channel must declare what it
                // publishes — a real sample sensor that forgot publish_sensors
                // (including one with an unrecognized role) still errors here.
                let role_exempt = matches!(
                    self.channel_role(),
                    Some(r) if r == CHANNEL_ROLE_EPISODE || r == CHANNEL_ROLE_METADATA
                );
                if self.enabled && self.publish_sensors.is_empty() && !role_exempt {
                    return Err(ConfigError::Validation(format!(
                        "device \"{}\" channel \"{}\": enabled sensor channels require publish_sensors",
                        device.name, self.channel_type
                    )));
                }
                if let Some(rate) = self.sample_rate_hz {
                    if !rate.is_finite() || rate <= 0.0 {
                        return Err(ConfigError::Validation(format!(
                            "device \"{}\" channel \"{}\": sample_rate_hz must be a positive finite number",
                            device.name, self.channel_type
                        )));
                    }
                }
            }
        }
        if !matches!(self.kind, DeviceType::Sensor)
            && (!self.publish_sensors.is_empty() || self.sample_rate_hz.is_some())
        {
            return Err(ConfigError::Validation(format!(
                "device \"{}\" channel \"{}\": publish_sensors and sample_rate_hz are sensor-only fields",
                device.name, self.channel_type
            )));
        }
        Ok(())
    }
}

#[derive(Debug, Clone, Serialize, Deserialize, PartialEq)]
pub struct CameraChannelProfile {
    pub width: u32,
    pub height: u32,
    pub fps: u32,
    pub pixel_format: PixelFormat,
    #[serde(default)]
    pub native_pixel_format: Option<String>,
    /// MJPEG quality (libavcodec qscale, 1-31, lower = better). Default: 5.
    #[serde(default)]
    pub mjpeg_quality: Option<u32>,
    /// H.264 target bitrate in bits per second. Default: width*height*fps/10.
    #[serde(default)]
    pub h264_bitrate_bps: Option<u32>,
    /// H.264 GOP size (keyframe interval). Default: fps.
    #[serde(default)]
    pub h264_gop: Option<u32>,
    /// H.264 x264 preset. Default: "ultrafast".
    #[serde(default)]
    pub h264_preset: Option<String>,
    /// H.264 x264 tune. Default: "zerolatency".
    #[serde(default)]
    pub h264_tune: Option<String>,
    /// H.264 x264 profile. Default: "baseline".
    #[serde(default)]
    pub h264_profile: Option<String>,
}

impl CameraChannelProfile {
    fn validate(&self, device: &BinaryDeviceConfig, channel_type: &str) -> Result<(), ConfigError> {
        if self.width == 0 || self.height == 0 {
            return Err(ConfigError::Validation(format!(
                "device \"{}\" channel \"{}\": camera profile requires non-zero width and height",
                device.name, channel_type
            )));
        }
        if self.fps == 0 || self.fps > 1000 {
            return Err(ConfigError::Validation(format!(
                "device \"{}\" channel \"{}\": camera profile fps must be 1..1000, got {}",
                device.name, channel_type, self.fps
            )));
        }
        if self.pixel_format == PixelFormat::Nv12
            && (!self.width.is_multiple_of(2) || !self.height.is_multiple_of(2))
        {
            return Err(ConfigError::Validation(format!(
                "device \"{}\" channel \"{}\": nv12 camera profile requires even width and height",
                device.name, channel_type
            )));
        }
        if self
            .native_pixel_format
            .as_deref()
            .is_some_and(|value| value.trim().is_empty())
        {
            return Err(ConfigError::Validation(format!(
                "device \"{}\" channel \"{}\": native_pixel_format must not be empty",
                device.name, channel_type
            )));
        }
        Ok(())
    }
}

#[derive(Debug, Clone, Copy, Default, Serialize, Deserialize, PartialEq, Eq)]
#[serde(rename_all = "lowercase")]
pub enum ParallelControlMode {
    #[default]
    Pvt,
    Mit,
}

#[derive(Debug, Clone, Default, Serialize, Deserialize, PartialEq)]
pub struct ChannelCommandDefaults {
    #[serde(default)]
    pub joint_mit_kp: Vec<f64>,
    #[serde(default)]
    pub joint_mit_kd: Vec<f64>,
    #[serde(default)]
    pub parallel_mit_kp: Vec<f64>,
    #[serde(default)]
    pub parallel_mit_kd: Vec<f64>,
    #[serde(default)]
    pub parallel_control_mode: ParallelControlMode,
    #[serde(default)]
    pub parallel_pvt_velocity: Vec<f64>,
    #[serde(default)]
    pub parallel_pvt_current_threshold: Vec<f64>,
}

impl ChannelCommandDefaults {
    fn validate(
        &self,
        device: &BinaryDeviceConfig,
        channel_type: &str,
        dof: usize,
    ) -> Result<(), ConfigError> {
        for (label, values, limit) in [
            ("joint_mit_kp", &self.joint_mit_kp, MAX_DOF),
            ("joint_mit_kd", &self.joint_mit_kd, MAX_DOF),
            ("parallel_mit_kp", &self.parallel_mit_kp, MAX_PARALLEL),
            ("parallel_mit_kd", &self.parallel_mit_kd, MAX_PARALLEL),
            (
                "parallel_pvt_velocity",
                &self.parallel_pvt_velocity,
                MAX_PARALLEL,
            ),
            (
                "parallel_pvt_current_threshold",
                &self.parallel_pvt_current_threshold,
                MAX_PARALLEL,
            ),
        ] {
            if values.iter().any(|value| !value.is_finite()) {
                return Err(ConfigError::Validation(format!(
                    "device \"{}\" channel \"{}\": {} values must be finite",
                    device.name, channel_type, label
                )));
            }
            if values.len() > limit {
                return Err(ConfigError::Validation(format!(
                    "device \"{}\" channel \"{}\": {} may contain at most {} values",
                    device.name, channel_type, label, limit
                )));
            }
        }
        if !self.joint_mit_kp.is_empty() && dof != 0 && self.joint_mit_kp.len() != dof {
            return Err(ConfigError::Validation(format!(
                "device \"{}\" channel \"{}\": joint_mit_kp length must match dof {}",
                device.name, channel_type, dof
            )));
        }
        if !self.joint_mit_kd.is_empty() && dof != 0 && self.joint_mit_kd.len() != dof {
            return Err(ConfigError::Validation(format!(
                "device \"{}\" channel \"{}\": joint_mit_kd length must match dof {}",
                device.name, channel_type, dof
            )));
        }
        Ok(())
    }
}

#[derive(Debug, Clone, Copy, Default, Serialize, Deserialize, PartialEq, Eq, Hash)]
#[serde(rename_all = "snake_case")]
pub enum RobotStateKind {
    /// `JointPosition` is the default so `StateValueLimitsEntry::default()`
    /// (used by serde when the entry is absent or partially specified) does
    /// not silently bind the wrong kind.
    #[default]
    JointPosition,
    JointVelocity,
    JointEffort,
    Pose,
    #[serde(rename = "input")]
    ControllerInput,
    EndEffectorPose,
    EndEffectorTwist,
    EndEffectorWrench,
    ParallelPosition,
    ParallelVelocity,
    ParallelEffort,
}

impl RobotStateKind {
    pub fn topic_suffix(self) -> &'static str {
        match self {
            Self::JointPosition => "joint_position",
            Self::JointVelocity => "joint_velocity",
            Self::JointEffort => "joint_effort",
            Self::Pose => "pose",
            Self::ControllerInput => "input",
            Self::EndEffectorPose => "end_effector_pose",
            Self::EndEffectorTwist => "end_effector_twist",
            Self::EndEffectorWrench => "end_effector_wrench",
            Self::ParallelPosition => "parallel_position",
            Self::ParallelVelocity => "parallel_velocity",
            Self::ParallelEffort => "parallel_effort",
        }
    }

    pub fn value_len(self, dof: u32) -> u32 {
        match self {
            Self::JointPosition | Self::JointVelocity | Self::JointEffort => dof,
            Self::ParallelPosition | Self::ParallelVelocity | Self::ParallelEffort => {
                dof.min(MAX_PARALLEL as u32)
            }
            Self::Pose | Self::EndEffectorPose | Self::ControllerInput => 7,
            Self::EndEffectorTwist | Self::EndEffectorWrench => 6,
        }
    }

    pub fn uses_pose_payload(self) -> bool {
        matches!(self, Self::Pose | Self::EndEffectorPose)
    }

    pub fn uses_controller_input_payload(self) -> bool {
        matches!(self, Self::ControllerInput)
    }
}

#[derive(Debug, Clone, Copy, Serialize, Deserialize, PartialEq, Eq, Hash)]
#[serde(rename_all = "snake_case")]
pub enum RobotCommandKind {
    JointPosition,
    JointMit,
    EndPose,
    ParallelPosition,
    ParallelMit,
}

impl RobotCommandKind {
    pub fn topic_suffix(self) -> &'static str {
        match self {
            Self::JointPosition => "joint_position",
            Self::JointMit => "joint_mit",
            Self::EndPose => "end_pose",
            Self::ParallelPosition => "parallel_position",
            Self::ParallelMit => "parallel_mit",
        }
    }

    pub fn uses_pose_payload(self) -> bool {
        matches!(self, Self::EndPose)
    }

    /// Follower state required to track feedback for this command kind.
    pub fn feedback_state_kind(self) -> RobotStateKind {
        match self {
            Self::JointPosition | Self::JointMit => RobotStateKind::JointPosition,
            Self::ParallelPosition | Self::ParallelMit => RobotStateKind::ParallelPosition,
            Self::EndPose => RobotStateKind::EndEffectorPose,
        }
    }
}

/// Per-state value limits for visualization and (future) safety checks.
///
/// Each entry binds a `RobotStateKind` to per-element `min`/`max` bounds.
/// Lengths should match `RobotStateKind::value_len(dof)` when the limits
/// originate from the robot driver, but consumers must tolerate empty or
/// shorter slices and fall back to sensible defaults (the visualization
/// layer treats missing values as "unknown" and uses fallback ranges).
#[derive(Debug, Clone, Serialize, Deserialize, PartialEq, Default)]
pub struct StateValueLimitsEntry {
    pub state_kind: RobotStateKind,
    #[serde(default)]
    pub min: Vec<f64>,
    #[serde(default)]
    pub max: Vec<f64>,
}

impl StateValueLimitsEntry {
    pub fn new(state_kind: RobotStateKind, min: Vec<f64>, max: Vec<f64>) -> Self {
        Self {
            state_kind,
            min,
            max,
        }
    }

    /// Symmetric ±`bound` limits of length `len` (e.g. ±π for joint position).
    pub fn symmetric(state_kind: RobotStateKind, bound: f64, len: usize) -> Self {
        Self {
            state_kind,
            min: vec![-bound; len],
            max: vec![bound; len],
        }
    }

    /// Asymmetric `[min, max]` limits applied uniformly to every element.
    pub fn uniform(state_kind: RobotStateKind, min: f64, max: f64, len: usize) -> Self {
        Self {
            state_kind,
            min: vec![min; len],
            max: vec![max; len],
        }
    }
}

/// Cartesian (end-effector) kinematic limits, used when a channel is
/// driven by `EndPose` commands. Translation is jerk-limited as a 3-DoF
/// vector and orientation is interpolated via a jerk-limited slerp, so
/// the limits are scalar (applied to the linear / angular magnitudes)
/// rather than per-axis.
#[derive(Debug, Clone, Default, Serialize, Deserialize, PartialEq)]
pub struct CartesianMotionLimits {
    pub max_linear_velocity: f64,
    pub max_linear_acceleration: f64,
    pub max_linear_jerk: f64,
    pub max_angular_velocity: f64,
    pub max_angular_acceleration: f64,
    pub max_angular_jerk: f64,
    /// Maximum translational (m) lead of the published command over the
    /// live follower before the router stops advancing. `0` -> the router
    /// falls back to a conservative built-in default.
    #[serde(default)]
    pub max_linear_tracking_error: f64,
    /// Maximum rotational (rad) lead over the live follower. `0` -> built-in
    /// default.
    #[serde(default)]
    pub max_angular_tracking_error: f64,
}

impl CartesianMotionLimits {
    fn validate(&self, label: &str) -> Result<(), ConfigError> {
        for (name, value) in [
            ("max_linear_velocity", self.max_linear_velocity),
            ("max_linear_acceleration", self.max_linear_acceleration),
            ("max_linear_jerk", self.max_linear_jerk),
            ("max_angular_velocity", self.max_angular_velocity),
            ("max_angular_acceleration", self.max_angular_acceleration),
            ("max_angular_jerk", self.max_angular_jerk),
        ] {
            if !value.is_finite() || value <= 0.0 {
                return Err(ConfigError::Validation(format!(
                    "{label}: cartesian {name} must be a positive finite number (got {value})"
                )));
            }
        }
        for (name, value) in [
            ("max_linear_tracking_error", self.max_linear_tracking_error),
            (
                "max_angular_tracking_error",
                self.max_angular_tracking_error,
            ),
        ] {
            if !value.is_finite() || value < 0.0 {
                return Err(ConfigError::Validation(format!(
                    "{label}: cartesian {name} must be a non-negative finite number (got {value})"
                )));
            }
        }
        Ok(())
    }
}

/// Per-DoF kinematic limits a robot channel can sustain. The teleop
/// router feeds these to its ruckig online trajectory generator so a
/// low-rate leader (e.g. 4 Hz algorithm inference) is interpolated into a
/// smooth, jerk-limited high-rate follower command stream.
///
/// `max_velocity` / `max_acceleration` / `max_jerk` are per-DoF vectors
/// (length == channel `dof`, units rad or m depending on whether the
/// channel is joint- or parallel-driven). `cartesian` carries the scalar
/// linear+angular limits used when the channel accepts `EndPose` commands
/// (a quaternion cannot be jerk-limited as four independent DoFs).
///
/// These are a required property of every command-capable robot channel:
/// each driver's `query --json` must report them, and the controller validates
/// them when ingesting the driver schema. Read-only channels may leave them
/// empty. Like `value_limits`, they are not persisted in the project TOML --
/// the controller refreshes them from a fresh `query` on every startup.
#[derive(Debug, Clone, Default, Serialize, Deserialize, PartialEq)]
pub struct MotionLimits {
    #[serde(default)]
    pub max_velocity: Vec<f64>,
    #[serde(default)]
    pub max_acceleration: Vec<f64>,
    #[serde(default)]
    pub max_jerk: Vec<f64>,
    /// Per-DoF bound on how far the published command may lead the live
    /// follower before the router stops advancing (the "wedged follower"
    /// guard that replaces the old initial-sync ramp). Empty -> the router
    /// applies a conservative built-in default.
    #[serde(default)]
    pub max_tracking_error: Vec<f64>,
    /// Cartesian limits; required when the channel advertises an `EndPose`
    /// command.
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub cartesian: Option<CartesianMotionLimits>,
}

impl MotionLimits {
    /// Build uniform per-DoF joint/parallel limits (drivers that synthesize
    /// conservative defaults use this). `cartesian` is attached separately.
    pub fn uniform(
        dof: usize,
        max_velocity: f64,
        max_acceleration: f64,
        max_jerk: f64,
        max_tracking_error: f64,
    ) -> Self {
        Self {
            max_velocity: vec![max_velocity; dof],
            max_acceleration: vec![max_acceleration; dof],
            max_jerk: vec![max_jerk; dof],
            max_tracking_error: vec![max_tracking_error; dof],
            cartesian: None,
        }
    }

    pub fn with_cartesian(mut self, cartesian: CartesianMotionLimits) -> Self {
        self.cartesian = Some(cartesian);
        self
    }

    /// True when no joint/parallel vectors and no cartesian limits are set,
    /// i.e. the driver did not report limits (used to detect the
    /// pre-refresh, `#[serde(skip)]` default state).
    pub fn is_empty(&self) -> bool {
        self.max_velocity.is_empty()
            && self.max_acceleration.is_empty()
            && self.max_jerk.is_empty()
            && self.cartesian.is_none()
    }

    /// Validate that the limits form a complete, usable set for a robot
    /// channel of the given `dof`. `requires_cartesian` should be true when
    /// the channel advertises an `EndPose` command.
    pub fn validate(
        &self,
        label: &str,
        dof: u32,
        requires_cartesian: bool,
    ) -> Result<(), ConfigError> {
        let dof = dof as usize;
        for (name, values) in [
            ("max_velocity", &self.max_velocity),
            ("max_acceleration", &self.max_acceleration),
            ("max_jerk", &self.max_jerk),
        ] {
            if values.len() != dof {
                return Err(ConfigError::Validation(format!(
                    "{label}: motion_limits.{name} length {} must match dof {dof}",
                    values.len()
                )));
            }
            if values
                .iter()
                .any(|value| !value.is_finite() || *value <= 0.0)
            {
                return Err(ConfigError::Validation(format!(
                    "{label}: motion_limits.{name} values must be positive and finite"
                )));
            }
        }
        if !self.max_tracking_error.is_empty() {
            if self.max_tracking_error.len() != dof {
                return Err(ConfigError::Validation(format!(
                    "{label}: motion_limits.max_tracking_error length {} must match dof {dof}",
                    self.max_tracking_error.len()
                )));
            }
            if self
                .max_tracking_error
                .iter()
                .any(|value| !value.is_finite() || *value <= 0.0)
            {
                return Err(ConfigError::Validation(format!(
                    "{label}: motion_limits.max_tracking_error values must be positive and finite"
                )));
            }
        }
        match (&self.cartesian, requires_cartesian) {
            (Some(cartesian), _) => cartesian.validate(label)?,
            (None, true) => {
                return Err(ConfigError::Validation(format!(
                    "{label}: motion_limits.cartesian is required for channels that accept end_pose commands"
                )));
            }
            (None, false) => {}
        }
        Ok(())
    }
}

#[derive(Debug, Clone, Copy, Serialize, Deserialize, PartialEq, Eq)]
#[serde(rename_all = "snake_case")]
pub enum ControllerInputKind {
    Grip,
    Trigger,
}

#[derive(Debug, Clone, Serialize, Deserialize)]
pub struct ControllerChannelRef {
    pub device: String,
    pub channel_type: String,
}

#[derive(Debug, Clone, Serialize, Deserialize)]
pub struct ControlGroupMemberConfig {
    pub device: String,
    pub channel_type: String,
    #[serde(default)]
    pub disabled_settle_ms: u64,
    #[serde(default)]
    pub park_on_operator_disable: bool,
}

#[derive(Debug, Clone, Serialize, Deserialize)]
pub struct TeleopControlGroupConfig {
    /// Use Disabled as the alternate mode for position-only followers.
    #[serde(default)]
    pub toggle_disabled_following: bool,
    pub id: String,
    pub mode_controller: ControllerChannelRef,
    pub episode_controller: ControllerChannelRef,
    pub members: Vec<ControlGroupMemberConfig>,
    #[serde(default = "default_button_chord_ms")]
    pub button_chord_ms: f64,
    #[serde(default = "default_input_timeout_ms")]
    pub input_timeout_ms: u64,
    #[serde(default = "default_mode_ack_timeout_ms")]
    pub mode_ack_timeout_ms: u64,
    #[serde(default = "default_route_health_timeout_ms")]
    pub route_health_timeout_ms: u64,
}

fn default_button_chord_ms() -> f64 {
    150.0
}

fn default_input_timeout_ms() -> u64 {
    100
}

fn default_mode_ack_timeout_ms() -> u64 {
    1000
}

fn default_route_health_timeout_ms() -> u64 {
    500
}

/// Recording selection is independent of the follower driver and arm count.
#[derive(Debug, Clone, Copy, Serialize, Deserialize, PartialEq, Eq)]
#[serde(rename_all = "snake_case")]
pub enum ActionRecordSource {
    Command,
    Action,
}

#[derive(Debug, Clone, Serialize, Deserialize)]
#[serde(deny_unknown_fields)]
pub struct ActionRecordConfig {
    pub source: ActionRecordSource,
    pub kind: RobotCommandKind,
    pub name: String,
    /// Derived parallel streams may use both values of the IPC payload.
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub value_len: Option<u32>,
    #[serde(default = "default_enabled_true")]
    pub training: bool,
    /// Keep the last real sample preceding RecordingStart for causal resampling.
    #[serde(default)]
    pub retain_previous_sample: bool,
    /// Maximum age of a causal training action; None permits event-driven holds.
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub max_age_ms: Option<u64>,
}

#[derive(Debug, Clone, Serialize, Deserialize)]
#[serde(deny_unknown_fields)]
pub struct ChannelPairingConfig {
    pub leader_device: String,
    pub leader_channel_type: String,
    pub follower_device: String,
    pub follower_channel_type: String,
    #[serde(default = "default_mapping")]
    pub mapping: MappingStrategy,
    pub leader_state: RobotStateKind,
    pub follower_command: RobotCommandKind,
    /// Record the AGX Nero arm's finite, joint-limited IK target on a
    /// dedicated derived-action topic in addition to the Cartesian command.
    /// The stream carries controller targets, including finite partial IK
    /// iterates, and does not include convergence or residual metadata.
    #[serde(default)]
    pub record_ik_joint_action: bool,
    /// Explicit recording streams, in training-vector order. None uses legacy defaults.
    /// This selects subscriptions; the driver/router must publish the selected streams.
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub record_actions: Option<Vec<ActionRecordConfig>>,
    #[serde(default)]
    pub leader_input: Option<ControllerInputKind>,
    #[serde(default)]
    pub control_group: Option<String>,
    #[serde(default)]
    pub grip_threshold: Option<f64>,
    #[serde(default)]
    pub trigger_max_width_m: Option<f64>,
    /// Whether the teleop router continuously smooths leader targets with
    /// ruckig. When false, ruckig is limited to safe startup alignment before
    /// raw mapped forwarding, which requires matching follower feedback.
    #[serde(default = "default_enabled_true")]
    pub ruckig_smoothing_enabled: bool,
    #[serde(default)]
    pub joint_index_map: Vec<u32>,
    #[serde(default)]
    pub joint_scales: Vec<f64>,
    /// Rigid transform applied to the normalized leader pose before
    /// Cartesian position scaling. Layout is `[tx, ty, tz, qx, qy, qz, qw]`.
    /// The quaternion is normalized by the teleop router.
    #[serde(
        default = "default_cartesian_base_transform",
        skip_serializing_if = "cartesian_base_transform_is_identity"
    )]
    pub cartesian_base_transform: [f64; 7],
    /// Per-axis scale applied to Cartesian x/y/z positions. Quaternion
    /// orientation is transformed only by `cartesian_base_transform`.
    /// Identity preserves legacy Cartesian pass-through behavior.
    #[serde(
        default = "default_cartesian_position_scales",
        skip_serializing_if = "cartesian_position_scales_are_identity"
    )]
    pub cartesian_position_scales: [f64; 3],
    /// Use clutch-gated relative Cartesian motion. The router captures both
    /// leader and follower anchors on every grip engagement.
    #[serde(default)]
    pub cartesian_relative: bool,
    /// Fixed local-frame alignment `C` used as `C^-1 * delta_xr * C`.
    #[serde(
        default = "default_cartesian_base_transform",
        skip_serializing_if = "cartesian_base_transform_is_identity"
    )]
    pub cartesian_tool_alignment: [f64; 7],
    /// Frame used to express relative orientation increments. `tool` retains
    /// the legacy local-axis behaviour; `base` keeps rotations aligned with
    /// the normalized leader/follower base axes captured at grip time.
    #[serde(default, skip_serializing_if = "cartesian_orientation_frame_is_tool")]
    pub cartesian_orientation_frame: CartesianOrientationFrame,
    #[serde(default = "default_relative_hold_timeout_ms")]
    pub relative_hold_timeout_ms: u64,
    #[serde(default = "default_relative_fault_timeout_ms")]
    pub relative_fault_timeout_ms: u64,
    /// Teleop router control-loop frequency (Hz). The router runs its
    /// ruckig online trajectory generator at this rate, interpolating
    /// sparse leader targets into a smooth high-rate follower command
    /// stream. When `None`, the controller falls back to the follower
    /// channel's `control_frequency_hz`, then to
    /// [`DEFAULT_TELEOP_CONTROL_RATE_HZ`].
    #[serde(default)]
    pub router_loop_hz: Option<f64>,
    /// Leader-velocity EMA time constant (ms). When `None`, the router
    /// auto-resolves it to `max(velocity_filter_floor_ms, measured leader
    /// interval)`. Larger values smooth more (and lag more).
    #[serde(default)]
    pub velocity_filter_tau_ms: Option<f64>,
    /// Floor (ms) for the leader-velocity EMA time constant. This is what
    /// provides smoothing at high leader rates. When `None`, defaults to
    /// [`DEFAULT_VELOCITY_FILTER_FLOOR_MS`].
    #[serde(default)]
    pub velocity_filter_floor_ms: Option<f64>,
}

impl ChannelPairingConfig {
    fn validate(&self, config: &ProjectConfig) -> Result<(), ConfigError> {
        if let Some(hz) = self.router_loop_hz {
            if !hz.is_finite() || hz <= 0.0 {
                return Err(ConfigError::Validation(format!(
                    "pairing {}:{} -> {}:{}: router_loop_hz must be a positive finite number (got {hz})",
                    self.leader_device,
                    self.leader_channel_type,
                    self.follower_device,
                    self.follower_channel_type,
                )));
            }
        }
        for (name, value) in [
            ("velocity_filter_tau_ms", self.velocity_filter_tau_ms),
            ("velocity_filter_floor_ms", self.velocity_filter_floor_ms),
        ] {
            if let Some(v) = value {
                if !v.is_finite() || v <= 0.0 {
                    return Err(ConfigError::Validation(format!(
                        "pairing {}:{} -> {}:{}: {name} must be a positive finite number (got {v})",
                        self.leader_device,
                        self.leader_channel_type,
                        self.follower_device,
                        self.follower_channel_type,
                    )));
                }
            }
        }
        if self
            .cartesian_base_transform
            .iter()
            .any(|value| !value.is_finite())
        {
            return Err(ConfigError::Validation(format!(
                "pairing {}:{} -> {}:{}: cartesian_base_transform values must be finite",
                self.leader_device,
                self.leader_channel_type,
                self.follower_device,
                self.follower_channel_type,
            )));
        }
        if !cartesian_base_transform_has_nonzero_quaternion(&self.cartesian_base_transform) {
            return Err(ConfigError::Validation(format!(
                "pairing {}:{} -> {}:{}: cartesian_base_transform must contain a nonzero quaternion",
                self.leader_device,
                self.leader_channel_type,
                self.follower_device,
                self.follower_channel_type,
            )));
        }
        if self.mapping != MappingStrategy::Cartesian
            && !cartesian_base_transform_is_identity(&self.cartesian_base_transform)
        {
            return Err(ConfigError::Validation(format!(
                "pairing {}:{} -> {}:{}: cartesian_base_transform is only valid for cartesian mapping",
                self.leader_device,
                self.leader_channel_type,
                self.follower_device,
                self.follower_channel_type,
            )));
        }
        if self
            .cartesian_tool_alignment
            .iter()
            .any(|value| !value.is_finite())
            || !cartesian_base_transform_has_nonzero_quaternion(&self.cartesian_tool_alignment)
        {
            return Err(ConfigError::Validation(format!(
                "pairing {}:{} -> {}:{}: cartesian_tool_alignment must be a finite pose with a nonzero quaternion",
                self.leader_device,
                self.leader_channel_type,
                self.follower_device,
                self.follower_channel_type,
            )));
        }
        if !self.cartesian_relative
            && !cartesian_base_transform_is_identity(&self.cartesian_tool_alignment)
        {
            return Err(ConfigError::Validation(
                "cartesian_tool_alignment requires cartesian_relative=true".into(),
            ));
        }
        if !self.cartesian_relative
            && self.cartesian_orientation_frame != CartesianOrientationFrame::Tool
        {
            return Err(ConfigError::Validation(
                "cartesian_orientation_frame requires cartesian_relative=true".into(),
            ));
        }
        if self.cartesian_relative {
            if self.ruckig_smoothing_enabled {
                return Err(ConfigError::Validation(
                    "cartesian_relative requires ruckig_smoothing_enabled=false".into(),
                ));
            }
            if self.leader_input != Some(ControllerInputKind::Grip) {
                return Err(ConfigError::Validation(
                    "cartesian_relative requires leader_input=grip and control_group".into(),
                ));
            }
            if self.mapping != MappingStrategy::Cartesian {
                return Err(ConfigError::Validation(
                    "cartesian_relative requires mapping=cartesian".into(),
                ));
            }
            if !cartesian_base_transform_is_identity(&self.cartesian_base_transform) {
                return Err(ConfigError::Validation(
                    "cartesian_relative uses cartesian_tool_alignment; cartesian_base_transform must be identity"
                        .into(),
                ));
            }
            if self.cartesian_orientation_frame == CartesianOrientationFrame::Base
                && !cartesian_base_transform_is_identity(&self.cartesian_tool_alignment)
            {
                return Err(ConfigError::Validation(
                    "cartesian_orientation_frame=base requires identity cartesian_tool_alignment"
                        .into(),
                ));
            }
            if self.relative_hold_timeout_ms == 0
                || self.relative_fault_timeout_ms <= self.relative_hold_timeout_ms
            {
                return Err(ConfigError::Validation(
                    "cartesian_relative requires 0 < relative_hold_timeout_ms < relative_fault_timeout_ms"
                        .into(),
                ));
            }
        }
        if self
            .cartesian_position_scales
            .iter()
            .any(|scale| !scale.is_finite() || *scale <= 0.0)
        {
            return Err(ConfigError::Validation(format!(
                "pairing {}:{} -> {}:{}: cartesian_position_scales values must be positive and finite",
                self.leader_device,
                self.leader_channel_type,
                self.follower_device,
                self.follower_channel_type,
            )));
        }
        if self.mapping != MappingStrategy::Cartesian
            && !cartesian_position_scales_are_identity(&self.cartesian_position_scales)
        {
            return Err(ConfigError::Validation(format!(
                "pairing {}:{} -> {}:{}: cartesian_position_scales is only valid for cartesian mapping",
                self.leader_device,
                self.leader_channel_type,
                self.follower_device,
                self.follower_channel_type,
            )));
        }
        let leader_device = config.device_named(&self.leader_device).ok_or_else(|| {
            ConfigError::Validation(format!(
                "pairing references unknown leader_device \"{}\"",
                self.leader_device
            ))
        })?;
        let follower_device = config.device_named(&self.follower_device).ok_or_else(|| {
            ConfigError::Validation(format!(
                "pairing references unknown follower_device \"{}\"",
                self.follower_device
            ))
        })?;
        let leader = leader_device
            .channel_named(&self.leader_channel_type)
            .ok_or_else(|| {
                ConfigError::Validation(format!(
                    "pairing references unknown leader channel {}:{}",
                    self.leader_device, self.leader_channel_type
                ))
            })?;
        let follower = follower_device
            .channel_named(&self.follower_channel_type)
            .ok_or_else(|| {
                ConfigError::Validation(format!(
                    "pairing references unknown follower channel {}:{}",
                    self.follower_device, self.follower_channel_type
                ))
            })?;
        if let Some(records) = &self.record_actions {
            let mut names = std::collections::BTreeSet::new();
            for record in records {
                if record.name.is_empty()
                    || !record
                        .name
                        .bytes()
                        .all(|b| b.is_ascii_alphanumeric() || b == b'_')
                    || !names.insert(&record.name)
                {
                    return Err(ConfigError::Validation(
                        "record_actions names must be unique nonempty alphanumeric/underscore segments".into(),
                    ));
                }
                if record.source == ActionRecordSource::Command
                    && (record.kind != self.follower_command
                        || record.name != record.kind.topic_suffix())
                {
                    return Err(ConfigError::Validation(
                        "record_actions command source must match the pairing command and topic suffix".into(),
                    ));
                }
                if follower.dof.unwrap_or_default() == 0 {
                    return Err(ConfigError::Validation(
                        "record_actions requires follower dof".into(),
                    ));
                }
                if record.value_len.is_some_and(|len| {
                    record.source != ActionRecordSource::Action
                        || record.kind != RobotCommandKind::ParallelPosition
                        || !(1..=MAX_PARALLEL as u32).contains(&len)
                }) {
                    return Err(ConfigError::Validation(
                        "record_actions value_len is only supported for derived parallel_position actions and must fit the IPC payload".into(),
                    ));
                }
            }
        }
        if self.record_ik_joint_action
            && (follower_device.driver != "agx-nero"
                || self.follower_channel_type != "arm"
                || follower.dof != Some(7)
                || self.mapping != MappingStrategy::Cartesian
                || self.follower_command != RobotCommandKind::EndPose)
        {
            return Err(ConfigError::Validation(format!(
                "pairing {}:{} -> {}:{}: record_ik_joint_action requires a 7-DOF agx-nero arm with mapping=cartesian and follower_command=end_pose",
                self.leader_device,
                self.leader_channel_type,
                self.follower_device,
                self.follower_channel_type,
            )));
        }
        if leader.kind != DeviceType::Robot || follower.kind != DeviceType::Robot {
            return Err(ConfigError::Validation(format!(
                "pairing {}:{} -> {}:{} must target robot channels",
                self.leader_device,
                self.leader_channel_type,
                self.follower_device,
                self.follower_channel_type
            )));
        }
        if self.leader_device == self.follower_device
            && self.leader_channel_type == self.follower_channel_type
        {
            return Err(ConfigError::Validation(
                "pairing leader and follower channel must differ".into(),
            ));
        }
        if !leader.publish_states.contains(&self.leader_state) {
            return Err(ConfigError::Validation(format!(
                "pairing {}:{} leader_state {:?} is not present in publish_states",
                self.leader_device, self.leader_channel_type, self.leader_state
            )));
        }
        match self.leader_input {
            None => {
                if self.control_group.is_some()
                    || self.grip_threshold.is_some()
                    || self.trigger_max_width_m.is_some()
                {
                    return Err(ConfigError::Validation(
                        "pairing control_group, grip_threshold, and trigger_max_width_m require leader_input"
                            .into(),
                    ));
                }
            }
            Some(ControllerInputKind::Grip) | Some(ControllerInputKind::Trigger) => {
                let group_id = self.control_group.as_deref().ok_or_else(|| {
                    ConfigError::Validation(
                        "controller-input pairing requires control_group".into(),
                    )
                })?;
                let group = config
                    .control_groups
                    .iter()
                    .find(|group| group.id == group_id)
                    .ok_or_else(|| {
                        ConfigError::Validation(format!(
                            "controller-input pairing references unknown control_group \"{group_id}\""
                        ))
                    })?;
                if !group.members.iter().any(|member| {
                    member.device == self.follower_device
                        && member.channel_type == self.follower_channel_type
                }) {
                    return Err(ConfigError::Validation(format!(
                        "controller-input pairing follower {}:{} is not a member of control_group \"{group_id}\"",
                        self.follower_device, self.follower_channel_type
                    )));
                }
                if !leader
                    .publish_states
                    .contains(&RobotStateKind::ControllerInput)
                {
                    return Err(ConfigError::Validation(format!(
                        "controller-input pairing leader {}:{} must publish input",
                        self.leader_device, self.leader_channel_type
                    )));
                }
                let leader_is_mode_controller = group.mode_controller.device == self.leader_device
                    && group.mode_controller.channel_type == self.leader_channel_type;
                let leader_is_episode_controller = group.episode_controller.device
                    == self.leader_device
                    && group.episode_controller.channel_type == self.leader_channel_type;
                if !leader_is_mode_controller && !leader_is_episode_controller {
                    return Err(ConfigError::Validation(format!(
                        "controller-input pairing leader {}:{} must be group mode_controller or episode_controller",
                        self.leader_device, self.leader_channel_type
                    )));
                }
            }
        }
        match self.mapping {
            MappingStrategy::DirectJoint => {
                if self.leader_input.is_some() {
                    return Err(ConfigError::Validation(
                        "controller-input pairing does not support direct-joint mapping".into(),
                    ));
                }
                // Hard predicate per teleop-policy redesign: leader publishes
                // joint_position, follower accepts joint_position commands,
                // DOFs match, and BOTH drivers must opt in via
                // `direct_joint_compatibility`. Cross-vendor pairs are
                // intentionally rejected here -- drivers own the safety
                // story for joint-space teleop.
                if self.leader_state != RobotStateKind::JointPosition {
                    return Err(ConfigError::Validation(format!(
                        "direct-joint mapping requires leader_state=joint_position (got {:?}) for {}:{} -> {}:{}",
                        self.leader_state,
                        self.leader_device,
                        self.leader_channel_type,
                        self.follower_device,
                        self.follower_channel_type,
                    )));
                }
                if self.follower_command != RobotCommandKind::JointPosition {
                    return Err(ConfigError::Validation(format!(
                        "direct-joint mapping requires follower_command=joint_position (got {:?}) for {}:{} -> {}:{}",
                        self.follower_command,
                        self.leader_device,
                        self.leader_channel_type,
                        self.follower_device,
                        self.follower_channel_type,
                    )));
                }
                // `supported_commands` is `#[serde(skip)]`: persisted
                // configs don't carry it. Only enforce the predicate
                // when the field has been populated (i.e. by the
                // controller's runtime refresh of driver queries),
                // otherwise trust the loaded config and let runtime
                // surface the mismatch.
                if !follower.supported_commands.is_empty()
                    && !follower
                        .supported_commands
                        .contains(&RobotCommandKind::JointPosition)
                {
                    return Err(ConfigError::Validation(format!(
                        "direct-joint mapping: follower {}:{} does not advertise joint_position in supported_commands",
                        self.follower_device, self.follower_channel_type,
                    )));
                }
                self.validate_direct_joint_dof_and_index_map(leader, follower)?;
                // The whitelist check is also runtime-populated; skip
                // when neither side carries any whitelist entries
                // (e.g. parsed from TOML without a driver refresh) so
                // standalone config tests can round-trip without
                // surfacing a phantom rejection.
                let whitelist_present = !leader.direct_joint_compatibility.can_lead.is_empty()
                    || !follower.direct_joint_compatibility.can_follow.is_empty();
                if whitelist_present {
                    self.require_direct_joint_compatibility(
                        leader_device,
                        leader,
                        follower_device,
                        follower,
                    )?;
                }
            }
            MappingStrategy::Cartesian => {
                if self.leader_input == Some(ControllerInputKind::Grip) {
                    if self.leader_state != RobotStateKind::Pose
                        || self.follower_command != RobotCommandKind::EndPose
                        || !self.cartesian_relative
                    {
                        return Err(ConfigError::Validation(
                            "Grip controller-input mapping requires leader_state=pose, cartesian_relative=true, and follower_command=end_pose"
                                .into(),
                        ));
                    }
                    let threshold = self.grip_threshold.ok_or_else(|| {
                        ConfigError::Validation(
                            "Grip controller-input mapping requires grip_threshold".into(),
                        )
                    })?;
                    if !threshold.is_finite() || !(0.0..=1.0).contains(&threshold) {
                        return Err(ConfigError::Validation(
                            "Grip controller-input mapping grip_threshold must be finite and in [0, 1]"
                                .into(),
                        ));
                    }
                    if self.trigger_max_width_m.is_some() {
                        return Err(ConfigError::Validation(
                            "Grip controller-input mapping does not accept trigger_max_width_m"
                                .into(),
                        ));
                    }
                } else if self.leader_state != RobotStateKind::EndEffectorPose
                    || self.follower_command != RobotCommandKind::EndPose
                {
                    return Err(ConfigError::Validation(
                        "cartesian mapping requires leader_state=end_effector_pose and follower_command=end_pose"
                            .into(),
                    ));
                }
                if !follower.supported_commands.is_empty()
                    && !follower
                        .supported_commands
                        .contains(&RobotCommandKind::EndPose)
                {
                    return Err(ConfigError::Validation(format!(
                        "cartesian mapping: follower {}:{} does not advertise end_pose in supported_commands",
                        self.follower_device, self.follower_channel_type,
                    )));
                }
                if !self.joint_index_map.is_empty() || !self.joint_scales.is_empty() {
                    return Err(ConfigError::Validation(
                        "cartesian mapping does not use joint_index_map or joint_scales".into(),
                    ));
                }
            }
            MappingStrategy::Parallel => {
                // Single-DOF parallel-gripper teleop. The mapping ratio
                // lives in joint_scales[0] so the wire format stays
                // compatible with the router's existing scaling code path.
                if (self.leader_input != Some(ControllerInputKind::Trigger)
                    && leader.dof != Some(1))
                    || follower.dof != Some(1)
                {
                    return Err(ConfigError::Validation(format!(
                        "parallel mapping requires dof=1 on both sides for {}:{} -> {}:{} (got leader={:?}, follower={:?})",
                        self.leader_device,
                        self.leader_channel_type,
                        self.follower_device,
                        self.follower_channel_type,
                        leader.dof,
                        follower.dof,
                    )));
                }
                let expected_leader_state =
                    if self.leader_input == Some(ControllerInputKind::Trigger) {
                        RobotStateKind::Pose
                    } else {
                        RobotStateKind::ParallelPosition
                    };
                if self.leader_state != expected_leader_state {
                    return Err(ConfigError::Validation(format!(
                        "parallel mapping requires leader_state={} (got {:?}) for {}:{} -> {}:{}",
                        expected_leader_state.topic_suffix(),
                        self.leader_state,
                        self.leader_device,
                        self.leader_channel_type,
                        self.follower_device,
                        self.follower_channel_type,
                    )));
                }
                if !matches!(
                    self.follower_command,
                    RobotCommandKind::ParallelPosition | RobotCommandKind::ParallelMit
                ) {
                    return Err(ConfigError::Validation(format!(
                        "parallel mapping requires follower_command in {{parallel_position, parallel_mit}} (got {:?}) for {}:{} -> {}:{}",
                        self.follower_command,
                        self.leader_device,
                        self.leader_channel_type,
                        self.follower_device,
                        self.follower_channel_type,
                    )));
                }
                if !follower.supported_commands.is_empty()
                    && !follower
                        .supported_commands
                        .contains(&RobotCommandKind::ParallelPosition)
                    && !follower
                        .supported_commands
                        .contains(&RobotCommandKind::ParallelMit)
                {
                    return Err(ConfigError::Validation(format!(
                        "parallel mapping: follower {}:{} does not advertise parallel_position or parallel_mit in supported_commands",
                        self.follower_device, self.follower_channel_type,
                    )));
                }
                if !self.joint_index_map.is_empty() {
                    return Err(ConfigError::Validation(
                        "parallel mapping does not use joint_index_map (ratio lives in joint_scales[0])".into(),
                    ));
                }
                if self.joint_scales.len() != 1 {
                    return Err(ConfigError::Validation(format!(
                        "parallel mapping requires exactly one joint_scales entry (the ratio); got {} for {}:{} -> {}:{}",
                        self.joint_scales.len(),
                        self.leader_device,
                        self.leader_channel_type,
                        self.follower_device,
                        self.follower_channel_type,
                    )));
                }
                let ratio = self.joint_scales[0];
                if !ratio.is_finite() || ratio == 0.0 {
                    return Err(ConfigError::Validation(format!(
                        "parallel mapping ratio must be finite and non-zero (got {ratio}) for {}:{} -> {}:{}",
                        self.leader_device,
                        self.leader_channel_type,
                        self.follower_device,
                        self.follower_channel_type,
                    )));
                }
                if self.leader_input == Some(ControllerInputKind::Trigger) {
                    if self.grip_threshold.is_some() {
                        return Err(ConfigError::Validation(
                            "Trigger controller-input mapping does not accept grip_threshold"
                                .into(),
                        ));
                    }
                    if self.joint_scales != [1.0] {
                        return Err(ConfigError::Validation(
                            "Trigger controller-input mapping requires joint_scales = [1.0]".into(),
                        ));
                    }
                    let max_width = self.trigger_max_width_m.ok_or_else(|| {
                        ConfigError::Validation(
                            "Trigger controller-input mapping requires trigger_max_width_m".into(),
                        )
                    })?;
                    if !max_width.is_finite()
                        || !(0.0..=0.2).contains(&max_width)
                        || max_width == 0.0
                    {
                        return Err(ConfigError::Validation(
                            "Trigger controller-input mapping trigger_max_width_m must be finite and in (0, 0.2]"
                                .into(),
                        ));
                    }
                } else if self.leader_input.is_some() {
                    return Err(ConfigError::Validation(
                        "parallel controller-input mapping requires leader_input=trigger".into(),
                    ));
                }
            }
        }
        if !self.ruckig_smoothing_enabled {
            let required_feedback = self.follower_command.feedback_state_kind();
            if !follower.publish_states.contains(&required_feedback) {
                return Err(ConfigError::Validation(format!(
                    "pairing {}:{} -> {}:{}: ruckig_smoothing_enabled=false requires follower publish_states to contain {} for follower_command={}",
                    self.leader_device,
                    self.leader_channel_type,
                    self.follower_device,
                    self.follower_channel_type,
                    required_feedback.topic_suffix(),
                    self.follower_command.topic_suffix(),
                )));
            }
        }
        if self.joint_scales.iter().any(|value| !value.is_finite()) {
            return Err(ConfigError::Validation(
                "pairing joint_scales must be finite".into(),
            ));
        }
        Ok(())
    }

    /// Technical (driver-agnostic) DOF and `joint_index_map` checks for a
    /// direct-joint mapping. Ported from the legacy `PairConfig` validator
    /// so the channel-pairing path catches the same misconfigurations the
    /// device-pairing path used to:
    ///
    /// - Identity mapping requires `leader.dof >= follower.dof`.
    /// - An explicit `joint_index_map` must have one entry per follower
    ///   joint, and every leader index must be in range.
    /// - `joint_scales`, when present, must align with either the
    ///   `joint_index_map` length or the follower DOF.
    ///
    /// Driver name is intentionally NOT consulted here: cross-vendor
    /// direct-joint pairings (e.g. AIRBOT Play leader -> AGX Nero
    /// follower) are allowed whenever the joint shapes line up.
    fn validate_direct_joint_dof_and_index_map(
        &self,
        leader: &DeviceChannelConfigV2,
        follower: &DeviceChannelConfigV2,
    ) -> Result<(), ConfigError> {
        let leader_dof = leader.dof.unwrap_or(0);
        let follower_dof = follower.dof.unwrap_or(0);

        if self.joint_index_map.is_empty() {
            if leader_dof < follower_dof {
                return Err(ConfigError::Validation(format!(
                    "pairing {}:{} -> {}:{}: direct-joint identity mapping requires leader dof ({leader_dof}) >= follower dof ({follower_dof}); add a joint_index_map to remap",
                    self.leader_device,
                    self.leader_channel_type,
                    self.follower_device,
                    self.follower_channel_type,
                )));
            }
        } else {
            if self.joint_index_map.len() != follower_dof as usize {
                return Err(ConfigError::Validation(format!(
                    "pairing {}:{} -> {}:{}: joint_index_map length ({}) must match follower dof ({follower_dof})",
                    self.leader_device,
                    self.leader_channel_type,
                    self.follower_device,
                    self.follower_channel_type,
                    self.joint_index_map.len(),
                )));
            }
            for (index, leader_joint) in self.joint_index_map.iter().enumerate() {
                if *leader_joint >= leader_dof {
                    return Err(ConfigError::Validation(format!(
                        "pairing {}:{} -> {}:{}: joint_index_map[{index}]={} exceeds leader dof ({leader_dof})",
                        self.leader_device,
                        self.leader_channel_type,
                        self.follower_device,
                        self.follower_channel_type,
                        leader_joint,
                    )));
                }
            }
        }

        if !self.joint_scales.is_empty() {
            let expected_len = if self.joint_index_map.is_empty() {
                follower_dof as usize
            } else {
                self.joint_index_map.len()
            };
            if self.joint_scales.len() != expected_len {
                return Err(ConfigError::Validation(format!(
                    "pairing {}:{} -> {}:{}: joint_scales length ({}) must match {expected_len} mapped follower joints",
                    self.leader_device,
                    self.leader_channel_type,
                    self.follower_device,
                    self.follower_channel_type,
                    self.joint_scales.len(),
                )));
            }
        }

        Ok(())
    }

    /// Hard predicate on the per-channel `direct_joint_compatibility`
    /// blob each driver reports in its `query --json`. BOTH directions
    /// must opt in (leader's `can_lead` lists the follower peer, AND
    /// follower's `can_follow` lists the leader peer); otherwise the
    /// pairing is rejected. This is the safety story for joint-space
    /// teleop: drivers vouch for the peer they accept, and the wizard
    /// refuses pairings that haven't been declared. Operators wanting
    /// cross-vendor direct-joint teleop must update both device
    /// executables to advertise each other before the pairing will
    /// validate.
    fn require_direct_joint_compatibility(
        &self,
        leader_device: &BinaryDeviceConfig,
        leader_channel: &DeviceChannelConfigV2,
        follower_device: &BinaryDeviceConfig,
        follower_channel: &DeviceChannelConfigV2,
    ) -> Result<(), ConfigError> {
        let leader_meta = &leader_channel.direct_joint_compatibility;
        let follower_meta = &follower_channel.direct_joint_compatibility;
        let leader_endorses = leader_meta.can_lead.iter().any(|peer| {
            peer.driver == follower_device.driver
                && peer.channel_type == follower_channel.channel_type
        });
        let follower_endorses = follower_meta.can_follow.iter().any(|peer| {
            peer.driver == leader_device.driver && peer.channel_type == leader_channel.channel_type
        });
        if leader_endorses && follower_endorses {
            return Ok(());
        }
        let mut missing = Vec::new();
        if !leader_endorses {
            missing.push(format!(
                "leader driver \"{}\" must list follower peer (driver=\"{}\", channel_type=\"{}\") in direct_joint_compatibility.can_lead",
                leader_device.driver,
                follower_device.driver,
                follower_channel.channel_type,
            ));
        }
        if !follower_endorses {
            missing.push(format!(
                "follower driver \"{}\" must list leader peer (driver=\"{}\", channel_type=\"{}\") in direct_joint_compatibility.can_follow",
                follower_device.driver,
                leader_device.driver,
                leader_channel.channel_type,
            ));
        }
        Err(ConfigError::Validation(format!(
            "direct-joint mapping rejects {}:{} -> {}:{}: {}",
            self.leader_device,
            self.leader_channel_type,
            self.follower_device,
            self.follower_channel_type,
            missing.join("; "),
        )))
    }
}

#[derive(Debug, Clone, Serialize, Deserialize, Default)]
pub struct VisualizerConfig {
    #[serde(default = "default_visualizer_port")]
    pub port: u16,
}

impl VisualizerConfig {
    pub fn validate(&self) -> Result<(), ConfigError> {
        VisualizerRuntimeConfig {
            port: self.port,
            cameras: Vec::new(),
            robots: Vec::new(),
            preview_output_mode: PreviewOutputMode::default(),
        }
        .validate()
    }
}

#[derive(Debug, Clone, Serialize, Deserialize)]
pub struct VisualizerCameraSourceConfig {
    pub channel_id: String,
    /// Topic identifying the channel's bus root + channel type. The
    /// visualizer derives the actual subscribed topic name from the
    /// `preview_output_mode` it was launched in:
    /// - `Jpeg`  -> `<bus_root>/<channel_type>/preview-jpeg`
    /// - `Encoded` -> `<bus_root>/<channel_type>/preview-config` +
    ///   `<bus_root>/<channel_type>/preview-packets`
    pub bus_root: String,
    pub channel_type: String,
    #[serde(default)]
    pub preview_resize_policy: PreviewResizePolicy,
    #[serde(default)]
    pub source_width: Option<u32>,
    #[serde(default)]
    pub source_height: Option<u32>,
}

#[derive(Debug, Clone, Serialize, Deserialize)]
pub struct VisualizerRobotSourceConfig {
    pub channel_id: String,
    pub state_kind: RobotStateKind,
    pub state_topic: String,
    /// Optional per-element value bounds for this state kind. The visualizer
    /// forwards them to the UI so bars can be normalized against the real
    /// hardware envelope instead of an arbitrary fallback.
    #[serde(default)]
    pub value_min: Vec<f64>,
    #[serde(default)]
    pub value_max: Vec<f64>,
}

/// One sensor (IMU/tactile/etc.) sample topic the visualizer should
/// subscribe to and forward to the UI. The visualizer opens a
/// `publish_subscribe::<[u8]>` service with a `SensorFrameHeader` user
/// header per entry — payload bytes are interpreted according to
/// `sensor_kind`.
#[derive(Debug, Clone, Serialize, Deserialize)]
pub struct VisualizerSensorSourceConfig {
    pub channel_id: String,
    pub channel_type: String,
    pub device_name: String,
    pub bus_root: String,
    pub sensor_kind: SensorStateKind,
    pub sample_topic: String,
    /// Driver-reported sample rate. Used by the UI to size sparkline
    /// windows and rate limits; not authoritative for actual cadence.
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub sample_rate_hz: Option<f64>,
    /// Tactile point count for `TactilePointCloud2` channels. `None`
    /// for IMU-style fixed-shape kinds.
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub tactile_point_count: Option<u32>,
    /// Shape `[rows, cols]` for tactile channels. Phase 1 only emits
    /// `[5, 5]`; future variable-shape support fills this from the
    /// driver's shape hints.
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub tactile_grid: Option<[u32; 2]>,
}

#[derive(Debug, Clone, Serialize, Deserialize)]
pub struct VisualizerRuntimeConfigV2 {
    pub port: u16,
    #[serde(default)]
    pub camera_sources: Vec<VisualizerCameraSourceConfig>,
    #[serde(default)]
    pub robot_sources: Vec<VisualizerRobotSourceConfig>,
    #[serde(default)]
    pub sensor_sources: Vec<VisualizerSensorSourceConfig>,
    /// Mode the encoder is configured to emit; selects which iceoryx2
    /// topics the visualizer subscribes to per camera and which binary
    /// WS message kind the visualizer broadcasts to UI clients.
    #[serde(default)]
    pub preview_output_mode: PreviewOutputMode,
}

impl VisualizerRuntimeConfigV2 {
    pub fn from_file(path: &Path) -> Result<Self, ConfigError> {
        let text = std::fs::read_to_string(path)?;
        text.parse()
    }

    pub fn validate(&self) -> Result<(), ConfigError> {
        VisualizerRuntimeConfig {
            port: self.port,
            cameras: self
                .camera_sources
                .iter()
                .map(|source| source.channel_id.clone())
                .collect(),
            robots: self
                .robot_sources
                .iter()
                .map(|source| source.channel_id.clone())
                .collect(),
            preview_output_mode: self.preview_output_mode,
        }
        .validate()?;
        Ok(())
    }
}

impl FromStr for VisualizerRuntimeConfigV2 {
    type Err = ConfigError;

    fn from_str(s: &str) -> Result<Self, Self::Err> {
        let config: VisualizerRuntimeConfigV2 = toml::from_str(s)?;
        config.validate()?;
        Ok(config)
    }
}

/// Tuning for the teleop router's leader-velocity estimator. The router feeds
/// ruckig a `target_velocity` so a moving target tracks fluidly; a raw 2-point
/// finite difference is noise/jitter-sensitive at high leader rates, so the
/// router low-passes it with a dt-aware EMA. `time_constant_ms` overrides the
/// EMA time constant; when `None` the router auto-resolves it to
/// `max(floor_ms, measured_leader_interval)` so the floor provides smoothing at
/// high rates while low rates stay responsive.
#[derive(Debug, Clone, Serialize, Deserialize)]
pub struct LeaderVelocityFilterConfig {
    #[serde(default)]
    pub time_constant_ms: Option<f64>,
    #[serde(default = "default_velocity_filter_floor_ms")]
    pub floor_ms: f64,
}

fn default_velocity_filter_floor_ms() -> f64 {
    DEFAULT_VELOCITY_FILTER_FLOOR_MS
}

/// Default EMA time-constant floor (ms) for the leader-velocity estimator.
pub const DEFAULT_VELOCITY_FILTER_FLOOR_MS: f64 = 50.0;

impl Default for LeaderVelocityFilterConfig {
    fn default() -> Self {
        Self {
            time_constant_ms: None,
            floor_ms: DEFAULT_VELOCITY_FILTER_FLOOR_MS,
        }
    }
}

#[derive(Debug, Clone, Serialize, Deserialize)]
#[serde(deny_unknown_fields)]
pub struct TeleopRuntimeConfigV2 {
    pub process_id: String,
    pub leader_channel_id: String,
    pub follower_channel_id: String,
    pub leader_state_kind: RobotStateKind,
    pub leader_state_topic: String,
    pub follower_command_kind: RobotCommandKind,
    pub follower_command_topic: String,
    /// Whether the router continuously applies ruckig trajectory smoothing.
    /// When false, ruckig is used only for safe startup alignment before raw
    /// mapped forwarding; matching follower feedback is mandatory for that
    /// alignment.
    #[serde(default = "default_enabled_true")]
    pub ruckig_smoothing_enabled: bool,
    /// Follower-state subscription used to align the router's ruckig
    /// trajectory at startup. During continuous smoothing it also bounds how
    /// far the published command may lead the live follower (the
    /// wedged-follower guard). It may be `None` only when smoothing is enabled;
    /// the router then starts from the first leader target with zero velocity.
    #[serde(default)]
    pub follower_state_kind: Option<RobotStateKind>,
    #[serde(default)]
    pub follower_state_topic: Option<String>,
    /// Follower-channel kinematic limits (per-DoF velocity/acceleration/
    /// jerk + cartesian). The router feeds these to ruckig so the generated
    /// command stream respects the follower's mechanical envelope.
    #[serde(default)]
    pub follower_motion_limits: MotionLimits,
    /// Router control-loop frequency (Hz). Resolved by the controller from
    /// the pairing's `router_loop_hz`, the follower channel's
    /// `control_frequency_hz`, then [`DEFAULT_TELEOP_CONTROL_RATE_HZ`].
    #[serde(default = "default_teleop_control_rate_hz")]
    pub control_rate_hz: f64,
    #[serde(default = "default_mapping")]
    pub mapping: MappingStrategy,
    #[serde(default)]
    pub joint_index_map: Vec<u32>,
    #[serde(default)]
    pub joint_scales: Vec<f64>,
    #[serde(
        default = "default_cartesian_base_transform",
        skip_serializing_if = "cartesian_base_transform_is_identity"
    )]
    pub cartesian_base_transform: [f64; 7],
    #[serde(
        default = "default_cartesian_position_scales",
        skip_serializing_if = "cartesian_position_scales_are_identity"
    )]
    pub cartesian_position_scales: [f64; 3],
    #[serde(default)]
    pub cartesian_relative: bool,
    #[serde(default)]
    pub leader_gate_topic: Option<String>,
    #[serde(default)]
    pub group_permit_topic: Option<String>,
    #[serde(default)]
    pub group_permit_timeout_ms: Option<u64>,
    #[serde(default)]
    pub control_group_id: Option<String>,
    #[serde(default)]
    pub route_health_topic: Option<String>,
    #[serde(
        default = "default_cartesian_base_transform",
        skip_serializing_if = "cartesian_base_transform_is_identity"
    )]
    pub cartesian_tool_alignment: [f64; 7],
    #[serde(default, skip_serializing_if = "cartesian_orientation_frame_is_tool")]
    pub cartesian_orientation_frame: CartesianOrientationFrame,
    #[serde(default = "default_relative_hold_timeout_ms")]
    pub relative_hold_timeout_ms: u64,
    #[serde(default = "default_relative_fault_timeout_ms")]
    pub relative_fault_timeout_ms: u64,
    #[serde(default)]
    pub follower_mode_info_topic: Option<String>,
    #[serde(default)]
    pub command_defaults: ChannelCommandDefaults,
    /// Tuning for the leader-velocity EMA estimator (see
    /// [`LeaderVelocityFilterConfig`]).
    #[serde(default)]
    pub velocity_filter: LeaderVelocityFilterConfig,
}

#[derive(Debug, Clone, Serialize, Deserialize)]
pub struct TeleopControlGroupMemberRuntimeConfigV2 {
    pub member_id: String,
    pub info_mode_topic: String,
    pub control_mode_topic: String,
    pub disabled_settle_ms: u64,
    #[serde(default)]
    pub park_on_operator_disable: bool,
}

#[derive(Debug, Clone, Serialize, Deserialize)]
pub struct TeleopRouteRuntimeConfigV2 {
    pub route_id: String,
    pub input_kind: ControllerInputKind,
    pub controller_input_topic: String,
    pub grip_threshold: Option<f64>,
    pub trigger_max_width_m: Option<f64>,
    pub gate_topic: Option<String>,
    pub parallel_topic: Option<String>,
    pub health_topic: String,
}

#[derive(Debug, Clone, Serialize, Deserialize)]
pub struct TeleopControlGroupRuntimeConfigV2 {
    /// Use Disabled as the alternate mode for position-only followers.
    #[serde(default)]
    pub toggle_disabled_following: bool,
    pub process_id: String,
    pub group_id: String,
    pub mode_controller_input_topic: String,
    pub episode_controller_input_topic: String,
    pub members: Vec<TeleopControlGroupMemberRuntimeConfigV2>,
    pub routes: Vec<TeleopRouteRuntimeConfigV2>,
    pub permit_topic: String,
    pub button_chord_ms: f64,
    pub input_timeout_ms: u64,
    pub mode_ack_timeout_ms: u64,
    pub route_health_timeout_ms: u64,
}

fn default_teleop_control_rate_hz() -> f64 {
    DEFAULT_TELEOP_CONTROL_RATE_HZ
}

/// Default teleop router control-loop frequency (Hz) used when neither the
/// pairing's `router_loop_hz` nor the follower channel's
/// `control_frequency_hz` is set. 250 Hz matches the airbot-play arm's
/// native control rate and gives ruckig a fine interpolation grid.
pub const DEFAULT_TELEOP_CONTROL_RATE_HZ: f64 = 250.0;

/// Maximum number of camera tiles rendered side-by-side in **one** preview
/// row.
///
/// Configuring more camera channels still keeps every channel in the
/// recording pipeline AND in the live preview — the visualizer subscribes
/// to all enabled cameras and the UIs render every channel — but tiles
/// wrap onto additional rows once a row already holds this many tiles.
/// This keeps each tile wide enough to honour the requested 16:10 box
/// without shrinking below the readability threshold, while no longer
/// silently hiding extra channels from the operator.
///
/// Encoded as a `u32` for trivial FFI compatibility with the C++ camera
/// drivers.
pub const MAX_PREVIEW_CAMERAS: usize = 3;

impl TeleopRuntimeConfigV2 {
    pub fn from_file(path: &Path) -> Result<Self, ConfigError> {
        let text = std::fs::read_to_string(path)?;
        text.parse()
    }

    pub fn validate(&self) -> Result<(), ConfigError> {
        if self.process_id.trim().is_empty() {
            return Err(ConfigError::Validation(
                "teleop runtime v2: process_id must not be empty".into(),
            ));
        }
        if self.leader_channel_id.trim().is_empty() || self.follower_channel_id.trim().is_empty() {
            return Err(ConfigError::Validation(
                "teleop runtime v2: leader_channel_id and follower_channel_id must not be empty"
                    .into(),
            ));
        }
        if self.leader_state_topic.trim().is_empty()
            || self.follower_command_topic.trim().is_empty()
        {
            return Err(ConfigError::Validation(
                "teleop runtime v2: state and command topics must not be empty".into(),
            ));
        }
        let is_group_route = self.control_group_id.is_some();
        if let Some(group_id) = self.control_group_id.as_deref() {
            if group_id.trim().is_empty()
                || self
                    .route_health_topic
                    .as_deref()
                    .is_none_or(|topic| topic.trim().is_empty())
            {
                return Err(ConfigError::Validation(
                    "teleop runtime v2: group routes require non-empty control_group_id and route_health_topic"
                        .into(),
                ));
            }
            if self.group_permit_topic.is_some() != self.group_permit_timeout_ms.is_some() {
                return Err(ConfigError::Validation(
                    "teleop runtime v2: group_permit_topic and group_permit_timeout_ms must be set together"
                        .into(),
                ));
            }
            if self.group_permit_timeout_ms == Some(0) {
                return Err(ConfigError::Validation(
                    "teleop runtime v2: group_permit_timeout_ms must be > 0".into(),
                ));
            }
        } else if self.group_permit_topic.is_some()
            || self.group_permit_timeout_ms.is_some()
            || self.route_health_topic.is_some()
        {
            return Err(ConfigError::Validation(
                "teleop runtime v2: group permit and health fields require control_group_id".into(),
            ));
        }
        if self.joint_scales.iter().any(|scale| !scale.is_finite()) {
            return Err(ConfigError::Validation(
                "teleop runtime v2: joint_scales must be finite".into(),
            ));
        }
        if self
            .cartesian_base_transform
            .iter()
            .any(|value| !value.is_finite())
        {
            return Err(ConfigError::Validation(
                "teleop runtime v2: cartesian_base_transform values must be finite".into(),
            ));
        }
        if !cartesian_base_transform_has_nonzero_quaternion(&self.cartesian_base_transform) {
            return Err(ConfigError::Validation(
                "teleop runtime v2: cartesian_base_transform must contain a nonzero quaternion"
                    .into(),
            ));
        }
        if self.mapping != MappingStrategy::Cartesian
            && !cartesian_base_transform_is_identity(&self.cartesian_base_transform)
        {
            return Err(ConfigError::Validation(
                "teleop runtime v2: cartesian_base_transform is only valid for cartesian mapping"
                    .into(),
            ));
        }
        if self.cartesian_relative {
            if !is_group_route {
                return Err(ConfigError::Validation(
                    "teleop runtime v2: cartesian_relative requires control_group_id".into(),
                ));
            }
            if self.ruckig_smoothing_enabled {
                return Err(ConfigError::Validation(
                    "teleop runtime v2: cartesian_relative requires ruckig_smoothing_enabled=false"
                        .into(),
                ));
            }
            if self.mapping != MappingStrategy::Cartesian
                || self.follower_command_kind != RobotCommandKind::EndPose
                || self.leader_state_kind != RobotStateKind::Pose
            {
                return Err(ConfigError::Validation(
                    "teleop runtime v2: cartesian_relative requires a group Pose leader and end_pose cartesian mapping"
                        .into(),
                ));
            }
            if !cartesian_base_transform_is_identity(&self.cartesian_base_transform) {
                return Err(ConfigError::Validation(
                    "teleop runtime v2: cartesian_relative uses cartesian_tool_alignment; cartesian_base_transform must be identity"
                        .into(),
                ));
            }
            if self.leader_gate_topic.as_deref().is_none_or(str::is_empty)
                || self.follower_state_kind != Some(RobotStateKind::EndEffectorPose)
                || self
                    .follower_state_topic
                    .as_deref()
                    .is_none_or(str::is_empty)
            {
                return Err(ConfigError::Validation(
                    "teleop runtime v2: cartesian_relative requires leader gate and follower pose topics"
                        .into(),
                ));
            }
            if self.relative_hold_timeout_ms == 0
                || self.relative_fault_timeout_ms <= self.relative_hold_timeout_ms
            {
                return Err(ConfigError::Validation(
                    "teleop runtime v2: relative timeouts must satisfy 0 < hold < fault".into(),
                ));
            }
            if self
                .cartesian_tool_alignment
                .iter()
                .any(|value| !value.is_finite())
                || !cartesian_base_transform_has_nonzero_quaternion(&self.cartesian_tool_alignment)
            {
                return Err(ConfigError::Validation(
                    "teleop runtime v2: cartesian_tool_alignment must be a finite pose with a nonzero quaternion"
                        .into(),
                ));
            }
            if self.cartesian_orientation_frame == CartesianOrientationFrame::Base
                && !cartesian_base_transform_is_identity(&self.cartesian_tool_alignment)
            {
                return Err(ConfigError::Validation(
                    "teleop runtime v2: cartesian_orientation_frame=base requires identity cartesian_tool_alignment"
                        .into(),
                ));
            }
            if self
                .follower_mode_info_topic
                .as_deref()
                .is_none_or(str::is_empty)
            {
                return Err(ConfigError::Validation(
                    "teleop runtime v2: cartesian_relative requires follower mode info".into(),
                ));
            }
        } else {
            if !cartesian_base_transform_is_identity(&self.cartesian_tool_alignment) {
                return Err(ConfigError::Validation(
                    "teleop runtime v2: cartesian_tool_alignment requires cartesian_relative=true"
                        .into(),
                ));
            }
            if self.cartesian_orientation_frame != CartesianOrientationFrame::Tool {
                return Err(ConfigError::Validation(
                    "teleop runtime v2: cartesian_orientation_frame requires cartesian_relative=true"
                        .into(),
                ));
            }
        }
        if self
            .cartesian_position_scales
            .iter()
            .any(|scale| !scale.is_finite() || *scale <= 0.0)
        {
            return Err(ConfigError::Validation(
                "teleop runtime v2: cartesian_position_scales values must be positive and finite"
                    .into(),
            ));
        }
        if self.mapping != MappingStrategy::Cartesian
            && !cartesian_position_scales_are_identity(&self.cartesian_position_scales)
        {
            return Err(ConfigError::Validation(
                "teleop runtime v2: cartesian_position_scales is only valid for cartesian mapping"
                    .into(),
            ));
        }
        if !self.ruckig_smoothing_enabled {
            let Some(follower_state_kind) = self.follower_state_kind else {
                return Err(ConfigError::Validation(
                    "teleop runtime v2: ruckig_smoothing_enabled=false requires follower_state_kind and follower_state_topic"
                        .into(),
                ));
            };
            if self
                .follower_state_topic
                .as_deref()
                .is_none_or(|topic| topic.trim().is_empty())
            {
                return Err(ConfigError::Validation(
                    "teleop runtime v2: ruckig_smoothing_enabled=false requires follower_state_kind and follower_state_topic"
                        .into(),
                ));
            }
            let required_feedback = self.follower_command_kind.feedback_state_kind();
            if follower_state_kind != required_feedback {
                return Err(ConfigError::Validation(format!(
                    "teleop runtime v2: follower_state_kind={} must match follower_command_kind={} feedback kind {} when ruckig_smoothing_enabled=false",
                    follower_state_kind.topic_suffix(),
                    self.follower_command_kind.topic_suffix(),
                    required_feedback.topic_suffix(),
                )));
            }
        }
        if is_group_route {
            match self.mapping {
                MappingStrategy::Cartesian => {
                    if self.group_permit_topic.is_some() || self.group_permit_timeout_ms.is_some() {
                        return Err(ConfigError::Validation(
                            "teleop runtime v2: group cartesian route encodes permit in its private gate"
                                .into(),
                        ));
                    }
                }
                MappingStrategy::Parallel => {
                    if self.leader_state_kind != RobotStateKind::ParallelPosition
                        || self.leader_gate_topic.is_some()
                        || self
                            .group_permit_topic
                            .as_deref()
                            .is_none_or(|topic| topic.trim().is_empty())
                    {
                        return Err(ConfigError::Validation(
                            "teleop runtime v2: group parallel route requires private parallel leader and permit"
                                .into(),
                        ));
                    }
                }
                MappingStrategy::DirectJoint => {
                    return Err(ConfigError::Validation(
                        "teleop runtime v2: control groups do not support direct-joint routes"
                            .into(),
                    ));
                }
            }
        }
        Ok(())
    }
}

impl FromStr for TeleopRuntimeConfigV2 {
    type Err = ConfigError;

    fn from_str(s: &str) -> Result<Self, Self::Err> {
        let config: TeleopRuntimeConfigV2 = toml::from_str(s)?;
        config.validate()?;
        Ok(config)
    }
}

/// Recording-role specific fields. Required when
/// `EncoderRuntimeConfigV2.role = Recording`; rejected at validation
/// otherwise.
#[derive(Debug, Clone, Serialize, Deserialize)]
pub struct RecordingEncoderConfig {
    pub codec: EncoderCodec,
    #[serde(default)]
    pub backend: EncoderBackend,
    #[serde(default = "default_queue_size")]
    pub queue_size: u32,
    pub fps: u32,
    /// iceoryx2 service name for the per-camera recording packet
    /// stream. Strict delivery (no overflow, publisher blocks on slow
    /// subscriber).
    pub packet_topic: String,
    #[serde(default)]
    pub chroma_subsampling: ChromaSubsampling,
    #[serde(default)]
    pub crf: Option<u8>,
    #[serde(default)]
    pub preset: Option<String>,
    #[serde(default)]
    pub tune: Option<String>,
    #[serde(default = "default_bit_depth")]
    pub bit_depth: u8,
    #[serde(default)]
    pub color_space: EncoderColorSpace,
    /// Passthrough-only: synthesize a true IDR from the next intra frame on
    /// a keyframe request (see `DeviceChannelConfigV2::passthrough_idr_synthesis`).
    /// Ignored by every non-passthrough backend.
    #[serde(default)]
    pub passthrough_idr_synthesis: bool,
}

/// Preview-role specific fields. Required when
/// `EncoderRuntimeConfigV2.role = Preview`; rejected at validation
/// otherwise.
#[derive(Debug, Clone, Serialize, Deserialize)]
pub struct PreviewEncoderConfig {
    pub output_mode: PreviewOutputMode,
    pub color_codec: EncoderCodec,
    pub depth_codec: EncoderCodec,
    #[serde(default)]
    pub backend: EncoderBackend,
    #[serde(default)]
    pub resize_policy: PreviewResizePolicy,
    pub width: u32,
    pub height: u32,
    pub fps: u32,
    pub gop_seconds: u32,
    #[serde(default)]
    pub crf: Option<u8>,
    pub jpeg_quality: i32,
    /// Service name for the per-camera encoded preview packet topic
    /// (encoded mode only). Best-effort delivery; safe overflow on.
    #[serde(default)]
    pub packet_topic: Option<String>,
    /// Service name for the per-camera preview JPEG topic (jpeg mode
    /// only). Carries `CameraFrameHeader` with `pixel_format = Mjpeg`.
    #[serde(default)]
    pub jpeg_topic: Option<String>,
    /// Service name for the per-camera `PreviewControl` subscription.
    /// Always required for preview encoders (used by `set_preview_size`).
    pub control_topic: String,
    /// Passthrough-only: synthesize a true IDR from the next intra frame on
    /// a keyframe request (see `DeviceChannelConfigV2::passthrough_idr_synthesis`).
    /// Ignored by every non-passthrough backend.
    #[serde(default)]
    pub passthrough_idr_synthesis: bool,
}

#[derive(Debug, Clone, Serialize, Deserialize)]
pub struct EncoderRuntimeConfigV2 {
    pub process_id: String,
    pub channel_id: String,
    pub frame_topic: String,
    /// Selects which runtime fans out below. The controller spawns one
    /// `Recording` and (optionally) one `Preview` encoder per camera
    /// channel.
    pub role: EncoderRole,
    /// Required iff `role == Recording`. Errors at validation
    /// otherwise.
    #[serde(default)]
    pub recording: Option<RecordingEncoderConfig>,
    /// Required iff `role == Preview`. Errors at validation otherwise.
    #[serde(default)]
    pub preview: Option<PreviewEncoderConfig>,
}

impl EncoderRuntimeConfigV2 {
    pub fn from_file(path: &Path) -> Result<Self, ConfigError> {
        let text = std::fs::read_to_string(path)?;
        text.parse()
    }

    pub fn validate(&self) -> Result<(), ConfigError> {
        if self.process_id.trim().is_empty()
            || self.channel_id.trim().is_empty()
            || self.frame_topic.trim().is_empty()
        {
            return Err(ConfigError::Validation(
                "encoder runtime v2: process_id, channel_id, and frame_topic must not be empty"
                    .into(),
            ));
        }
        match self.role {
            EncoderRole::Recording => {
                let rec = self.recording.as_ref().ok_or_else(|| {
                    ConfigError::Validation(
                        "encoder runtime v2: role=recording requires [recording] block".into(),
                    )
                })?;
                if self.preview.is_some() {
                    return Err(ConfigError::Validation(
                        "encoder runtime v2: role=recording must not include [preview] block"
                            .into(),
                    ));
                }
                rec.validate()?;
            }
            EncoderRole::Preview => {
                let prev = self.preview.as_ref().ok_or_else(|| {
                    ConfigError::Validation(
                        "encoder runtime v2: role=preview requires [preview] block".into(),
                    )
                })?;
                if self.recording.is_some() {
                    return Err(ConfigError::Validation(
                        "encoder runtime v2: role=preview must not include [recording] block"
                            .into(),
                    ));
                }
                prev.validate()?;
            }
        }
        Ok(())
    }
}

impl RecordingEncoderConfig {
    fn validate(&self) -> Result<(), ConfigError> {
        if self.packet_topic.trim().is_empty() {
            return Err(ConfigError::Validation(
                "encoder runtime v2: recording.packet_topic must not be empty".into(),
            ));
        }
        if self.fps == 0 || self.fps > 1000 {
            return Err(ConfigError::Validation(format!(
                "encoder runtime v2: recording.fps must be 1..1000, got {}",
                self.fps
            )));
        }
        EncoderConfig {
            video_codec: self.codec,
            depth_codec: self.codec,
            backend: self.backend,
            video_backend: self.backend,
            depth_backend: self.backend,
            chroma_subsampling: self.chroma_subsampling,
            crf: self.crf,
            preset: self.preset.clone(),
            tune: self.tune.clone(),
            bit_depth: self.bit_depth,
            color_space: self.color_space,
            queue_size: self.queue_size,
            preview: EncoderPreviewConfig::default(),
        }
        .validate()
    }
}

impl PreviewEncoderConfig {
    fn validate(&self) -> Result<(), ConfigError> {
        if self.control_topic.trim().is_empty() {
            return Err(ConfigError::Validation(
                "encoder runtime v2: preview.control_topic must not be empty".into(),
            ));
        }
        if self.width == 0 || self.height == 0 {
            return Err(ConfigError::Validation(
                "encoder runtime v2: preview.width and preview.height must be > 0".into(),
            ));
        }
        if self.fps == 0 || self.fps > 1000 {
            return Err(ConfigError::Validation(format!(
                "encoder runtime v2: preview.fps must be 1..1000, got {}",
                self.fps
            )));
        }
        if self.gop_seconds == 0 {
            return Err(ConfigError::Validation(
                "encoder runtime v2: preview.gop_seconds must be > 0".into(),
            ));
        }
        if !(1..=100).contains(&self.jpeg_quality) {
            return Err(ConfigError::Validation(
                "encoder runtime v2: preview.jpeg_quality must be 1..100".into(),
            ));
        }
        match self.output_mode {
            PreviewOutputMode::Encoded => {
                if self.color_codec != EncoderCodec::H264 {
                    return Err(ConfigError::Validation(format!(
                        "encoder runtime v2: preview.output_mode=encoded requires color_codec=h264, got {}",
                        self.color_codec.as_str()
                    )));
                }
                if self.depth_codec != EncoderCodec::Rvl {
                    return Err(ConfigError::Validation(format!(
                        "encoder runtime v2: preview.output_mode=encoded requires depth_codec=rvl, got {}",
                        self.depth_codec.as_str()
                    )));
                }
                if self
                    .packet_topic
                    .as_deref()
                    .is_none_or(|t| t.trim().is_empty())
                {
                    return Err(ConfigError::Validation(
                        "encoder runtime v2: preview.output_mode=encoded requires packet_topic"
                            .into(),
                    ));
                }
            }
            PreviewOutputMode::Jpeg => {
                if self.resize_policy == PreviewResizePolicy::FixedSource {
                    return Err(ConfigError::Validation(
                        "encoder runtime v2: preview.resize_policy=fixed-source requires output_mode=encoded"
                            .into(),
                    ));
                }
                if self
                    .jpeg_topic
                    .as_deref()
                    .is_none_or(|t| t.trim().is_empty())
                {
                    return Err(ConfigError::Validation(
                        "encoder runtime v2: preview.output_mode=jpeg requires jpeg_topic".into(),
                    ));
                }
            }
        }
        Ok(())
    }
}

impl FromStr for EncoderRuntimeConfigV2 {
    type Err = ConfigError;

    fn from_str(s: &str) -> Result<Self, Self::Err> {
        let config: EncoderRuntimeConfigV2 = toml::from_str(s)?;
        config.validate()?;
        Ok(config)
    }
}

#[derive(Debug, Clone, Serialize, Deserialize)]
pub struct AssemblerCameraRuntimeConfigV2 {
    pub channel_id: String,
    pub width: u32,
    pub height: u32,
    pub fps: u32,
    pub pixel_format: PixelFormat,
    pub codec: EncoderCodec,
    /// Per-camera recording packet topic. Carries `kind = Packet` and
    /// terminating `kind = EndOfStream` per episode.
    pub recording_packet_topic: String,
}

impl AssemblerCameraRuntimeConfigV2 {
    pub fn container(&self) -> ContainerKind {
        container_for(self.codec)
    }
}

#[derive(Debug, Clone, Serialize, Deserialize)]
pub struct AssemblerObservationRuntimeConfigV2 {
    pub channel_id: String,
    pub state_kind: RobotStateKind,
    pub state_topic: String,
    pub value_len: u32,
}

#[derive(Debug, Clone, Serialize, Deserialize)]
pub struct AssemblerActionRuntimeConfigV2 {
    pub channel_id: String,
    pub command_kind: RobotCommandKind,
    pub command_topic: String,
    /// MCAP/LeRobot action suffix. Defaults to `command_kind.topic_suffix()`
    /// for ordinary command topics; derived action taps override it.
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub record_name: Option<String>,
    #[serde(default = "default_enabled_true")]
    pub training: bool,
    #[serde(default)]
    pub retain_previous_sample: bool,
    /// Maximum age of a causal training action; None permits event-driven holds.
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub max_age_ms: Option<u64>,
    pub value_len: u32,
}

impl AssemblerActionRuntimeConfigV2 {
    pub fn record_name(&self) -> &str {
        self.record_name
            .as_deref()
            .unwrap_or(self.command_kind.topic_suffix())
    }
}

/// One recordable sensor channel published as iceoryx2 dynamic `[u8]`
/// payload with `SensorFrameHeader` user_header. Shape / dtype live in
/// the per-sample header — assembler does not duplicate them here.
#[derive(Debug, Clone, Serialize, Deserialize)]
pub struct AssemblerSensorRuntimeConfigV2 {
    pub channel_id: String,
    pub sensor_kind: SensorStateKind,
    pub sensor_topic: String,
}

#[derive(Debug, Clone, Serialize, Deserialize)]
pub struct AssemblerRuntimeConfigV2 {
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub lerobot: Option<LeRobotExportConfig>,
    pub process_id: String,
    pub format: EpisodeFormat,
    pub fps: u32,
    pub chunk_size: u32,
    /// Maximum wait, in milliseconds, after `RecordingStop` for every
    /// camera's recording packet stream to emit `EndOfStream`. Bounds
    /// how long a crashed encoder can pin an episode in the assembler
    /// before the episode is removed.
    #[serde(alias = "missing_video_timeout_ms")]
    pub missing_eos_timeout_ms: u64,
    pub staging_dir: String,
    /// See `AssemblerConfig::staging_slots`.
    #[serde(default = "default_staging_slots")]
    pub staging_slots: u32,
    #[serde(default)]
    pub cameras: Vec<AssemblerCameraRuntimeConfigV2>,
    #[serde(default)]
    pub observations: Vec<AssemblerObservationRuntimeConfigV2>,
    #[serde(default)]
    pub actions: Vec<AssemblerActionRuntimeConfigV2>,
    #[serde(default)]
    pub sensors: Vec<AssemblerSensorRuntimeConfigV2>,
    pub embedded_config_toml: String,
}

impl AssemblerRuntimeConfigV2 {
    pub fn from_file(path: &Path) -> Result<Self, ConfigError> {
        let text = std::fs::read_to_string(path)?;
        text.parse()
    }

    pub fn validate(&self) -> Result<(), ConfigError> {
        if let Some(export) = &self.lerobot {
            export.validate()?;
            if self.format != EpisodeFormat::LeRobotV2_1 {
                return Err(ConfigError::Validation(
                    "aligned export requires lerobot-v2.1".into(),
                ));
            }
            for field in &export.state_fields {
                if !self
                    .observations
                    .iter()
                    .any(|o| format!("{}/{}", o.channel_id, o.state_kind.topic_suffix()) == *field)
                {
                    return Err(ConfigError::Validation(format!(
                        "unknown training state field: {field}"
                    )));
                }
            }
            if self.cameras.iter().any(|c| c.codec == EncoderCodec::Rvl) {
                return Err(ConfigError::Validation(
                    "aligned RGB export does not support RVL depth streams".into(),
                ));
            }
        }

        if self.process_id.trim().is_empty() || self.staging_dir.trim().is_empty() {
            return Err(ConfigError::Validation(
                "assembler runtime v2: process_id and staging_dir must not be empty".into(),
            ));
        }
        if self.fps == 0 || self.fps > 1000 || self.chunk_size == 0 {
            return Err(ConfigError::Validation(
                "assembler runtime v2: fps must be 1..1000 and chunk_size must be > 0".into(),
            ));
        }
        if self.missing_eos_timeout_ms == 0 {
            return Err(ConfigError::Validation(
                "assembler runtime v2: missing_eos_timeout_ms must be > 0".into(),
            ));
        }
        if self.staging_slots == 0 || self.staging_slots > 64 {
            return Err(ConfigError::Validation(
                "assembler runtime v2: staging_slots must be in 1..=64".into(),
            ));
        }
        // Sensor-only sessions are valid (cora imu/tactile/gripper without a
        // camera): the runtime EOS gate already tolerates zero cameras
        // (`all_cameras_eos(0)` is trivially true). Only reject a session with
        // nothing to record at all — across every recorded stream kind.
        if self.cameras.is_empty()
            && self.observations.is_empty()
            && self.actions.is_empty()
            && self.sensors.is_empty()
        {
            return Err(ConfigError::Validation(
                "assembler runtime v2: at least one camera, observation, action, or sensor stream is required"
                    .into(),
            ));
        }
        for camera in &self.cameras {
            if camera.recording_packet_topic.trim().is_empty() {
                return Err(ConfigError::Validation(format!(
                    "assembler runtime v2: camera \"{}\" requires non-empty recording_packet_topic",
                    camera.channel_id,
                )));
            }
        }
        for sensor in &self.sensors {
            if sensor.sensor_topic.trim().is_empty() {
                return Err(ConfigError::Validation(format!(
                    "assembler runtime v2: sensor \"{}/{}\" requires non-empty sensor_topic",
                    sensor.channel_id,
                    sensor.sensor_kind.topic_suffix(),
                )));
            }
        }
        for action in &self.actions {
            if action.command_topic.trim().is_empty() {
                return Err(ConfigError::Validation(format!(
                    "assembler runtime v2: action \"{}/{}\" requires non-empty command_topic",
                    action.channel_id,
                    action.record_name(),
                )));
            }
            if action.record_name().trim().is_empty() || action.record_name().contains('/') {
                return Err(ConfigError::Validation(format!(
                    "assembler runtime v2: action record_name must be one non-empty path segment (got {:?})",
                    action.record_name(),
                )));
            }
        }
        if self.embedded_config_toml.trim().is_empty() {
            return Err(ConfigError::Validation(
                "assembler runtime v2: embedded_config_toml must not be empty".into(),
            ));
        }
        Ok(())
    }
}

impl FromStr for AssemblerRuntimeConfigV2 {
    type Err = ConfigError;

    fn from_str(s: &str) -> Result<Self, Self::Err> {
        let config: AssemblerRuntimeConfigV2 = toml::from_str(s)?;
        config.validate()?;
        Ok(config)
    }
}

#[derive(Debug, Clone, Serialize, Deserialize, PartialEq, Eq)]
pub struct DirectJointCompatibilityPeer {
    pub driver: String,
    pub channel_type: String,
}

#[derive(Debug, Clone, Default, Serialize, Deserialize, PartialEq, Eq)]
pub struct DirectJointCompatibility {
    #[serde(default)]
    pub can_lead: Vec<DirectJointCompatibilityPeer>,
    #[serde(default)]
    pub can_follow: Vec<DirectJointCompatibilityPeer>,
}

#[derive(Debug, Clone, Serialize, Deserialize, PartialEq)]
pub struct DeviceQueryChannel {
    pub channel_type: String,
    pub kind: DeviceType,
    pub available: bool,
    /// Display label for this channel (e.g., "AIRBOT E2", "V4L2 Camera").
    /// Falls back to the parent device's `device_label` when None.
    #[serde(default)]
    pub channel_label: Option<String>,
    /// Default user-facing name to use when this channel is first added to
    /// a project (e.g., "airbot_play_arm", "airbot_e2", "camera"). The
    /// controller stores this in `DeviceChannelConfigV2.name`. Falls back
    /// to channel_type when None.
    #[serde(default)]
    pub default_name: Option<String>,
    #[serde(default)]
    pub modes: Vec<String>,
    #[serde(default)]
    pub profiles: Vec<CameraChannelProfile>,
    #[serde(default)]
    pub supported_states: Vec<RobotStateKind>,
    #[serde(default)]
    pub supported_commands: Vec<RobotCommandKind>,
    #[serde(default)]
    pub supports_fk: bool,
    #[serde(default)]
    pub supports_ik: bool,
    pub dof: Option<u32>,
    pub default_control_frequency_hz: Option<f64>,
    #[serde(default)]
    pub direct_joint_compatibility: DirectJointCompatibility,
    #[serde(default)]
    pub defaults: ChannelCommandDefaults,
    /// Per-state value limits reported by the driver. The controller
    /// persists these on the channel config so the visualizer can render
    /// limit-aware bars and (later) the safety layer can clip targets.
    #[serde(default)]
    pub value_limits: Vec<StateValueLimitsEntry>,
    /// Per-DoF kinematic limits (velocity/acceleration/jerk) reported by
    /// the driver. Required for command-capable robot channels: the teleop
    /// router feeds them to its ruckig trajectory generator. Read-only
    /// channels may leave them empty. The controller validates these when
    /// ingesting the driver schema.
    #[serde(default)]
    pub motion_limits: MotionLimits,
    /// Sensor sample kinds this channel can publish. Only populated for
    /// `kind = "sensor"` driver entries.
    #[serde(default)]
    pub supported_sensor_kinds: Vec<SensorStateKind>,
    /// Driver-suggested sample period for sensor channels (`None` for
    /// camera/robot). Only populated for `kind = "sensor"`.
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub default_sample_rate_hz: Option<f64>,
    /// Per-kind shape hints reported by the driver (`[N, 6]` for a
    /// tactile cloud, etc.). Only populated for `kind = "sensor"`.
    #[serde(default)]
    pub sensor_shape_hints: std::collections::BTreeMap<SensorStateKind, Vec<u32>>,
    #[serde(default)]
    pub optional_info: toml::Table,
}

#[derive(Debug, Clone, Serialize, Deserialize, PartialEq)]
pub struct DeviceQueryDevice {
    pub id: String,
    pub device_class: String,
    pub device_label: String,
    /// Default user-facing name for the *device* row when the wizard collapses
    /// multiple channels into a single device entry (e.g. "airbot_play",
    /// "realsense", "agx_nero"). Falls back to `driver.replace('-', '_')`
    /// when absent.
    #[serde(default)]
    pub default_device_name: Option<String>,
    #[serde(default)]
    pub optional_info: toml::Table,
    #[serde(default)]
    pub channels: Vec<DeviceQueryChannel>,
}

#[derive(Debug, Clone, Serialize, Deserialize, PartialEq)]
pub struct DeviceQueryResponse {
    pub driver: String,
    #[serde(default)]
    pub devices: Vec<DeviceQueryDevice>,
}

#[derive(Debug, Clone)]
pub struct ResolvedCameraChannel {
    pub channel_id: String,
    pub device_name: String,
    pub bus_root: String,
    pub channel_type: String,
    pub frame_topic: String,
    pub width: u32,
    pub height: u32,
    pub fps: u32,
    pub pixel_format: PixelFormat,
}

#[derive(Debug, Clone)]
pub struct ResolvedRobotChannel {
    pub channel_id: String,
    pub device_name: String,
    pub driver: String,
    pub bus_root: String,
    pub channel_type: String,
    pub dof: u32,
    pub state_topics: Vec<(RobotStateKind, String)>,
    pub recorded_states: Vec<RobotStateKind>,
    pub control_frequency_hz: f64,
    pub command_defaults: ChannelCommandDefaults,
    pub value_limits: Vec<StateValueLimitsEntry>,
}

/// One sensor channel resolved from `ProjectConfig`. Mirrors
/// `ResolvedRobotChannel`'s role for sensor channels: exposes the
/// per-(sensor_kind) sample topics the visualizer/assembler subscribe
/// to, plus the shape hints needed to interpret the raw `[u8]`
/// payload.
#[derive(Debug, Clone)]
pub struct ResolvedSensorChannel {
    pub channel_id: String,
    pub device_name: String,
    pub driver: String,
    pub bus_root: String,
    pub channel_type: String,
    /// `(sensor_kind, sample_topic)` pairs for every kind the channel
    /// is configured to publish.
    pub sample_topics: Vec<(SensorStateKind, String)>,
    pub sample_rate_hz: f64,
    /// Per-kind shape hints reported by the driver (e.g. `[25, 6]`
    /// for a 5x5 tactile grid). Keyed by the same `SensorStateKind`
    /// that appears in `sample_topics`.
    pub sensor_shape_hints: std::collections::BTreeMap<SensorStateKind, Vec<u32>>,
}

fn preview_resize_policy(
    pixel_format: PixelFormat,
    preview: &EncoderPreviewConfig,
) -> PreviewResizePolicy {
    if pixel_format == PixelFormat::H264AnnexB
        && preview.output_mode == PreviewOutputMode::Encoded
        && preview.color_codec == EncoderCodec::H264
    {
        PreviewResizePolicy::FixedSource
    } else {
        PreviewResizePolicy::Dynamic
    }
}

impl ProjectConfig {
    pub fn from_file(path: &Path) -> Result<Self, ConfigError> {
        let text = std::fs::read_to_string(path)?;
        text.parse()
    }

    /// Empty project shell used by interactive setup before devices are finalized.
    pub fn draft_setup_template() -> Self {
        Self {
            project_name: default_project_name(),
            mode: CollectionMode::Intervention,
            episode: EpisodeConfig::default(),
            devices: Vec::new(),
            pairings: Vec::new(),
            control_groups: Vec::new(),
            assembler: AssemblerConfig::default(),
            storage: StorageConfig::default(),
            monitor: MonitorConfig::default(),
            controller: ControllerConfig::default(),
            visualizer: VisualizerConfig { port: 19090 },
            ui: UiRuntimeConfig::default(),
            runtime: RuntimeConfig::default(),
            cora_bridge: CoraBridgeConfig {
                publish_episode_state: true,
            },
        }
    }

    pub fn validate(&self) -> Result<(), ConfigError> {
        if self.project_name.trim().is_empty() {
            return Err(ConfigError::Validation(
                "project_name must not be empty".into(),
            ));
        }
        self.episode.validate()?;
        if self.devices.is_empty() {
            return Err(ConfigError::Validation(
                "at least one [[devices]] entry is required".into(),
            ));
        }
        let mut names = HashSet::new();
        let mut bus_roots = HashSet::new();
        let mut piper_motion_interfaces = HashSet::new();
        for device in &self.devices {
            if !names.insert(device.name.as_str()) {
                return Err(ConfigError::Validation(format!(
                    "duplicate device name: \"{}\"",
                    device.name
                )));
            }
            if !bus_roots.insert(device.bus_root.as_str()) {
                return Err(ConfigError::Validation(format!(
                    "duplicate bus_root: \"{}\"",
                    device.bus_root
                )));
            }
            if device.driver == "piper"
                && device
                    .extra
                    .get("motion")
                    .and_then(|motion| motion.get("enabled"))
                    .and_then(toml::Value::as_bool)
                    == Some(true)
            {
                if let Some(interface) = device.extra.get("interface").and_then(toml::Value::as_str)
                {
                    if !piper_motion_interfaces.insert(interface) {
                        return Err(ConfigError::Validation(format!(
                            "multiple motion-enabled PiPER devices on interface {interface}"
                        )));
                    }
                }
            }
            device.validate()?;
        }
        self.validate_control_groups()?;
        for pairing in &self.pairings {
            pairing.validate(self)?;
        }
        // Both modes accept any pairing count: teleop is the only mode the
        // wizard exposes now, and the operator may save a teleop project
        // before assembling pairings (e.g. while iterating on device
        // selection in step 1). Downstream consumers (`teleop_runtime_configs_v2`)
        // simply emit zero teleop runtimes when no pairings exist; intervention
        // configs still tolerate stray pairings without taking action.
        let _ = self.mode;
        self.validate_per_channel_encoder_configs()?;
        self.validate_preview_compatibility()?;
        self.assembler.validate()?;
        self.storage.validate()?;
        self.monitor.validate()?;
        self.controller.validate()?;
        self.visualizer.validate()?;
        self.ui.validate()?;
        Ok(())
    }

    fn validate_control_groups(&self) -> Result<(), ConfigError> {
        let mut group_ids = HashSet::new();
        let mut member_ids = HashSet::new();
        for group in &self.control_groups {
            if group.id.trim().is_empty() {
                return Err(ConfigError::Validation(
                    "control_groups: id must not be empty".into(),
                ));
            }
            if !group_ids.insert(group.id.as_str()) {
                return Err(ConfigError::Validation(format!(
                    "control_groups: duplicate id \"{}\"",
                    group.id
                )));
            }
            if group.mode_controller.device == group.episode_controller.device
                && group.mode_controller.channel_type == group.episode_controller.channel_type
            {
                return Err(ConfigError::Validation(format!(
                    "control_groups.{}: mode_controller and episode_controller must differ",
                    group.id
                )));
            }
            if !group.button_chord_ms.is_finite() || group.button_chord_ms <= 0.0 {
                return Err(ConfigError::Validation(format!(
                    "control_groups.{}: button_chord_ms must be positive and finite",
                    group.id
                )));
            }
            for (name, value) in [
                ("input_timeout_ms", group.input_timeout_ms),
                ("mode_ack_timeout_ms", group.mode_ack_timeout_ms),
                ("route_health_timeout_ms", group.route_health_timeout_ms),
            ] {
                if value == 0 {
                    return Err(ConfigError::Validation(format!(
                        "control_groups.{}: {name} must be > 0",
                        group.id
                    )));
                }
            }
            self.validate_controller_channel_ref(
                &group.id,
                "mode_controller",
                &group.mode_controller,
            )?;
            self.validate_controller_channel_ref(
                &group.id,
                "episode_controller",
                &group.episode_controller,
            )?;
            if group.members.is_empty() {
                return Err(ConfigError::Validation(format!(
                    "control_groups.{}: members must not be empty",
                    group.id
                )));
            }
            for member in &group.members {
                let Some(device) = self.device_named(&member.device) else {
                    return Err(ConfigError::Validation(format!(
                        "control_groups.{}: member references unknown device \"{}\"",
                        group.id, member.device
                    )));
                };
                let Some(channel) = device.channel_named(&member.channel_type) else {
                    return Err(ConfigError::Validation(format!(
                        "control_groups.{}: member references unknown channel {}:{}",
                        group.id, member.device, member.channel_type
                    )));
                };
                if channel.kind != DeviceType::Robot {
                    return Err(ConfigError::Validation(format!(
                        "control_groups.{}: member {}:{} must be a robot channel",
                        group.id, member.device, member.channel_type
                    )));
                }
                if !channel.enabled {
                    return Err(ConfigError::Validation(format!(
                        "control_groups.{}: member {}:{} must be enabled",
                        group.id, member.device, member.channel_type
                    )));
                }
                let member_id = format!("{}/{}", member.device, member.channel_type);
                if !member_ids.insert(member_id.clone()) {
                    return Err(ConfigError::Validation(format!(
                        "control_groups: duplicate member \"{member_id}\"",
                    )));
                }
            }
            let mut route_ids = HashSet::new();
            for pairing in &self.pairings {
                if pairing.control_group.as_deref() != Some(group.id.as_str()) {
                    continue;
                }
                let route_id = format!(
                    "{}-{}",
                    pairing.follower_device, pairing.follower_channel_type
                );
                if !route_ids.insert(route_id.clone()) {
                    return Err(ConfigError::Validation(format!(
                        "control_groups.{}: duplicate route_id \"{}\"",
                        group.id, route_id
                    )));
                }
            }
        }
        Ok(())
    }

    fn validate_controller_channel_ref(
        &self,
        group_id: &str,
        field: &str,
        reference: &ControllerChannelRef,
    ) -> Result<(), ConfigError> {
        let Some(device) = self.device_named(&reference.device) else {
            return Err(ConfigError::Validation(format!(
                "control_groups.{group_id}: {field} references unknown device \"{}\"",
                reference.device
            )));
        };
        let Some(channel) = device.channel_named(&reference.channel_type) else {
            return Err(ConfigError::Validation(format!(
                "control_groups.{group_id}: {field} references unknown channel {}:{}",
                reference.device, reference.channel_type
            )));
        };
        if !channel.enabled
            || channel.kind != DeviceType::Robot
            || !channel
                .publish_states
                .contains(&RobotStateKind::ControllerInput)
        {
            return Err(ConfigError::Validation(format!(
                "control_groups.{group_id}: {field} must reference a robot channel publishing input",
            )));
        }
        Ok(())
    }

    /// Validate per-channel encoder configs by resolving each one and
    /// delegating to `EncoderConfig::validate()`.
    fn validate_per_channel_encoder_configs(&self) -> Result<(), ConfigError> {
        for device in &self.devices {
            for channel in &device.channels {
                if channel.kind != DeviceType::Camera || !channel.enabled {
                    continue;
                }
                let resolved = channel
                    .record
                    .as_ref()
                    .map(|r| r.resolve())
                    .unwrap_or_default();
                resolved.validate().map_err(|e| {
                    ConfigError::Validation(format!(
                        "device \"{}\" channel \"{}\": record config: {}",
                        device.name, channel.channel_type, e
                    ))
                })?;
            }
        }
        Ok(())
    }

    fn validate_preview_compatibility(&self) -> Result<(), ConfigError> {
        for device in &self.devices {
            for channel in &device.channels {
                if channel.kind != DeviceType::Camera
                    || !channel.enabled
                    || !channel.preview_enabled
                {
                    continue;
                }
                let preview_cfg = channel
                    .preview_settings
                    .as_ref()
                    .map(|p| p.resolve())
                    .unwrap_or_default();
                if preview_cfg.output_mode == PreviewOutputMode::Encoded {
                    continue;
                }
                if channel
                    .profile
                    .as_ref()
                    .is_some_and(|profile| profile.pixel_format == PixelFormat::H264AnnexB)
                {
                    return Err(ConfigError::Validation(format!(
                        "device \"{}\" channel \"{}\": h264-annex-b previews require preview_config.output_mode = \"encoded\"",
                        device.name, channel.channel_type
                    )));
                }
            }
        }

        Ok(())
    }

    pub fn device_named(&self, name: &str) -> Option<&BinaryDeviceConfig> {
        self.devices.iter().find(|device| device.name == name)
    }

    pub fn resolved_camera_channels(&self) -> Vec<ResolvedCameraChannel> {
        let mut channels = Vec::new();
        for device in &self.devices {
            for channel in &device.channels {
                if channel.kind != DeviceType::Camera || !channel.enabled {
                    continue;
                }
                let Some(profile) = channel.profile.as_ref() else {
                    continue;
                };
                let channel_id = device_channel_id(&device.name, &channel.channel_type);
                channels.push(ResolvedCameraChannel {
                    channel_id,
                    device_name: device.name.clone(),
                    bus_root: device.bus_root.clone(),
                    channel_type: channel.channel_type.clone(),
                    frame_topic: camera_frames_topic_v2(&device.bus_root, &channel.channel_type),
                    width: profile.width,
                    height: profile.height,
                    fps: profile.fps,
                    pixel_format: profile.pixel_format,
                });
            }
        }
        channels
    }

    pub fn resolved_robot_channels(&self) -> Vec<ResolvedRobotChannel> {
        let mut channels = Vec::new();
        for device in &self.devices {
            for channel in &device.channels {
                if channel.kind != DeviceType::Robot || !channel.enabled {
                    continue;
                }
                let dof = channel.dof.unwrap_or_default();
                let recorded_states = channel
                    .recorded_states
                    .clone()
                    .unwrap_or_else(|| channel.publish_states.clone());
                let state_topics = channel
                    .publish_states
                    .iter()
                    .copied()
                    .map(|state| {
                        (
                            state,
                            robot_state_topic_v2(&device.bus_root, &channel.channel_type, state),
                        )
                    })
                    .collect::<Vec<_>>();
                channels.push(ResolvedRobotChannel {
                    channel_id: device_channel_id(&device.name, &channel.channel_type),
                    device_name: device.name.clone(),
                    driver: device.driver.clone(),
                    bus_root: device.bus_root.clone(),
                    channel_type: channel.channel_type.clone(),
                    dof,
                    state_topics,
                    recorded_states,
                    control_frequency_hz: channel.control_frequency_hz.unwrap_or(60.0),
                    command_defaults: channel.command_defaults.clone(),
                    value_limits: channel.value_limits.clone(),
                });
            }
        }
        channels
    }

    /// Sensor channels resolved from the project config. Mirrors
    /// `resolved_robot_channels()`: filters enabled `kind = "sensor"`
    /// channels and produces one `(sensor_kind, sample_topic)` entry
    /// per kind the channel publishes.
    pub fn resolved_sensor_channels(&self) -> Vec<ResolvedSensorChannel> {
        let mut channels = Vec::new();
        for device in &self.devices {
            for channel in &device.channels {
                if channel.kind != DeviceType::Sensor || !channel.enabled {
                    continue;
                }
                // Intentional: role-marked non-sample channels (button/metadata)
                // keep `publish_sensors = []` and are skipped here so they never
                // become assembler sensor entries. They emit their own service
                // stream (`EpisodeCommand` / `RecordingMetadata`) instead.
                if channel.publish_sensors.is_empty() {
                    continue;
                }
                let sample_topics = channel
                    .publish_sensors
                    .iter()
                    .copied()
                    .map(|kind| {
                        (
                            kind,
                            channel_sample_topic_v2(&device.bus_root, &channel.channel_type, kind),
                        )
                    })
                    .collect::<Vec<_>>();
                channels.push(ResolvedSensorChannel {
                    channel_id: device_channel_id(&device.name, &channel.channel_type),
                    device_name: device.name.clone(),
                    driver: device.driver.clone(),
                    bus_root: device.bus_root.clone(),
                    channel_type: channel.channel_type.clone(),
                    sample_topics,
                    sample_rate_hz: channel.sample_rate_hz.unwrap_or(0.0),
                    sensor_shape_hints: channel.sensor_shape_hints.clone(),
                });
            }
        }
        channels
    }

    pub fn ui_runtime_config(&self) -> UiRuntimeConfig {
        let mut config = self.ui.clone();
        config.app_mode = UiAppMode::Collect;
        if config.preview_websocket_url.is_none() {
            config.preview_websocket_url = Some(format!("ws://127.0.0.1:{}", self.visualizer.port));
        }
        config
    }

    pub fn visualizer_runtime_config_v2(&self) -> VisualizerRuntimeConfigV2 {
        // Subscribe only to cameras that opt into a live preview
        // (`preview_enabled = true`, default). The visualizer derives
        // the per-camera iceoryx2 topic name from `bus_root` +
        // `channel_type` plus the per-channel preview output_mode.
        let mut first_preview_output_mode = PreviewOutputMode::default();
        let camera_sources = self
            .resolved_camera_channels()
            .into_iter()
            .filter(|camera| {
                self.device_named(&camera.device_name)
                    .and_then(|device| {
                        device
                            .channels
                            .iter()
                            .find(|c| c.channel_type == camera.channel_type)
                    })
                    .is_some_and(|channel| channel.preview_enabled)
            })
            .map(|camera| {
                let channel_cfg = self.device_named(&camera.device_name).and_then(|device| {
                    device
                        .channels
                        .iter()
                        .find(|c| c.channel_type == camera.channel_type)
                });
                let preview_cfg = channel_cfg
                    .and_then(|ch| ch.preview_settings.as_ref())
                    .map(|p| p.resolve())
                    .unwrap_or_default();
                first_preview_output_mode = preview_cfg.output_mode;
                let preview_resize_policy =
                    preview_resize_policy(camera.pixel_format, &preview_cfg);
                VisualizerCameraSourceConfig {
                    channel_id: camera.channel_id,
                    bus_root: camera.bus_root,
                    channel_type: camera.channel_type,
                    preview_resize_policy,
                    source_width: Some(camera.width),
                    source_height: Some(camera.height),
                }
            })
            .collect();
        let robot_sources = self
            .resolved_robot_channels()
            .into_iter()
            .flat_map(|robot| {
                let channel_id = robot.channel_id.clone();
                let value_limits = robot.value_limits.clone();
                robot
                    .state_topics
                    .into_iter()
                    .map(move |(state_kind, state_topic)| {
                        let entry = value_limits
                            .iter()
                            .find(|entry| entry.state_kind == state_kind);
                        VisualizerRobotSourceConfig {
                            channel_id: channel_id.clone(),
                            state_kind,
                            state_topic,
                            value_min: entry.map(|e| e.min.clone()).unwrap_or_default(),
                            value_max: entry.map(|e| e.max.clone()).unwrap_or_default(),
                        }
                    })
            })
            .collect();
        VisualizerRuntimeConfigV2 {
            port: self.visualizer.port,
            camera_sources,
            robot_sources,
            sensor_sources: self.visualizer_sensor_sources_v2(),
            preview_output_mode: first_preview_output_mode,
        }
    }

    /// Visualizer sensor-source list. Split out so the visualizer
    /// config builder stays readable; mirrors the robot/camera arms.
    fn visualizer_sensor_sources_v2(&self) -> Vec<VisualizerSensorSourceConfig> {
        let mut sources = Vec::new();
        for sensor in self.resolved_sensor_channels() {
            let channel_cfg = self.device_named(&sensor.device_name).and_then(|device| {
                device
                    .channels
                    .iter()
                    .find(|c| c.channel_type == sensor.channel_type)
            });
            // Mirror the camera arm: only stream sensors that opt into a live
            // preview (`preview_enabled = true`, the discovery default). A
            // sensor with preview disabled is still recorded but is dropped
            // from the visualizer WS source list.
            if !channel_cfg.is_some_and(|c| c.preview_enabled) {
                continue;
            }
            let sample_rate_hz = channel_cfg.and_then(|c| c.sample_rate_hz);
            for (sensor_kind, sample_topic) in sensor.sample_topics {
                let (tactile_point_count, tactile_grid) = match sensor_kind {
                    SensorStateKind::TactilePointCloud2 => {
                        // The driver hardcodes the Phase 1 layout and no
                        // longer emits tactile_point_count into the config, so
                        // fall back to the fixed 25-point / 5×5 layout when it
                        // is absent. Leaving it None makes the visualizer IPC
                        // reader drop every tactile sample (blank preview).
                        let count = sensor
                            .sensor_shape_hints
                            .get(&sensor_kind)
                            .and_then(|shape| shape.first().copied())
                            .or_else(|| {
                                channel_cfg
                                    .and_then(|c| c.extra.get("tactile_point_count"))
                                    .and_then(|v| v.as_integer())
                                    .filter(|n| *n > 0)
                                    .map(|n| n as u32)
                            })
                            .unwrap_or(TACTILE_DEFAULT_POINT_COUNT);
                        let grid = if count == TACTILE_DEFAULT_POINT_COUNT {
                            // Phase 1: only the 5x5 (25 point) layout is
                            // rendered. Channels with other counts ship the
                            // count but no grid hint.
                            Some(TACTILE_DEFAULT_GRID)
                        } else {
                            None
                        };
                        (Some(count), grid)
                    }
                    SensorStateKind::ImuAccelGyro => (None, None),
                };
                sources.push(VisualizerSensorSourceConfig {
                    channel_id: sensor.channel_id.clone(),
                    channel_type: sensor.channel_type.clone(),
                    device_name: sensor.device_name.clone(),
                    bus_root: sensor.bus_root.clone(),
                    sensor_kind,
                    sample_topic,
                    sample_rate_hz,
                    tactile_point_count,
                    tactile_grid,
                });
            }
        }
        sources
    }

    pub fn encoder_runtime_configs_v2(&self) -> Vec<EncoderRuntimeConfigV2> {
        let mut configs = Vec::new();
        for camera in self.resolved_camera_channels() {
            let channel_cfg = self.device_named(&camera.device_name).and_then(|device| {
                device
                    .channels
                    .iter()
                    .find(|c| c.channel_type == camera.channel_type)
            });
            let record_cfg = channel_cfg
                .and_then(|ch| ch.record.as_ref())
                .map(|r| r.resolve())
                .unwrap_or_default();
            let codec = record_cfg.codec_for_pixel_format(camera.pixel_format);
            let backend = record_cfg.backend_for_pixel_format(camera.pixel_format);
            let preview_enabled = channel_cfg.is_some_and(|channel| channel.preview_enabled);
            let record_enabled = channel_cfg.is_some_and(|channel| channel.record_enabled);
            let passthrough_idr_synthesis =
                channel_cfg.is_some_and(|channel| channel.passthrough_idr_synthesis);

            // Recording-role encoder for every camera with record_enabled.
            if record_enabled {
                configs.push(EncoderRuntimeConfigV2 {
                    process_id: recording_encoder_process_id(&camera.channel_id),
                    channel_id: camera.channel_id.clone(),
                    frame_topic: camera.frame_topic.clone(),
                    role: EncoderRole::Recording,
                    recording: Some(RecordingEncoderConfig {
                        codec,
                        backend,
                        queue_size: record_cfg.queue_size,
                        fps: camera.fps,
                        packet_topic: rollio_bus::recording_packet_service_name(
                            &camera.bus_root,
                            &camera.channel_type,
                        ),
                        chroma_subsampling: record_cfg.chroma_subsampling,
                        crf: record_cfg.crf,
                        preset: record_cfg.preset.clone(),
                        tune: record_cfg.tune.clone(),
                        bit_depth: record_cfg.bit_depth,
                        color_space: record_cfg.color_space,
                        passthrough_idr_synthesis,
                    }),
                    preview: None,
                });
            }

            // Preview-role encoder, if the channel opts in.
            if preview_enabled {
                let preview_cfg = channel_cfg
                    .and_then(|ch| ch.preview_settings.as_ref())
                    .map(|p| p.resolve())
                    .unwrap_or_default();
                let (preview_codec_color, preview_codec_depth) =
                    (preview_cfg.color_codec, preview_cfg.depth_codec);
                let resize_policy = preview_resize_policy(camera.pixel_format, &preview_cfg);
                let (preview_width, preview_height) = match resize_policy {
                    PreviewResizePolicy::Dynamic => (preview_cfg.width, preview_cfg.height),
                    PreviewResizePolicy::FixedSource => (camera.width, camera.height),
                };
                let preview_backend = match resize_policy {
                    PreviewResizePolicy::Dynamic => preview_cfg.backend,
                    PreviewResizePolicy::FixedSource => EncoderBackend::Passthrough,
                };
                let depth_channel = camera.pixel_format == PixelFormat::Depth16;
                let _effective_codec = if depth_channel {
                    preview_codec_depth
                } else {
                    preview_codec_color
                };

                let (packet_topic, jpeg_topic) = match preview_cfg.output_mode {
                    PreviewOutputMode::Encoded => (
                        Some(rollio_bus::preview_packet_service_name(
                            &camera.bus_root,
                            &camera.channel_type,
                        )),
                        None,
                    ),
                    PreviewOutputMode::Jpeg => (
                        None,
                        Some(rollio_bus::preview_jpeg_service_name(
                            &camera.bus_root,
                            &camera.channel_type,
                        )),
                    ),
                };

                configs.push(EncoderRuntimeConfigV2 {
                    process_id: preview_encoder_process_id(&camera.channel_id),
                    channel_id: camera.channel_id.clone(),
                    frame_topic: camera.frame_topic,
                    role: EncoderRole::Preview,
                    recording: None,
                    preview: Some(PreviewEncoderConfig {
                        output_mode: preview_cfg.output_mode,
                        color_codec: preview_codec_color,
                        depth_codec: preview_codec_depth,
                        backend: preview_backend,
                        resize_policy,
                        width: preview_width,
                        height: preview_height,
                        fps: preview_cfg.fps,
                        gop_seconds: preview_cfg.gop_seconds,
                        crf: preview_cfg.crf,
                        jpeg_quality: preview_cfg.jpeg_quality,
                        packet_topic,
                        jpeg_topic,
                        control_topic: rollio_bus::preview_control_service_name(
                            &camera.bus_root,
                            &camera.channel_type,
                        ),
                        passthrough_idr_synthesis,
                    }),
                });
            }
        }
        configs
    }

    pub fn assembler_runtime_config_v2(
        &self,
        embedded_config_toml: String,
    ) -> AssemblerRuntimeConfigV2 {
        let cameras = self
            .resolved_camera_channels()
            .into_iter()
            .filter(|camera| {
                // Only include cameras with record_enabled
                self.device_named(&camera.device_name)
                    .and_then(|device| {
                        device
                            .channels
                            .iter()
                            .find(|c| c.channel_type == camera.channel_type)
                    })
                    .is_some_and(|channel| channel.record_enabled)
            })
            .map(|camera| {
                let channel_cfg = self.device_named(&camera.device_name).and_then(|device| {
                    device
                        .channels
                        .iter()
                        .find(|c| c.channel_type == camera.channel_type)
                });
                let record_cfg = channel_cfg
                    .and_then(|ch| ch.record.as_ref())
                    .map(|r| r.resolve())
                    .unwrap_or_default();
                let codec = record_cfg.codec_for_pixel_format(camera.pixel_format);
                AssemblerCameraRuntimeConfigV2 {
                    channel_id: camera.channel_id.clone(),
                    width: camera.width,
                    height: camera.height,
                    fps: camera.fps,
                    pixel_format: camera.pixel_format,
                    codec,
                    recording_packet_topic: rollio_bus::recording_packet_service_name(
                        &camera.bus_root,
                        &camera.channel_type,
                    ),
                }
            })
            .collect();
        let observations = self
            .resolved_robot_channels()
            .into_iter()
            .flat_map(|robot| {
                let recorded = robot.recorded_states.clone();
                robot
                    .state_topics
                    .into_iter()
                    .filter(move |(state_kind, _)| recorded.contains(state_kind))
                    .map(
                        move |(state_kind, state_topic)| AssemblerObservationRuntimeConfigV2 {
                            channel_id: robot.channel_id.clone(),
                            state_kind,
                            state_topic,
                            value_len: state_kind.value_len(robot.dof),
                        },
                    )
            })
            .collect();
        let actions = self
            .pairings
            .iter()
            .flat_map(|pairing| {
                let Some(follower_device) = self.device_named(&pairing.follower_device) else {
                    return Vec::new();
                };
                let Some(follower) = follower_device.channel_named(&pairing.follower_channel_type)
                else {
                    return Vec::new();
                };
                let dof = follower.dof.unwrap_or_default();
                let bus_root = &follower_device.bus_root;
                if let Some(records) = &pairing.record_actions {
                    return records
                        .iter()
                        .map(|record| AssemblerActionRuntimeConfigV2 {
                            channel_id: device_channel_id(
                                &pairing.follower_device,
                                &pairing.follower_channel_type,
                            ),
                            command_kind: record.kind,
                            command_topic: match record.source {
                                ActionRecordSource::Command => robot_command_topic_v2(
                                    bus_root,
                                    &pairing.follower_channel_type,
                                    record.kind,
                                ),
                                ActionRecordSource::Action => {
                                    rollio_bus::channel_action_service_name(
                                        bus_root,
                                        &pairing.follower_channel_type,
                                        &record.name,
                                    )
                                }
                            },
                            record_name: Some(record.name.clone()),
                            training: record.training,
                            retain_previous_sample: record.retain_previous_sample,
                            max_age_ms: record.max_age_ms,
                            value_len: record.value_len.unwrap_or(match record.kind {
                                RobotCommandKind::EndPose => 7,
                                RobotCommandKind::ParallelPosition
                                | RobotCommandKind::ParallelMit => dof.min(MAX_PARALLEL as u32),
                                _ => dof,
                            }),
                        })
                        .collect();
                }
                // Backward-compatible translation for pre-record_actions projects.
                let mut actions = vec![AssemblerActionRuntimeConfigV2 {
                    channel_id: device_channel_id(
                        &pairing.follower_device,
                        &pairing.follower_channel_type,
                    ),
                    command_kind: pairing.follower_command,
                    command_topic: robot_command_topic_v2(
                        bus_root,
                        &pairing.follower_channel_type,
                        pairing.follower_command,
                    ),
                    record_name: None,
                    training: true,
                    retain_previous_sample: false,
                    max_age_ms: None,
                    value_len: match pairing.follower_command {
                        RobotCommandKind::JointPosition | RobotCommandKind::JointMit => dof,
                        RobotCommandKind::ParallelPosition | RobotCommandKind::ParallelMit => {
                            dof.min(MAX_PARALLEL as u32)
                        }
                        RobotCommandKind::EndPose => 7,
                    },
                }];
                // PiPER publishes the quantized references actually written during following.
                // Keep the requested TCP pose as a separate raw stream.
                if follower_device.driver == "piper"
                    && follower_device
                        .extra
                        .get("motion")
                        .and_then(|motion| motion.get("record_sent_actions"))
                        .and_then(toml::Value::as_bool)
                        == Some(true)
                {
                    let sent = match (
                        pairing.follower_channel_type.as_str(),
                        pairing.follower_command,
                    ) {
                        ("arm", RobotCommandKind::EndPose) => {
                            Some(("joint_position_sent", RobotCommandKind::JointPosition))
                        }
                        ("gripper", RobotCommandKind::ParallelPosition) => {
                            actions.clear();
                            Some(("parallel_position_sent", RobotCommandKind::ParallelPosition))
                        }
                        _ => None,
                    };
                    if let Some((name, kind)) = sent {
                        for action in &mut actions {
                            action.training = false;
                        }
                        actions.push(AssemblerActionRuntimeConfigV2 {
                            channel_id: device_channel_id(
                                &pairing.follower_device,
                                &pairing.follower_channel_type,
                            ),
                            command_kind: kind,
                            command_topic: rollio_bus::channel_action_service_name(
                                bus_root,
                                &pairing.follower_channel_type,
                                name,
                            ),
                            record_name: Some(name.into()),
                            training: true,
                            retain_previous_sample: true,
                            max_age_ms: Some(100),
                            value_len: dof,
                        });
                    }
                }
                if pairing.record_ik_joint_action {
                    actions.push(AssemblerActionRuntimeConfigV2 {
                        channel_id: device_channel_id(
                            &pairing.follower_device,
                            &pairing.follower_channel_type,
                        ),
                        command_kind: RobotCommandKind::JointPosition,
                        command_topic: rollio_bus::channel_action_service_name(
                            bus_root,
                            &pairing.follower_channel_type,
                            "joint_position_ik",
                        ),
                        record_name: Some("joint_position_ik".into()),
                        training: true,
                        retain_previous_sample: false,
                        max_age_ms: None,
                        value_len: dof,
                    });
                }
                actions
            })
            .collect();
        let sensors = self
            .resolved_sensor_channels()
            .into_iter()
            .flat_map(|sensor| {
                let channel_id = sensor.channel_id.clone();
                sensor
                    .sample_topics
                    .into_iter()
                    .map(
                        move |(sensor_kind, sensor_topic)| AssemblerSensorRuntimeConfigV2 {
                            channel_id: channel_id.clone(),
                            sensor_kind,
                            sensor_topic,
                        },
                    )
            })
            .collect();
        AssemblerRuntimeConfigV2 {
            lerobot: self.episode.lerobot.clone(),
            process_id: assembler_process_id_for_format(self.episode.format),
            format: self.episode.format,
            fps: self.episode.fps,
            chunk_size: self.episode.chunk_size,
            missing_eos_timeout_ms: self.assembler.missing_eos_timeout_ms,
            staging_dir: episode_staging_root_v2(&self.assembler.staging_dir),
            staging_slots: self.assembler.staging_slots,
            cameras,
            observations,
            actions,
            sensors,
            embedded_config_toml,
        }
    }

    pub fn teleop_control_group_runtime_configs_v2(
        &self,
    ) -> Vec<TeleopControlGroupRuntimeConfigV2> {
        self.control_groups
            .iter()
            .filter_map(|group| {
                let mode_device = self.device_named(&group.mode_controller.device)?;
                let episode_device = self.device_named(&group.episode_controller.device)?;
                let members = group
                    .members
                    .iter()
                    .filter_map(|member| {
                        let device = self.device_named(&member.device)?;
                        device.channel_named(&member.channel_type)?;
                        Some(TeleopControlGroupMemberRuntimeConfigV2 {
                            member_id: device_channel_id(&member.device, &member.channel_type),
                            info_mode_topic: rollio_bus::channel_mode_info_service_name(
                                &device.bus_root,
                                &member.channel_type,
                            ),
                            control_mode_topic: rollio_bus::channel_mode_control_service_name(
                                &device.bus_root,
                                &member.channel_type,
                            ),
                            disabled_settle_ms: member.disabled_settle_ms,
                            park_on_operator_disable: member.park_on_operator_disable,
                        })
                    })
                    .collect::<Vec<_>>();
                let routes = self
                    .pairings
                    .iter()
                    .filter(|pairing| pairing.control_group.as_deref() == Some(group.id.as_str()))
                    .filter_map(|pairing| {
                        let input_kind = pairing.leader_input?;
                        let leader = self.device_named(&pairing.leader_device)?;
                        let route_id = format!(
                            "{}-{}",
                            pairing.follower_device, pairing.follower_channel_type
                        );
                        let is_grip = input_kind == ControllerInputKind::Grip;
                        Some(TeleopRouteRuntimeConfigV2 {
                            route_id: route_id.clone(),
                            input_kind,
                            controller_input_topic:
                                rollio_bus::channel_controller_input_service_name(
                                    &leader.bus_root,
                                    &pairing.leader_channel_type,
                                ),
                            grip_threshold: if is_grip {
                                pairing.grip_threshold
                            } else {
                                None
                            },
                            trigger_max_width_m: if is_grip {
                                None
                            } else {
                                pairing.trigger_max_width_m
                            },
                            gate_topic: is_grip.then(|| {
                                rollio_bus::teleop_route_gate_service_name(&group.id, &route_id)
                            }),
                            parallel_topic: (!is_grip).then(|| {
                                rollio_bus::teleop_route_parallel_service_name(&group.id, &route_id)
                            }),
                            health_topic: rollio_bus::teleop_route_health_service_name(
                                &group.id, &route_id,
                            ),
                        })
                    })
                    .collect::<Vec<_>>();
                Some(TeleopControlGroupRuntimeConfigV2 {
                    process_id: format!("teleop-group.{}", group.id),
                    toggle_disabled_following: group.toggle_disabled_following,
                    group_id: group.id.clone(),
                    mode_controller_input_topic: rollio_bus::channel_controller_input_service_name(
                        &mode_device.bus_root,
                        &group.mode_controller.channel_type,
                    ),
                    episode_controller_input_topic:
                        rollio_bus::channel_controller_input_service_name(
                            &episode_device.bus_root,
                            &group.episode_controller.channel_type,
                        ),
                    members,
                    routes,
                    permit_topic: rollio_bus::teleop_group_permit_service_name(&group.id),
                    button_chord_ms: group.button_chord_ms,
                    input_timeout_ms: group.input_timeout_ms,
                    mode_ack_timeout_ms: group.mode_ack_timeout_ms,
                    route_health_timeout_ms: group.route_health_timeout_ms,
                })
            })
            .collect()
    }

    pub fn teleop_runtime_configs_v2(&self) -> Vec<TeleopRuntimeConfigV2> {
        self.pairings
            .iter()
            .filter_map(|pairing| {
                let leader_device = self.device_named(&pairing.leader_device)?;
                let follower_device = self.device_named(&pairing.follower_device)?;
                let follower_channel =
                    follower_device.channel_named(&pairing.follower_channel_type)?;
                let group = pairing
                    .control_group
                    .as_deref()
                    .and_then(|id| self.control_groups.iter().find(|group| group.id == id));
                let group_id = match (pairing.leader_input, group) {
                    (Some(_), Some(group)) => Some(group.id.as_str()),
                    (Some(_), None) => return None,
                    (None, _) => None,
                };
                let route_id = format!(
                    "{}-{}",
                    pairing.follower_device, pairing.follower_channel_type
                );
                let is_trigger = pairing.leader_input == Some(ControllerInputKind::Trigger);
                let is_group_grip =
                    group.is_some() && pairing.leader_input == Some(ControllerInputKind::Grip);
                // Router loop rate: explicit per-pairing override, else the
                // follower channel's native control rate, else the default.
                let control_rate_hz = pairing
                    .router_loop_hz
                    .or(follower_channel.control_frequency_hz)
                    .filter(|hz| hz.is_finite() && *hz > 0.0)
                    .unwrap_or(DEFAULT_TELEOP_CONTROL_RATE_HZ);
                // Pick the follower state-kind that matches the command kind so
                // the router can seed ruckig from the follower's current pose
                // and bound how far the command may lead the live follower.
                let follower_state_kind = pairing.follower_command.feedback_state_kind();
                let follower_state_topic = if follower_channel
                    .publish_states
                    .contains(&follower_state_kind)
                {
                    Some(robot_state_topic_v2(
                        &follower_device.bus_root,
                        &pairing.follower_channel_type,
                        follower_state_kind,
                    ))
                } else {
                    None
                };
                Some(TeleopRuntimeConfigV2 {
                    process_id: format!(
                        "teleop.{}.{}.to.{}.{}",
                        pairing.leader_device,
                        pairing.leader_channel_type,
                        pairing.follower_device,
                        pairing.follower_channel_type
                    ),
                    leader_channel_id: device_channel_id(
                        &pairing.leader_device,
                        &pairing.leader_channel_type,
                    ),
                    follower_channel_id: device_channel_id(
                        &pairing.follower_device,
                        &pairing.follower_channel_type,
                    ),
                    leader_state_kind: if is_trigger {
                        RobotStateKind::ParallelPosition
                    } else {
                        pairing.leader_state
                    },
                    leader_state_topic: if is_trigger {
                        rollio_bus::teleop_route_parallel_service_name(
                            group_id.expect("controller-input route requires group"),
                            &route_id,
                        )
                    } else {
                        robot_state_topic_v2(
                            &leader_device.bus_root,
                            &pairing.leader_channel_type,
                            pairing.leader_state,
                        )
                    },
                    follower_command_kind: pairing.follower_command,
                    follower_command_topic: robot_command_topic_v2(
                        &follower_device.bus_root,
                        &pairing.follower_channel_type,
                        pairing.follower_command,
                    ),
                    ruckig_smoothing_enabled: pairing.ruckig_smoothing_enabled,
                    follower_state_kind: follower_state_topic
                        .is_some()
                        .then_some(follower_state_kind),
                    follower_state_topic,
                    follower_motion_limits: follower_channel.motion_limits.clone(),
                    control_rate_hz,
                    mapping: pairing.mapping,
                    joint_index_map: pairing.joint_index_map.clone(),
                    joint_scales: pairing.joint_scales.clone(),
                    cartesian_base_transform: pairing.cartesian_base_transform,
                    cartesian_position_scales: pairing.cartesian_position_scales,
                    cartesian_relative: pairing.cartesian_relative,
                    leader_gate_topic: is_group_grip.then(|| {
                        rollio_bus::teleop_route_gate_service_name(
                            group_id.expect("controller-input route requires group"),
                            &route_id,
                        )
                    }),
                    group_permit_topic: if is_trigger {
                        Some(rollio_bus::teleop_group_permit_service_name(
                            group_id.expect("controller-input route requires group"),
                        ))
                    } else {
                        None
                    },
                    group_permit_timeout_ms: if is_trigger {
                        Some(
                            group
                                .expect("controller-input route requires group")
                                .input_timeout_ms,
                        )
                    } else {
                        None
                    },
                    control_group_id: group.map(|group| group.id.clone()),
                    route_health_topic: group.map(|group| {
                        rollio_bus::teleop_route_health_service_name(&group.id, &route_id)
                    }),
                    cartesian_tool_alignment: pairing.cartesian_tool_alignment,
                    cartesian_orientation_frame: pairing.cartesian_orientation_frame,
                    relative_hold_timeout_ms: pairing.relative_hold_timeout_ms,
                    relative_fault_timeout_ms: pairing.relative_fault_timeout_ms,
                    // Relative routes need mode feedback for clutch re-arming.
                    // NERO routes also use it to discard stale trajectories
                    // across free-drive/command-following transitions.
                    follower_mode_info_topic: (pairing.cartesian_relative
                        || follower_device.driver == "agx-nero")
                        .then(|| {
                            rollio_bus::channel_mode_info_service_name(
                                &follower_device.bus_root,
                                &pairing.follower_channel_type,
                            )
                        }),
                    command_defaults: follower_channel.command_defaults.clone(),
                    velocity_filter: LeaderVelocityFilterConfig {
                        time_constant_ms: pairing.velocity_filter_tau_ms,
                        floor_ms: pairing
                            .velocity_filter_floor_ms
                            .unwrap_or(DEFAULT_VELOCITY_FILTER_FLOOR_MS),
                    },
                })
            })
            .collect()
    }

    pub fn storage_runtime_config(&self) -> StorageRuntimeConfig {
        StorageRuntimeConfig {
            process_id: storage_process_id_for(self.episode.format, self.storage.backend).into(),
            backend: self.storage.backend,
            state_id: Some(storage_state_id_for_project(&self.project_name)),
            output_path: self.storage.output_path.clone(),
            endpoint: self.storage.endpoint.clone(),
            queue_size: self.storage.queue_size,
            dataloop_token: self.storage.dataloop_token.clone(),
            dataloop_project_id: self.storage.dataloop_project_id.clone(),
            spill_dir: self.storage.spill_dir.clone(),
        }
    }
}

fn storage_state_id_for_project(project_name: &str) -> String {
    let mut out = String::with_capacity(project_name.len());
    for ch in project_name.chars() {
        if ch.is_ascii_alphanumeric() || matches!(ch, '_' | '-' | '.') {
            out.push(ch);
        } else {
            out.push('_');
        }
    }
    if out.is_empty() {
        "project".into()
    } else {
        out
    }
}

/// Stable identifier — matches the binary name spawned by the controller —
/// for the storage child chosen by `(format, backend)`. Used as
/// `process_id` in `StorageRuntimeConfig`, `BackpressureEvent`, log lines.
pub fn storage_process_id_for(format: EpisodeFormat, backend: StorageBackend) -> &'static str {
    match (format, backend) {
        (EpisodeFormat::LeRobotV2_1 | EpisodeFormat::LeRobotV3_0, StorageBackend::Local) => {
            "storage-local-lerobot"
        }
        (EpisodeFormat::Mcap, StorageBackend::Local) => "storage-local",
        (_, StorageBackend::Http) => "storage-http",
        (_, StorageBackend::Dataloop) => "storage-dataloop",
    }
}

impl FromStr for ProjectConfig {
    type Err = ConfigError;

    fn from_str(s: &str) -> Result<Self, Self::Err> {
        let config: ProjectConfig = toml::from_str(s)?;
        config.validate()?;
        Ok(config)
    }
}

fn device_channel_id(device_name: &str, channel_type: &str) -> String {
    format!("{device_name}/{channel_type}")
}

fn channel_prefix_v2(bus_root: &str, channel_type: &str) -> String {
    format!("{bus_root}/{channel_type}")
}

fn camera_frames_topic_v2(bus_root: &str, channel_type: &str) -> String {
    format!("{}/frames", channel_prefix_v2(bus_root, channel_type))
}

fn robot_state_topic_v2(bus_root: &str, channel_type: &str, state: RobotStateKind) -> String {
    format!(
        "{}/states/{}",
        channel_prefix_v2(bus_root, channel_type),
        state.topic_suffix()
    )
}

fn channel_sample_topic_v2(
    bus_root: &str,
    channel_type: &str,
    sensor_kind: SensorStateKind,
) -> String {
    format!(
        "{}/samples/{}",
        channel_prefix_v2(bus_root, channel_type),
        sensor_kind.topic_suffix()
    )
}

fn robot_command_topic_v2(bus_root: &str, channel_type: &str, command: RobotCommandKind) -> String {
    format!(
        "{}/commands/{}",
        channel_prefix_v2(bus_root, channel_type),
        command.topic_suffix()
    )
}

/// Encoder process_id for the recording-role child the controller
/// spawns per camera. Distinct from the preview-role process_id so
/// the two children appear as separate iceoryx2 nodes.
pub fn recording_encoder_process_id(channel_id: &str) -> String {
    format!("encoder.{}", channel_id.replace('/', "."))
}

/// Encoder process_id for the preview-role child.
pub fn preview_encoder_process_id(channel_id: &str) -> String {
    format!("preview-encoder.{}", channel_id.replace('/', "."))
}

/// Pick the assembler process_id (matches the eventual binary name)
/// for the project's chosen episode format. The controller uses this
/// to spawn the right sibling crate (`rollio-episode-lerobot` /
/// `rollio-episode-mcap`).
pub fn assembler_process_id_for_format(format: EpisodeFormat) -> String {
    match format {
        EpisodeFormat::LeRobotV2_1 => "episode-lerobot".into(),
        EpisodeFormat::LeRobotV3_0 => "episode-lerobot".into(),
        EpisodeFormat::Mcap => "episode-mcap".into(),
    }
}

fn episode_staging_root_v2(staging_root: &str) -> String {
    Path::new(staging_root)
        .join("episodes")
        .to_string_lossy()
        .into_owned()
}
