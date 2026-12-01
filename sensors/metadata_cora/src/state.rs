//! In-memory recording-metadata snapshot maintained from Cora `camera_info` and
//! `tf_static` callbacks, serialised to the JSON shape the episode assembler
//! injects into MCAP:
//!
//! ```json
//! { "camera_info": { "<frame_id>": "<intrinsics-json>", ... },
//!   "tf_static":   { "<child_frame_id>": "<transform-json>", ... } }
//! ```
//!
//! Each inner value is itself a JSON string because MCAP metadata records are
//! `string -> string` maps. The producer fully owns this schema; the assembler
//! is a dumb relay.

use std::collections::BTreeMap;

use parking_lot::Mutex;
use serde_json::json;

use crate::decode::{CameraInfoSample, TfMessageSample};

pub const RECORD_CAMERA_INFO: &str = "camera_info";
pub const RECORD_TF_STATIC: &str = "tf_static";

#[derive(Default)]
struct Inner {
    /// frame_id (or topic fallback) -> intrinsics JSON value.
    camera_info: BTreeMap<String, serde_json::Value>,
    /// child_frame_id -> transform JSON value.
    tf_static: BTreeMap<String, serde_json::Value>,
    /// Bumped on every mutation; lets the publisher resend only on change.
    revision: u64,
}

#[derive(Default)]
pub struct MetadataState {
    inner: Mutex<Inner>,
}

impl MetadataState {
    pub fn new() -> Self {
        Self::default()
    }

    /// Upsert one camera's intrinsics. `topic` is the fallback key when the
    /// message carries no `header.frame_id`.
    pub fn update_camera_info(&self, topic: &str, s: &CameraInfoSample) {
        let key = if s.frame_id.is_empty() {
            topic.to_string()
        } else {
            s.frame_id.clone()
        };
        let value = json!({
            "frame_id": s.frame_id,
            "topic": topic,
            "width": s.width,
            "height": s.height,
            "distortion_model": s.distortion_model,
            "d": s.d,
            "k": s.k,
            "r": s.r,
            "p": s.p,
            "binning_x": s.binning_x,
            "binning_y": s.binning_y,
            "roi": {
                "x_offset": s.roi.x_offset,
                "y_offset": s.roi.y_offset,
                "height": s.roi.height,
                "width": s.roi.width,
                "do_rectify": s.roi.do_rectify,
            },
        });
        let mut inner = self.inner.lock();
        let changed = inner.camera_info.get(&key) != Some(&value);
        if changed {
            inner.camera_info.insert(key, value);
            inner.revision += 1;
        }
    }

    /// Merge a `tf2_msgs/TFMessage` batch by `child_frame_id` (cumulative,
    /// mirroring how `tf_static` accumulates across publishers).
    pub fn update_tf(&self, s: &TfMessageSample) {
        let mut inner = self.inner.lock();
        let mut changed = false;
        for t in &s.transforms {
            let value = json!({
                "parent_frame_id": t.frame_id,
                "child_frame_id": t.child_frame_id,
                "translation": t.translation,
                "rotation": t.rotation,
                "stamp_us": t.stamp_us,
            });
            if inner.tf_static.get(&t.child_frame_id) != Some(&value) {
                inner.tf_static.insert(t.child_frame_id.clone(), value);
                changed = true;
            }
        }
        if changed {
            inner.revision += 1;
        }
    }

    pub fn revision(&self) -> u64 {
        self.inner.lock().revision
    }

    /// Build `record_name -> { key -> string-value }`.
    pub fn to_records(&self) -> BTreeMap<String, BTreeMap<String, String>> {
        let inner = self.inner.lock();
        let mut records: BTreeMap<String, BTreeMap<String, String>> = BTreeMap::new();
        if !inner.camera_info.is_empty() {
            let entries = inner
                .camera_info
                .iter()
                .map(|(k, v)| (k.clone(), v.to_string()))
                .collect();
            records.insert(RECORD_CAMERA_INFO.to_string(), entries);
        }
        if !inner.tf_static.is_empty() {
            let entries = inner
                .tf_static
                .iter()
                .map(|(k, v)| (k.clone(), v.to_string()))
                .collect();
            records.insert(RECORD_TF_STATIC.to_string(), entries);
        }
        records
    }

    /// Serialise the records map to the transport JSON string.
    pub fn to_json(&self) -> String {
        serde_json::to_string(&self.to_records()).unwrap_or_else(|_| "{}".to_string())
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::decode::{Roi, TfTransform};

    fn cam(frame: &str) -> CameraInfoSample {
        CameraInfoSample {
            ts_us: 1,
            frame_id: frame.to_string(),
            height: 480,
            width: 640,
            distortion_model: "plumb_bob".to_string(),
            d: vec![0.1, 0.2, 0.0, 0.0, 0.0],
            k: [600.0, 0.0, 320.0, 0.0, 600.0, 240.0, 0.0, 0.0, 1.0],
            r: [1.0, 0.0, 0.0, 0.0, 1.0, 0.0, 0.0, 0.0, 1.0],
            p: [
                600.0, 0.0, 320.0, 0.0, 0.0, 600.0, 240.0, 0.0, 0.0, 0.0, 1.0, 0.0,
            ],
            binning_x: 0,
            binning_y: 0,
            roi: Roi::default(),
        }
    }

    #[test]
    fn camera_info_upsert_and_records() {
        let st = MetadataState::new();
        st.update_camera_info("/cam/a/camera_info", &cam("cam_a"));
        let r0 = st.revision();
        // Same value again → no revision bump.
        st.update_camera_info("/cam/a/camera_info", &cam("cam_a"));
        assert_eq!(st.revision(), r0);

        let recs = st.to_records();
        let ci = recs.get(RECORD_CAMERA_INFO).expect("camera_info record");
        assert!(ci.contains_key("cam_a"));
        assert!(ci["cam_a"].contains("\"k\""));
    }

    #[test]
    fn camera_info_empty_frame_falls_back_to_topic() {
        let st = MetadataState::new();
        st.update_camera_info("/cam/b/camera_info", &cam(""));
        let recs = st.to_records();
        assert!(recs[RECORD_CAMERA_INFO].contains_key("/cam/b/camera_info"));
    }

    #[test]
    fn tf_upsert_by_child_frame() {
        let st = MetadataState::new();
        let s = TfMessageSample {
            ts_us: 5,
            transforms: vec![TfTransform {
                frame_id: "base".into(),
                child_frame_id: "cam".into(),
                translation: [1.0, 2.0, 3.0],
                rotation: [0.0, 0.0, 0.0, 1.0],
                stamp_us: 5,
            }],
        };
        st.update_tf(&s);
        let recs = st.to_records();
        assert!(recs[RECORD_TF_STATIC].contains_key("cam"));
        // JSON round-trips as a single top-level object.
        let parsed: serde_json::Value = serde_json::from_str(&st.to_json()).unwrap();
        assert!(parsed.get(RECORD_TF_STATIC).is_some());
    }
}
