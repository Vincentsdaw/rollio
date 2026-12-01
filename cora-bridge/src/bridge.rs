// Public Bridge API surface kept intentionally even though `main.rs` does not
// use it yet — Task 4 (`run`) wires it in. Silence the dead_code warning.
#![allow(dead_code)]

//! Safe Rust wrapper around the cora-bridge C++ shim (`cpp/src/bridge.cpp`).
//!
//! Exposes a single [`Bridge`] that owns one cora SDK DDS participant:
//!
//! * [`Bridge::new`] — create the participant on a domain.
//! * [`Bridge::list_topics`] — snapshot the current discovery state as
//!   [`DiscoveredTopicDto`]s (ROS topic + leaf type + reliability).
//! * [`Bridge::relay_subscribe`] — start (or refcount-bump) a raw-CDR relay
//!   for a ROS topic, delivering each sample to a Rust closure.
//! * [`Bridge::relay_unsubscribe`] — refcount-decrement; tears the reader down
//!   on the last unsubscribe.
//!
//! Dropping the bridge destroys the participant (C side tears down readers
//! first) and then frees any remaining callback boxes.
//!
//! This mirrors the conventions of `sensors/imu_cora/src/cora.rs`: a
//! `thiserror` error enum, `*mut c_void`-boxed closures bridged through
//! `extern "C"` trampolines, and `unsafe impl Send/Sync` justified by the C
//! side serialising all mutable state behind its internal mutex.

use std::collections::HashMap;
use std::ffi::{c_void, CStr, CString};
use std::os::raw::c_char;
use std::sync::Arc;

use parking_lot::Mutex;
use rollio_bus::cora_discovery::{
    dds_leaf_type, dds_topic_to_ros, is_external_topic, DiscoveredTopicDto,
};
use thiserror::Error;

use crate::ffi;

#[derive(Debug, Error)]
pub enum BridgeError {
    #[error("invalid C string (interior NUL)")]
    InvalidCString(#[from] std::ffi::NulError),
    #[error("cora_bridge_create returned null — DDS participant init failed")]
    CreateFailed,
    #[error("null pointer passed to FFI")]
    NullPointer,
    #[error("DDS init failed (participant/subscriber unavailable)")]
    DdsInit,
    #[error("topic '{0}' not discovered within the wait window")]
    TypeNotFound(String),
    #[error("DDS reader creation failed for topic '{0}'")]
    Reader(String),
    #[error("DDS writer creation/write failed for topic '{0}'")]
    Writer(String),
    #[error("internal C++ shim error (code {0})")]
    Internal(i32),
}

pub type Result<T> = std::result::Result<T, BridgeError>;

/// Sample callback delivered for every received raw-CDR sample on a relay
/// topic: `(ros_topic, ts_us, cdr_bytes)`. The byte slice is only valid for
/// the duration of the call.
pub type SampleCb = Arc<dyn Fn(&str, u64, &[u8]) + Send + Sync>;

/// Heap-stable home for a boxed sample callback. We hand the C side a raw
/// pointer to this box as its `user` argument; the box must outlive the C
/// reader. We also keep our own `count` so the Rust box is dropped 1:1 with
/// the C side's refcount (subscribe bumps, unsubscribe drops at zero).
struct SampleCbBox {
    cb: SampleCb,
    /// Per-key subscribe count, mirroring the C shim's refcount so we free the
    /// box exactly when the C side deletes the reader.
    count: usize,
}

pub struct Bridge {
    ctx: *mut ffi::cora_bridge_ctx_t,
    /// Keyed by ROS topic. The stored `Box` is kept alive for the topic's
    /// relay lifetime; its raw pointer is what the C side holds as `user`.
    callbacks: Mutex<HashMap<String, Box<SampleCbBox>>>,
}

// SAFETY: the C shim serialises all participant/relay mutation behind its own
// internal mutex, and the boxed closures are `Send + Sync`. The `callbacks`
// map is guarded by a `parking_lot::Mutex`. Raw pointers handed to C are only
// dereferenced from the SDK callback thread while the box is alive (we free a
// box only after the matching C-side teardown / destroy).
unsafe impl Send for Bridge {}
unsafe impl Sync for Bridge {}

impl Bridge {
    /// Create the cora SDK DDS participant on `domain_id`.
    pub fn new(domain_id: i32, participant_name: &str) -> Result<Self> {
        let name = CString::new(participant_name)?;
        let ctx = unsafe { ffi::cora_bridge_create(domain_id, name.as_ptr()) };
        if ctx.is_null() {
            return Err(BridgeError::CreateFailed);
        }
        Ok(Self {
            ctx,
            callbacks: Mutex::new(HashMap::new()),
        })
    }

    /// Snapshot the current discovery state. Topics are normalised to their
    /// ROS form (`rt/...` → `/...`) and types reduced to their leaf
    /// (`sensor_msgs::msg::dds_::Imu_` → `Imu`), matching the
    /// [`DiscoveredTopicDto`] contract. Internal/builtin topics that lack a
    /// ROS namespace are filtered out. Returns an empty vec on negative
    /// return from the C side.
    pub fn list_topics(&self) -> Vec<DiscoveredTopicDto> {
        let mut out: Vec<DiscoveredTopicDto> = Vec::new();
        let user = &mut out as *mut Vec<DiscoveredTopicDto> as *mut c_void;
        let rc = unsafe { ffi::cora_bridge_list_topics(self.ctx, Some(topic_trampoline), user) };
        if rc < 0 {
            return Vec::new();
        }
        out
    }

    /// Start (or refcount-bump) a raw-CDR relay for `ros_topic`.
    ///
    /// On the first subscribe for a topic the C side waits up to `discover_ms`
    /// for the topic to be discovered, then creates a reader bound to the
    /// discovered wire type and delivers samples to `cb`. Subsequent
    /// subscribes for the same topic simply bump the C-side refcount; the C
    /// side keeps the FIRST callback for the topic's lifetime, so we must NOT
    /// replace the stored box — we only increment our own mirror count.
    pub fn relay_subscribe(&self, ros_topic: &str, discover_ms: u32, cb: SampleCb) -> Result<()> {
        let c_topic = CString::new(ros_topic)?;
        let mut map = self.callbacks.lock();

        // Already relaying this topic: the C side ignores the new cb and just
        // bumps its refcount. Mirror that — bump our count, keep the original
        // box (do NOT store a second box, which would leak/confuse ownership).
        if let Some(existing) = map.get_mut(ros_topic) {
            let rc = unsafe {
                // cb intentionally unused by the C side on a refcount bump.
                ffi::cora_bridge_relay_subscribe(
                    self.ctx,
                    c_topic.as_ptr(),
                    discover_ms,
                    Some(sample_trampoline),
                    Box::as_ref(existing) as *const SampleCbBox as *mut c_void,
                )
            };
            if rc != ffi::CORA_BRIDGE_OK as i32 {
                return Err(error_from_code(rc, ros_topic));
            }
            existing.count += 1;
            return Ok(());
        }

        // First subscribe: box the callback, hand its pointer to C. Keep the
        // box parked in the map for the topic's relay lifetime.
        let boxed = Box::new(SampleCbBox { cb, count: 1 });
        let user = Box::as_ref(&boxed) as *const SampleCbBox as *mut c_void;
        let rc = unsafe {
            ffi::cora_bridge_relay_subscribe(
                self.ctx,
                c_topic.as_ptr(),
                discover_ms,
                Some(sample_trampoline),
                user,
            )
        };
        if rc != ffi::CORA_BRIDGE_OK as i32 {
            // C side did not retain the box; dropping it here is safe.
            drop(boxed);
            return Err(error_from_code(rc, ros_topic));
        }
        map.insert(ros_topic.to_string(), boxed);
        Ok(())
    }

    /// Refcount-decrement the relay for `ros_topic`. On the last unsubscribe
    /// the C side deletes the reader; we then drop the stored callback box.
    /// Unknown topics are a no-op (matches the C side's idempotent behaviour).
    pub fn relay_unsubscribe(&self, ros_topic: &str) -> Result<()> {
        let c_topic = CString::new(ros_topic)?;
        let mut map = self.callbacks.lock();
        let rc = unsafe { ffi::cora_bridge_relay_unsubscribe(self.ctx, c_topic.as_ptr()) };
        if rc != ffi::CORA_BRIDGE_OK as i32 {
            return Err(error_from_code(rc, ros_topic));
        }
        // Mirror the C-side refcount: only free our box when it reaches zero,
        // i.e. when the C side has actually torn the reader down.
        if let Some(entry) = map.get_mut(ros_topic) {
            entry.count = entry.count.saturating_sub(1);
            if entry.count == 0 {
                map.remove(ros_topic);
            }
        }
        Ok(())
    }

    /// Forward an IDR-keyframe request to the cora `camera/idr/request` RPC.
    /// `target` selects the camera (`""` = all). Returns the shim status code
    /// (0 = the cora RPC returned success).
    pub fn request_idr(&self, target: &str, timeout_ms: u32) -> i32 {
        let c_target = match CString::new(target) {
            Ok(s) => s,
            Err(_) => return ffi::CORA_BRIDGE_ERR_NULL,
        };
        unsafe { ffi::cora_bridge_request_idr(self.ctx, c_target.as_ptr(), timeout_ms) }
    }

    /// Publish the current episode-collection state (`"idle"` / `"recording"` /
    /// `"pending"`) to the Cora DDS topic `rt/web_recorder/states`. The
    /// DataWriter is created lazily on the C side on the first call. Errors are
    /// non-fatal to the caller: the bridge logs and keeps running.
    pub fn publish_recorder_state(&self, state: &str) -> Result<()> {
        let c_state = CString::new(state)?;
        let rc = unsafe { ffi::cora_bridge_publish_recorder_state(self.ctx, c_state.as_ptr()) };
        if rc != ffi::CORA_BRIDGE_OK as i32 {
            return Err(error_from_code(rc, "rt/web_recorder/states"));
        }
        Ok(())
    }
}

impl Drop for Bridge {
    fn drop(&mut self) {
        if !self.ctx.is_null() {
            // The C side tears down all readers/listeners before returning, so
            // no SDK callback can fire into our boxes after this point.
            unsafe { ffi::cora_bridge_destroy(self.ctx) };
            self.ctx = std::ptr::null_mut();
        }
        // Drop any remaining callback boxes (their readers are gone).
        self.callbacks.lock().clear();
    }
}

/// Map a non-OK C return code to a [`BridgeError`], attaching the topic for
/// the error variants that benefit from it.
fn error_from_code(code: i32, topic: &str) -> BridgeError {
    match code {
        ffi::CORA_BRIDGE_ERR_NULL => BridgeError::NullPointer,
        ffi::CORA_BRIDGE_ERR_DDS_INIT => BridgeError::DdsInit,
        ffi::CORA_BRIDGE_ERR_TYPE_NOT_FOUND => BridgeError::TypeNotFound(topic.to_string()),
        ffi::CORA_BRIDGE_ERR_READER => BridgeError::Reader(topic.to_string()),
        ffi::CORA_BRIDGE_ERR_WRITER => BridgeError::Writer(topic.to_string()),
        other => BridgeError::Internal(other),
    }
}

/// Build a [`DiscoveredTopicDto`] from the raw wire `(dds_topic, dds_type,
/// reliable)` the C discovery callback delivers. Returns `None` for internal
/// builtin topics that should not be surfaced. Pure logic — unit-tested below.
fn dto_from_wire(dds_topic: &str, dds_type: &str, reliable: u8) -> Option<DiscoveredTopicDto> {
    if !is_external_topic(dds_topic) {
        return None;
    }
    Some(DiscoveredTopicDto {
        topic: dds_topic_to_ros(dds_topic),
        dds_type: dds_leaf_type(dds_type).to_string(),
        reliable: reliable != 0,
    })
}

/// C discovery callback: push each normalised entry into the `Vec` behind
/// `user`. Guards against null pointers.
unsafe extern "C" fn topic_trampoline(
    topic: *const c_char,
    ty: *const c_char,
    reliable: u8,
    user: *mut c_void,
) {
    if topic.is_null() || ty.is_null() || user.is_null() {
        return;
    }
    let topic = CStr::from_ptr(topic).to_string_lossy();
    let ty = CStr::from_ptr(ty).to_string_lossy();
    if let Some(dto) = dto_from_wire(&topic, &ty, reliable) {
        // Absorb any panic so it never unwinds across the C ABI boundary (UB).
        let _ = std::panic::catch_unwind(std::panic::AssertUnwindSafe(|| {
            let vec = &mut *(user as *mut Vec<DiscoveredTopicDto>);
            vec.push(dto);
        }));
    }
}

/// C sample callback: recover the boxed closure from `user` and dispatch the
/// raw-CDR sample. Guards against null pointers.
unsafe extern "C" fn sample_trampoline(
    ros_topic: *const c_char,
    ts_us: u64,
    data: *const u8,
    len: usize,
    user: *mut c_void,
) {
    if ros_topic.is_null() || user.is_null() {
        return;
    }
    let topic = CStr::from_ptr(ros_topic).to_string_lossy();
    let bytes: &[u8] = if data.is_null() || len == 0 {
        &[]
    } else {
        std::slice::from_raw_parts(data, len)
    };
    let cb_box = &*(user as *const SampleCbBox);
    // The relay closure does fallible iceoryx2 work and may panic; absorb it so
    // the unwind never crosses into C++ (Fast-DDS reader thread) — that's UB.
    let _ = std::panic::catch_unwind(std::panic::AssertUnwindSafe(|| {
        (cb_box.cb)(&topic, ts_us, bytes);
    }));
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn dto_from_wire_normalises_topic_and_type() {
        let dto = dto_from_wire("rt/robot/imu/head/data", "sensor_msgs::msg::dds_::Imu_", 1)
            .expect("external topic");
        assert_eq!(dto.topic, "/robot/imu/head/data");
        assert_eq!(dto.dds_type, "Imu");
        assert!(dto.reliable);
    }

    #[test]
    fn dto_from_wire_maps_reliability() {
        let dto = dto_from_wire("/button", "std_msgs::msg::dds_::Bool_", 0).unwrap();
        assert_eq!(dto.dds_type, "Bool");
        assert!(!dto.reliable);
    }

    #[test]
    fn dto_from_wire_filters_builtin_topics() {
        assert!(dto_from_wire("DCPSParticipant", "whatever", 1).is_none());
        assert!(dto_from_wire("", "whatever", 1).is_none());
    }
}
