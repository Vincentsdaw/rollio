// Standalone CameraInfo / TFMessage CDR decode — no DDS participant, no cora
// SDK runtime.
//
// Each function aliases the caller's bytes into a SerializedPayload_t and runs
// the generated `*PubSubType::deserialize`, then hands the decoded fields to
// `cb` exactly once. The bytes include the CDR encapsulation header, which
// deserialize reads to pick endianness.

#include "cora_bridge.h"

#include <cstdint>
#include <tuple>
#include <type_traits>
#include <vector>

#include <sensor_msgs/msg/CameraInfo.h>
#include <sensor_msgs/msg/CameraInfoPubSubTypes.h>
#include <tf2_msgs/msg/TFMessage.h>
#include <tf2_msgs/msg/TFMessagePubSubTypes.h>

#include <fastdds/rtps/common/SerializedPayload.h>

namespace {

inline uint64_t pick_ts_us(int32_t sec, uint32_t nanosec) {
    // ROS time `sec` is signed int32: a negative value would wrap to a huge
    // uint64 under the unsigned multiply below and quietly poison every
    // downstream timestamp. Treat any negative epoch as "no stamp".
    if (sec < 0) {
        return 0;
    }
    if (sec != 0 || nanosec != 0) {
        return static_cast<uint64_t>(sec) * 1'000'000ULL +
               static_cast<uint64_t>(nanosec) / 1'000ULL;
    }
    return 0;
}

}  // namespace

extern "C" int32_t cora_decode_camera_info(const uint8_t* cdr, size_t len,
                                           cora_camera_info_cb_t cb, void* user) {
    if (!cdr || !cb) return CORA_DECODE_ERR_NULL;

    // SerializedPayload_t::~SerializedPayload_t frees `data` whenever non-null,
    // regardless of max_size. We alias the caller's buffer (no copy), so we
    // MUST detach (`data = nullptr`) before it goes out of scope — on success
    // AND on the exception path — or it would free a buffer it does not own.
    eprosima::fastrtps::rtps::SerializedPayload_t payload;
    payload.data = const_cast<uint8_t*>(cdr);
    payload.length = static_cast<uint32_t>(len);
    payload.max_size = static_cast<uint32_t>(len);

    sensor_msgs::msg::CameraInfoPubSubType pst;
    sensor_msgs::msg::CameraInfo m;
    bool ok = false;
    try {
        ok = pst.deserialize(&payload, &m);
    } catch (...) {
        payload.data = nullptr;
        payload.length = 0;
        payload.max_size = 0;
        return CORA_DECODE_ERR_EXCEPTION;
    }
    payload.data = nullptr;
    payload.length = 0;
    payload.max_size = 0;
    if (!ok) return CORA_DECODE_ERR_DESERIALIZE;

    try {
        const uint64_t ts_us = pick_ts_us(m.header().stamp().sec(),
                                          m.header().stamp().nanosec());
        const auto& roi = m.roi();
        cora_roi_t c_roi{};
        c_roi.x_offset = roi.x_offset();
        c_roi.y_offset = roi.y_offset();
        c_roi.height = roi.height();
        c_roi.width = roi.width();
        c_roi.do_rectify = roi.do_rectify() ? 1 : 0;

        // CameraInfo k/r are fixed double[9], p is fixed double[12] by the
        // sensor_msgs IDL. The Rust side reads exactly that many doubles out
        // of the bare pointers below, so pin the contract at compile time:
        // if the generated bindings ever change shape, fail the build here
        // rather than silently truncate or over-read.
        static_assert(
            std::tuple_size<std::decay_t<decltype(m.k())>>::value == 9,
            "CameraInfo k must be 9 doubles (fixed by sensor_msgs IDL)");
        static_assert(
            std::tuple_size<std::decay_t<decltype(m.r())>>::value == 9,
            "CameraInfo r must be 9 doubles (fixed by sensor_msgs IDL)");
        static_assert(
            std::tuple_size<std::decay_t<decltype(m.p())>>::value == 12,
            "CameraInfo p must be 12 doubles (fixed by sensor_msgs IDL)");

        cb(ts_us,
           m.header().frame_id().c_str(),
           m.height(), m.width(),
           m.distortion_model().c_str(),
           m.d().data(), m.d().size(),
           m.k().data(),
           m.r().data(),
           m.p().data(),
           m.binning_x(), m.binning_y(),
           c_roi,
           user);
        return CORA_DECODE_OK;
    } catch (...) {
        return CORA_DECODE_ERR_EXCEPTION;
    }
}

extern "C" int32_t cora_decode_tf_message(const uint8_t* cdr, size_t len,
                                          cora_tf_message_cb_t cb, void* user) {
    if (!cdr || !cb) return CORA_DECODE_ERR_NULL;

    eprosima::fastrtps::rtps::SerializedPayload_t payload;
    payload.data = const_cast<uint8_t*>(cdr);
    payload.length = static_cast<uint32_t>(len);
    payload.max_size = static_cast<uint32_t>(len);

    tf2_msgs::msg::TFMessagePubSubType pst;
    tf2_msgs::msg::TFMessage m;
    bool ok = false;
    try {
        ok = pst.deserialize(&payload, &m);
    } catch (...) {
        payload.data = nullptr;
        payload.length = 0;
        payload.max_size = 0;
        return CORA_DECODE_ERR_EXCEPTION;
    }
    payload.data = nullptr;
    payload.length = 0;
    payload.max_size = 0;
    if (!ok) return CORA_DECODE_ERR_DESERIALIZE;

    try {
        const auto& tfs = m.transforms();
        // Flatten into a contiguous C array. The const char* members alias
        // `m`'s std::strings — safe because the callback runs synchronously
        // before `m` is destroyed.
        std::vector<cora_transform_t> out;
        out.reserve(tfs.size());
        uint64_t ts_us = 0;
        for (const auto& ts : tfs) {
            const auto& tr = ts.transform();
            cora_transform_t c{};
            c.frame_id = ts.header().frame_id().c_str();
            c.child_frame_id = ts.child_frame_id().c_str();
            c.translation[0] = tr.translation().x();
            c.translation[1] = tr.translation().y();
            c.translation[2] = tr.translation().z();
            c.rotation[0] = tr.rotation().x();
            c.rotation[1] = tr.rotation().y();
            c.rotation[2] = tr.rotation().z();
            c.rotation[3] = tr.rotation().w();
            c.stamp_us = pick_ts_us(ts.header().stamp().sec(),
                                    ts.header().stamp().nanosec());
            out.push_back(c);
            if (ts_us == 0) {
                ts_us = c.stamp_us;
            }
        }
        cb(ts_us, out.data(), out.size(), user);
        return CORA_DECODE_OK;
    } catch (...) {
        return CORA_DECODE_ERR_EXCEPTION;
    }
}
