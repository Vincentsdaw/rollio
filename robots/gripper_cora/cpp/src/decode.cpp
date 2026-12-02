// Standalone JointState CDR decode — no DDS participant, no cora SDK runtime.
//
// `cora_decode_joint_state` aliases the caller's bytes into a SerializedPayload_t
// and runs the generated `JointStatePubSubType::deserialize`, then hands the
// decoded arrays to `cb`. The bytes include the CDR encapsulation header, which
// deserialize reads to pick endianness.

#include "cora_bridge.h"

#include <cstdint>
#include <vector>

#include <sensor_msgs/msg/JointState.h>
#include <sensor_msgs/msg/JointStatePubSubTypes.h>

#include <fastdds/rtps/common/SerializedPayload.h>

extern "C" int32_t cora_decode_joint_state(const uint8_t* cdr, size_t len,
                                           cora_joint_state_cb_t cb, void* user) {
    if (!cdr || !cb) return CORA_DECODE_ERR_NULL;

    // SerializedPayload_t::~SerializedPayload_t frees `data` whenever non-null,
    // regardless of max_size. We alias the caller's buffer (no copy), so we MUST
    // detach (`data = nullptr`) before it goes out of scope — on success AND on
    // the exception path — or it would free a buffer it does not own.
    eprosima::fastrtps::rtps::SerializedPayload_t payload;
    payload.data = const_cast<uint8_t*>(cdr);
    payload.length = static_cast<uint32_t>(len);
    payload.max_size = static_cast<uint32_t>(len);

    sensor_msgs::msg::JointStatePubSubType pst;
    sensor_msgs::msg::JointState m;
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
        const auto& st = m.header().stamp();
        uint64_t ts_us = (st.sec() != 0 || st.nanosec() != 0)
                             ? static_cast<uint64_t>(st.sec()) * 1'000'000ULL +
                                   static_cast<uint64_t>(st.nanosec()) / 1'000ULL
                             : 0;

        const auto& names_vec = m.name();
        std::vector<const char*> name_ptrs;
        name_ptrs.reserve(names_vec.size());
        for (const auto& s : names_vec) name_ptrs.push_back(s.c_str());

        const auto& positions = m.position();
        const auto& velocities = m.velocity();
        const auto& efforts = m.effort();

        cb(ts_us, name_ptrs.data(), name_ptrs.size(), positions.data(), positions.size(),
           velocities.data(), velocities.size(), efforts.data(), efforts.size(), user);
        return CORA_DECODE_OK;
    } catch (...) {
        return CORA_DECODE_ERR_EXCEPTION;
    }
}
