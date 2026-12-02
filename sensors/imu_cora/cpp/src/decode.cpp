// Standalone Imu CDR decode — no DDS participant, no cora SDK runtime.
//
// `cora_decode_imu` aliases the caller's bytes into a SerializedPayload_t and
// runs the generated `ImuPubSubType::deserialize`. The bytes include the CDR
// encapsulation header, which deserialize reads to pick endianness.

#include "cora_bridge.h"

#include <sensor_msgs/msg/Imu.h>
#include <sensor_msgs/msg/ImuPubSubTypes.h>

#include <fastdds/rtps/common/SerializedPayload.h>

extern "C" int32_t cora_decode_imu(const uint8_t* cdr, size_t len, cora_imu_sample_t* out) {
    if (!cdr || !out) return CORA_DECODE_ERR_NULL;

    // SerializedPayload_t::~SerializedPayload_t frees `data` whenever it is
    // non-null, regardless of max_size. We alias the caller's buffer (no copy),
    // so we MUST detach (`data = nullptr`) before the payload goes out of
    // scope — on the success path AND the exception path — or it would free a
    // buffer it does not own. Hence the inner try with detach immediately after.
    eprosima::fastrtps::rtps::SerializedPayload_t payload;
    payload.data = const_cast<uint8_t*>(cdr);
    payload.length = static_cast<uint32_t>(len);
    payload.max_size = static_cast<uint32_t>(len);

    sensor_msgs::msg::ImuPubSubType pst;
    sensor_msgs::msg::Imu msg;
    bool ok = false;
    try {
        ok = pst.deserialize(&payload, &msg);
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

    const auto& st = msg.header().stamp();
    out->ts_us = (st.sec() != 0 || st.nanosec() != 0)
                     ? static_cast<uint64_t>(st.sec()) * 1'000'000ULL +
                           static_cast<uint64_t>(st.nanosec()) / 1'000ULL
                     : 0;
    out->accel[0] = msg.linear_acceleration().x();
    out->accel[1] = msg.linear_acceleration().y();
    out->accel[2] = msg.linear_acceleration().z();
    out->gyro[0] = msg.angular_velocity().x();
    out->gyro[1] = msg.angular_velocity().y();
    out->gyro[2] = msg.angular_velocity().z();
    out->orientation[0] = msg.orientation().x();
    out->orientation[1] = msg.orientation().y();
    out->orientation[2] = msg.orientation().z();
    out->orientation[3] = msg.orientation().w();
    return CORA_DECODE_OK;
}
