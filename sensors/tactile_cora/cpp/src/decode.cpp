// Standalone PointCloud2 CDR decode — no DDS participant, no cora SDK runtime.
//
// `cora_decode_point_cloud2` aliases the caller's bytes into a
// SerializedPayload_t and runs the generated `PointCloud2PubSubType::deserialize`,
// then hands the decoded fields to `cb`. The bytes include the CDR encapsulation
// header, which deserialize reads to pick endianness.

#include "cora_bridge.h"

#include <cstdint>
#include <vector>

#include <sensor_msgs/msg/PointCloud2.h>
#include <sensor_msgs/msg/PointCloud2PubSubTypes.h>

#include <fastdds/rtps/common/SerializedPayload.h>

extern "C" int32_t cora_decode_point_cloud2(const uint8_t* cdr, size_t len,
                                            cora_pointcloud_cb_t cb, void* user) {
    if (!cdr || !cb) return CORA_DECODE_ERR_NULL;

    // SerializedPayload_t::~SerializedPayload_t frees `data` whenever non-null,
    // regardless of max_size. We alias the caller's buffer (no copy), so we MUST
    // detach (`data = nullptr`) before it goes out of scope — on success AND on
    // the exception path — or it would free a buffer it does not own.
    eprosima::fastrtps::rtps::SerializedPayload_t payload;
    payload.data = const_cast<uint8_t*>(cdr);
    payload.length = static_cast<uint32_t>(len);
    payload.max_size = static_cast<uint32_t>(len);

    sensor_msgs::msg::PointCloud2PubSubType pst;
    sensor_msgs::msg::PointCloud2 m;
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

        const auto& fields_vec = m.fields();
        std::vector<cora_point_field_t> c_fields;
        c_fields.reserve(fields_vec.size());
        for (const auto& f : fields_vec) {
            cora_point_field_t cf{};
            cf.name = f.name().c_str();  // valid while `m` is alive (i.e. during cb)
            cf.offset = f.offset();
            cf.datatype = f.datatype();
            cf.count = f.count();
            c_fields.push_back(cf);
        }

        const auto& bytes = m.data();
        cb(ts_us, m.width(), m.height(), m.point_step(), m.row_step(), c_fields.data(),
           c_fields.size(), bytes.data(), bytes.size(), m.is_bigendian() ? 1 : 0,
           m.is_dense() ? 1 : 0, user);
        return CORA_DECODE_OK;
    } catch (...) {
        return CORA_DECODE_ERR_EXCEPTION;
    }
}
