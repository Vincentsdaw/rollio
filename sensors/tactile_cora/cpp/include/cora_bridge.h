// Flat C ABI for the tactile-cora device's standalone CDR decode shim.
//
// The tactile-cora device no longer touches DDS: the rollio-cora-bridge relays
// raw CDR bytes over iceoryx2, and this shim decodes one PointCloud2 frame at a
// time with NO DDS participant — just the generated
// `PointCloud2PubSubType::deserialize`.
//
// `cora_decode_point_cloud2` deserializes the frame, then fires `cb` once
// (synchronously, before returning) with the decoded scalars + field table +
// point data. All pointers passed to `cb` are valid only for the duration of
// that call — the callback must copy out anything it needs to keep. The input
// `cdr` slice must contain the full CDR payload including the 4-byte
// encapsulation header, exactly as the bridge relays it.

#ifndef CORA_BRIDGE_H_
#define CORA_BRIDGE_H_

#include <stddef.h>
#include <stdint.h>

#ifdef __cplusplus
extern "C" {
#endif

#define CORA_DECODE_OK               0
#define CORA_DECODE_ERR_NULL        -1
#define CORA_DECODE_ERR_DESERIALIZE -2
#define CORA_DECODE_ERR_EXCEPTION   -3

// Mirrors sensor_msgs::msg::PointField datatype codes: INT8=1, UINT8=2, INT16=3,
// UINT16=4, INT32=5, UINT32=6, FLOAT32=7, FLOAT64=8.
typedef struct {
    const char* name;
    uint32_t    offset;
    uint8_t     datatype;
    uint32_t    count;
} cora_point_field_t;

// Fired once per successful decode. `ts_us` is the message header stamp in
// microseconds (0 when unset — caller falls back to the relay header ts).
typedef void (*cora_pointcloud_cb_t)(
    uint64_t ts_us,
    uint32_t width, uint32_t height,
    uint32_t point_step, uint32_t row_step,
    const cora_point_field_t* fields, size_t n_fields,
    const uint8_t* data, size_t len,
    uint8_t is_bigendian, uint8_t is_dense,
    void* user);

int32_t cora_decode_point_cloud2(const uint8_t* cdr, size_t len,
                                 cora_pointcloud_cb_t cb, void* user);

#ifdef __cplusplus
}  // extern "C"
#endif

#endif  // CORA_BRIDGE_H_
