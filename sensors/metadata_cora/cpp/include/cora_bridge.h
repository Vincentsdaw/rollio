// Flat C ABI for the metadata-cora device's standalone CDR decode shim.
//
// metadata-cora no longer touches DDS: the rollio-cora-bridge relays raw CDR
// bytes over iceoryx2, and this shim decodes one `sensor_msgs/CameraInfo` or
// one `tf2_msgs/TFMessage` frame at a time with NO DDS participant — just the
// generated `CameraInfoPubSubType::deserialize` /
// `TFMessagePubSubType::deserialize`.
//
// Each `cora_decode_*` deserializes the frame, then fires `cb` once
// (synchronously, before returning) with the decoded scalars / arrays. All
// pointers passed to `cb` are valid only for the duration of that call — the
// callback must copy out anything it needs to keep. The input `cdr` slice must
// contain the full CDR payload including the 4-byte encapsulation header,
// exactly as the bridge relays it.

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

// Mirrors `sensor_msgs/RegionOfInterest`. `do_rectify` is 0/1.
typedef struct {
    uint32_t x_offset;
    uint32_t y_offset;
    uint32_t height;
    uint32_t width;
    uint8_t  do_rectify;
} cora_roi_t;

// Fired once per successful CameraInfo decode. `ts_us` is the message header
// stamp in microseconds (0 when unset — caller falls back to the relay header
// ts). `n_d` is the runtime length of the distortion vector. `k`/`r`/`p` are
// fixed-length arrays (9/9/12 doubles respectively).
typedef void (*cora_camera_info_cb_t)(
    uint64_t ts_us,
    const char* frame_id,
    uint32_t height,
    uint32_t width,
    const char* distortion_model,
    const double* d, size_t n_d,
    const double* k,
    const double* r,
    const double* p,
    uint32_t binning_x,
    uint32_t binning_y,
    cora_roi_t roi,
    void* user);

// One transform inside a `tf2_msgs/TFMessage`. `frame_id` /
// `child_frame_id` alias the still-alive C++ message's std::strings — valid
// only for the duration of the callback.
typedef struct {
    const char* frame_id;
    const char* child_frame_id;
    double translation[3];
    double rotation[4];
    uint64_t stamp_us;
} cora_transform_t;

// Fired once per successful TFMessage decode. `ts_us` is the first transform's
// header stamp (µs since epoch) or 0 when unset; `transforms` is a contiguous
// array valid for the call duration.
typedef void (*cora_tf_message_cb_t)(
    uint64_t ts_us,
    const cora_transform_t* transforms,
    size_t n_transforms,
    void* user);

int32_t cora_decode_camera_info(const uint8_t* cdr, size_t len,
                                cora_camera_info_cb_t cb, void* user);

int32_t cora_decode_tf_message(const uint8_t* cdr, size_t len,
                               cora_tf_message_cb_t cb, void* user);

#ifdef __cplusplus
}  // extern "C"
#endif

#endif  // CORA_BRIDGE_H_
