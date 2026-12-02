#ifndef CORA_BRIDGE_H_
#define CORA_BRIDGE_H_
#include <stddef.h>
#include <stdint.h>
#ifdef __cplusplus
extern "C" {
#endif

#define CORA_BRIDGE_OK                 0
#define CORA_BRIDGE_ERR_NULL          -1
#define CORA_BRIDGE_ERR_DDS_INIT      -2
#define CORA_BRIDGE_ERR_TYPE_NOT_FOUND -3
#define CORA_BRIDGE_ERR_READER        -4
#define CORA_BRIDGE_ERR_IDR_NO_SERVER -5
#define CORA_BRIDGE_ERR_IDR_FAILED    -6
#define CORA_BRIDGE_ERR_WRITER        -7

typedef struct cora_bridge_ctx cora_bridge_ctx_t;

// (topic, dds_type, reliable[1/0]) discovery snapshot entry.
typedef void (*cora_topic_cb_t)(const char* topic, const char* type, uint8_t reliable, void* user);
// One received raw-CDR sample. Pointers valid only for the call.
typedef void (*cora_raw_sample_cb_t)(const char* ros_topic, uint64_t ts_us,
                                     const uint8_t* data, size_t len, void* user);

cora_bridge_ctx_t* cora_bridge_create(int32_t domain_id, const char* participant_name);
void cora_bridge_destroy(cora_bridge_ctx_t*);

// Emit the current discovery snapshot via cb. Returns count or negative error.
int32_t cora_bridge_list_topics(cora_bridge_ctx_t*, cora_topic_cb_t cb, void* user);

// Reference-counted relay. First subscribe to a topic creates a RawCdr reader
// bound to the discovered wire type (waits up to discover_ms for discovery) and
// delivers samples to sample_cb; subsequent subscribes just bump the refcount.
// sample_cb/user from the FIRST subscribe are used for the topic's lifetime.
int32_t cora_bridge_relay_subscribe(cora_bridge_ctx_t*, const char* ros_topic,
                                    uint32_t discover_ms, cora_raw_sample_cb_t sample_cb, void* user);
// Decrement refcount; on zero, delete the reader. Returns CORA_BRIDGE_OK.
int32_t cora_bridge_relay_unsubscribe(cora_bridge_ctx_t*, const char* ros_topic);

// Forward an IDR-keyframe request to the cora `camera/idr/request` RPC
// (DeviceControlRequest{action:"set", value:"idr_request"}). `target` selects
// the camera ("" = all). Lazily creates + reuses an RPCClient on the bridge
// participant. Returns CORA_BRIDGE_OK on success, CORA_BRIDGE_ERR_IDR_NO_SERVER
// if no RPC server matched within timeout_ms, CORA_BRIDGE_ERR_IDR_FAILED if the
// RPC returned failure / timed out.
int32_t cora_bridge_request_idr(cora_bridge_ctx_t*, const char* target, uint32_t timeout_ms);

// Publish the current episode-collection state to the Cora DDS topic
// `rt/web_recorder/states` (std_msgs/String). `state` is one of "idle",
// "recording", "pending". The DataWriter is created lazily on the first call
// (RELIABLE + TRANSIENT_LOCAL + KEEP_LAST(1), so a late-joining Cora subscriber
// still latches the current value). Returns CORA_BRIDGE_OK on success,
// CORA_BRIDGE_ERR_NULL on a null argument, CORA_BRIDGE_ERR_DDS_INIT if the
// participant/publisher is unavailable, or CORA_BRIDGE_ERR_WRITER if the
// writer could not be created / the write failed.
int32_t cora_bridge_publish_recorder_state(cora_bridge_ctx_t*, const char* state);

#ifdef __cplusplus
}
#endif
#endif  // CORA_BRIDGE_H_
