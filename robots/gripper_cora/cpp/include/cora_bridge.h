// Flat C ABI for the gripper-cora device's standalone CDR decode shim.
//
// The gripper-cora device no longer touches DDS: the rollio-cora-bridge relays
// raw CDR bytes over iceoryx2, and this shim decodes one JointState frame at a
// time with NO DDS participant — just the generated
// `JointStatePubSubType::deserialize`.
//
// `cora_decode_joint_state` deserializes the frame, then fires `cb` once
// (synchronously, before returning) with the decoded name / position / velocity
// / effort arrays. All pointers passed to `cb` are valid only for the duration
// of that call — the callback must copy out anything it needs. The input `cdr`
// slice must contain the full CDR payload including the 4-byte encapsulation
// header, exactly as the bridge relays it.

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

// Fired once per successful decode. `ts_us` is the message header stamp in
// microseconds (0 when unset — caller falls back to the relay header ts).
typedef void (*cora_joint_state_cb_t)(
    uint64_t ts_us,
    const char* const* names, size_t n_names,
    const double* positions, size_t n_positions,
    const double* velocities, size_t n_velocities,
    const double* efforts, size_t n_efforts,
    void* user);

int32_t cora_decode_joint_state(const uint8_t* cdr, size_t len,
                                cora_joint_state_cb_t cb, void* user);

#ifdef __cplusplus
}  // extern "C"
#endif

#endif  // CORA_BRIDGE_H_
