// Flat C ABI for the imu-cora device's standalone CDR decode shim.
//
// The imu-cora device no longer touches DDS: the rollio-cora-bridge relays raw
// CDR bytes over iceoryx2, and this shim decodes one Imu frame at a time with
// NO DDS participant — just the generated `ImuPubSubType::deserialize`.
//
// `cora_decode_imu` is pure: it borrows the input bytes, fills `out`, and
// returns. The input slice (`cdr`) must contain the full CDR payload including
// the 4-byte encapsulation header (e.g. `00 01 00 00` for CDR_LE), exactly as
// the bridge relays it.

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

// One decoded Imu sample. `ts_us` is the message header stamp in microseconds
// since the epoch, or 0 when the publisher left the stamp unset (the caller
// then falls back to the relay header timestamp).
typedef struct {
    uint64_t ts_us;
    double accel[3];        // linear_acceleration x,y,z
    double gyro[3];         // angular_velocity x,y,z
    double orientation[4];  // quaternion x,y,z,w
} cora_imu_sample_t;

int32_t cora_decode_imu(const uint8_t* cdr, size_t len, cora_imu_sample_t* out);

#ifdef __cplusplus
}  // extern "C"
#endif

#endif  // CORA_BRIDGE_H_
