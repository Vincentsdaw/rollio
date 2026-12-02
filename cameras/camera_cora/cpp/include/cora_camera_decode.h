#ifndef CORA_CAMERA_DECODE_H
#define CORA_CAMERA_DECODE_H
#include <stddef.h>
#include <stdint.h>
#ifdef __cplusplus
extern "C" {
#endif

#define CORA_DECODE_OK 0
#define CORA_DECODE_ERR_NULL 1
#define CORA_DECODE_ERR_DESERIALIZE 2
#define CORA_DECODE_ERR_EXCEPTION 3

typedef void (*cora_image_cb)(uint64_t ts_us, const char* frame_id, uint32_t height,
                              uint32_t width, const char* encoding, uint8_t is_bigendian,
                              uint32_t step, const uint8_t* data, size_t data_len, void* user);

typedef void (*cora_compressed_video_cb)(uint64_t ts_us, const char* frame_id, const char* format,
                                         const uint8_t* data, size_t data_len, void* user);

int cora_decode_image(const uint8_t* cdr, size_t len, cora_image_cb cb, void* user);
int cora_decode_compressed_video(const uint8_t* cdr, size_t len, cora_compressed_video_cb cb,
                                 void* user);

#ifdef __cplusplus
}
#endif
#endif
