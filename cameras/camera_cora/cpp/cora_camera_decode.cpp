#include "cora_camera_decode.h"

#include "cora_types.hpp"

using rollio::coracam::CoraRawImage;
using rollio::coracam::FoxgloveCompressedVideo;
using rollio::coracam::parse_cora_raw_image;
using rollio::coracam::parse_foxglove_compressed_video;

extern "C" int cora_decode_image(const uint8_t* cdr, size_t len, cora_image_cb cb, void* user) {
    if (cdr == nullptr || cb == nullptr) {
        return CORA_DECODE_ERR_NULL;
    }
    try {
        CoraRawImage img;
        if (!parse_cora_raw_image(cdr, len, img)) {
            return CORA_DECODE_ERR_DESERIALIZE;
        }
        cb(img.header.stamp.to_us(), img.header.frame_id.c_str(), img.height, img.width,
           img.encoding.c_str(), img.is_bigendian, img.step, img.data.data(), img.data.size(),
           user);
        return CORA_DECODE_OK;
    } catch (...) {
        return CORA_DECODE_ERR_EXCEPTION;
    }
}

extern "C" int cora_decode_compressed_video(const uint8_t* cdr, size_t len,
                                            cora_compressed_video_cb cb, void* user) {
    if (cdr == nullptr || cb == nullptr) {
        return CORA_DECODE_ERR_NULL;
    }
    try {
        FoxgloveCompressedVideo pkt;
        if (!parse_foxglove_compressed_video(cdr, len, pkt)) {
            return CORA_DECODE_ERR_DESERIALIZE;
        }
        cb(pkt.timestamp.to_us(), pkt.frame_id.c_str(), pkt.format.c_str(), pkt.data.data(),
           pkt.data.size(), user);
        return CORA_DECODE_OK;
    } catch (...) {
        return CORA_DECODE_ERR_EXCEPTION;
    }
}
