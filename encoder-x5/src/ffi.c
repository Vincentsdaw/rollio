/*
 * C shim around the Horizon X5 libmultimedia encoder and MJPEG decoder.
 *
 * Rust only sees opaque session handles and borrowed NV12 planes. Codec
 * buffers stay owned by libmultimedia and every dequeued output frame is
 * explicitly returned after the encoder has consumed it.
 */

#include <stdint.h>
#include <stdlib.h>
#include <string.h>

#include "hb_media_codec.h"
#include "hb_media_error.h"

/* Stable Rust-facing IDs. Do not expose BSP enum values across the FFI. */
#define X5_CODEC_H264 0
#define X5_CODEC_MJPEG 1
#define X5_CODEC_H265 2

typedef enum {
    X5_CODEC_KIND_H264,
    X5_CODEC_KIND_H265,
    X5_CODEC_KIND_MJPEG,
} x5_codec_kind_t;

typedef struct {
    media_codec_context_t ctx;
    int started;
    x5_codec_kind_t codec_kind;
} x5_encoder_t;

typedef struct {
    media_codec_context_t ctx;
    int started;
    int frame_held;
    uint32_t width;
    uint32_t height;
    uint32_t bitstream_capacity;
    media_codec_buffer_t held_frame;
} x5_mjpeg_decoder_t;

typedef struct {
    const uint8_t *y_plane;
    const uint8_t *uv_plane;
    uint32_t y_stride;
    uint32_t uv_stride;
    uint32_t width;
    uint32_t height;
} x5_decoded_frame_t;

int32_t x5_mjpeg_decoder_release_frame(x5_mjpeg_decoder_t *dec);

static void set_error(int32_t *out_error, int32_t error) {
    if (out_error)
        *out_error = error;
}

static media_codec_id_t map_codec_id(int32_t app_id, x5_codec_kind_t *out_kind) {
    switch (app_id) {
        case X5_CODEC_H264:
            if (out_kind)
                *out_kind = X5_CODEC_KIND_H264;
            return MEDIA_CODEC_ID_H264;
        case X5_CODEC_H265:
            if (out_kind)
                *out_kind = X5_CODEC_KIND_H265;
            return MEDIA_CODEC_ID_H265;
        case X5_CODEC_MJPEG:
            if (out_kind)
                *out_kind = X5_CODEC_KIND_MJPEG;
            return MEDIA_CODEC_ID_MJPEG;
        default:
            return MEDIA_CODEC_ID_NONE;
    }
}

uint32_t x5_mjpeg_decoder_bitstream_capacity(uint32_t width, uint32_t height,
                                             uint32_t first_payload_size) {
    if (width == 0 || height == 0)
        return 0;

    uint64_t raw_bound = (uint64_t)width * (uint64_t)height * 3u;
    uint64_t payload_bound = (uint64_t)first_payload_size + 64u * 1024u;
    uint64_t capacity = raw_bound > payload_bound ? raw_bound : payload_bound;
    capacity = (capacity + 1023u) & ~(uint64_t)1023u;
    if (capacity > UINT32_MAX)
        return 0;
    return (uint32_t)capacity;
}

int32_t x5_copy_nv12_planes(uint8_t *dst_y, uint8_t *dst_uv, uint32_t dst_y_stride,
                            uint32_t dst_uv_stride, const uint8_t *src_y, const uint8_t *src_uv,
                            uint32_t src_y_stride, uint32_t src_uv_stride, uint32_t width,
                            uint32_t height) {
    if (!dst_y || !dst_uv || !src_y || !src_uv || width == 0 || height == 0 || (height & 1u) != 0 ||
        dst_y_stride < width || dst_uv_stride < width || src_y_stride < width ||
        src_uv_stride < width) {
        return HB_MEDIA_ERR_INVALID_PARAMS;
    }

    for (uint32_t row = 0; row < height; ++row) {
        memcpy(dst_y + (size_t)row * dst_y_stride, src_y + (size_t)row * src_y_stride, width);
    }
    for (uint32_t row = 0; row < height / 2; ++row) {
        memcpy(dst_uv + (size_t)row * dst_uv_stride, src_uv + (size_t)row * src_uv_stride, width);
    }
    return 0;
}

int32_t x5_annexb_is_keyframe(int32_t codec_id, const uint8_t *data, uint32_t size) {
    if (codec_id == X5_CODEC_MJPEG)
        return 1;
    if (!data)
        return 0;

    uint32_t offset = 0;
    while (offset + 4 <= size) {
        uint32_t start_code_size;
        if (data[offset] == 0 && data[offset + 1] == 0 && data[offset + 2] == 0 &&
            data[offset + 3] == 1) {
            start_code_size = 4;
        } else if (data[offset] == 0 && data[offset + 1] == 0 && data[offset + 2] == 1) {
            start_code_size = 3;
        } else {
            ++offset;
            continue;
        }

        uint32_t header = offset + start_code_size;
        if (header >= size)
            break;
        if (codec_id == X5_CODEC_H264) {
            if ((data[header] & 0x1fu) == 5u)
                return 1;
        } else if (codec_id == X5_CODEC_H265) {
            uint8_t nal_type = (data[header] >> 1) & 0x3fu;
            if (nal_type >= 16u && nal_type <= 23u)
                return 1;
        }
        offset = header + 1;
    }
    return 0;
}

x5_encoder_t *x5_encoder_create(int32_t codec_id, uint32_t width, uint32_t height,
                                uint32_t frame_rate, uint32_t bit_rate, uint32_t gop_size,
                                int32_t quality, int32_t *out_error) {
    (void)gop_size;
    set_error(out_error, 0);

    x5_codec_kind_t codec_kind;
    media_codec_id_t mc_id = map_codec_id(codec_id, &codec_kind);
    if (mc_id == MEDIA_CODEC_ID_NONE || width == 0 || height == 0 || (width & 1u) != 0 ||
        (height & 1u) != 0) {
        set_error(out_error, HB_MEDIA_ERR_INVALID_PARAMS);
        return NULL;
    }

    x5_encoder_t *enc = (x5_encoder_t *)calloc(1, sizeof(*enc));
    if (!enc) {
        set_error(out_error, HB_MEDIA_ERR_INVALID_BUFFER);
        return NULL;
    }
    enc->codec_kind = codec_kind;
    enc->ctx.encoder = 1;
    enc->ctx.codec_id = mc_id;

    mc_video_codec_enc_params_t *params = &enc->ctx.video_enc_params;
    params->width = (hb_s32)width;
    params->height = (hb_s32)height;
    params->pix_fmt = MC_PIXEL_FORMAT_NV12;
    uint32_t align = codec_kind == X5_CODEC_KIND_MJPEG ? 0xfffu : 0x3ffu;
    params->bitstream_buf_size = (width * height * 3u / 2u + align) & ~align;
    params->frame_buf_count = 3;
    params->bitstream_buf_count = 3;
    params->external_frame_buf = 0;
    params->gop_params.gop_preset_idx = 9;
    params->gop_params.decoding_refresh_type = 2;
    params->rot_degree = MC_CCW_0;
    params->mir_direction = MC_DIRECTION_NONE;
    params->frame_cropping_flag = 0;
    params->enable_user_pts = 1;

    uint32_t effective_rate = frame_rate > 0 ? frame_rate : 30;
    uint32_t effective_bit_rate = bit_rate > 0 ? bit_rate / 1000 : 5000;
    if (codec_kind == X5_CODEC_KIND_H264) {
        params->rc_params.mode = MC_AV_RC_MODE_H264CBR;
        mc_h264_cbr_params_t *cbr = &params->rc_params.h264_cbr_params;
        cbr->intra_period = effective_rate;
        cbr->intra_qp = 30;
        cbr->bit_rate = effective_bit_rate;
        cbr->frame_rate = effective_rate;
        cbr->initial_rc_qp = 20;
        cbr->vbv_buffer_size = 3000;
        cbr->mb_level_rc_enalbe = 1;
        cbr->min_qp_I = 8;
        cbr->max_qp_I = 50;
        cbr->min_qp_P = 8;
        cbr->max_qp_P = 50;
        cbr->min_qp_B = 8;
        cbr->max_qp_B = 50;
        cbr->hvs_qp_enable = 1;
        cbr->hvs_qp_scale = 2;
        cbr->max_delta_qp = 10;
        cbr->qp_map_enable = 0;
    } else if (codec_kind == X5_CODEC_KIND_H265) {
        params->rc_params.mode = MC_AV_RC_MODE_H265CBR;
        mc_h265_cbr_params_t *cbr = &params->rc_params.h265_cbr_params;
        cbr->intra_period = effective_rate;
        cbr->intra_qp = 30;
        cbr->bit_rate = effective_bit_rate;
        cbr->frame_rate = effective_rate;
        cbr->initial_rc_qp = 20;
        cbr->vbv_buffer_size = 3000;
        cbr->ctu_level_rc_enalbe = 1;
        cbr->min_qp_I = 8;
        cbr->max_qp_I = 50;
        cbr->min_qp_P = 8;
        cbr->max_qp_P = 50;
        cbr->min_qp_B = 8;
        cbr->max_qp_B = 50;
        cbr->hvs_qp_enable = 1;
        cbr->hvs_qp_scale = 2;
        cbr->max_delta_qp = 10;
        cbr->qp_map_enable = 0;
    } else {
        params->rc_params.mode = MC_AV_RC_MODE_MJPEGFIXQP;
        params->rc_params.mjpeg_fixqp_params.frame_rate = effective_rate;
        params->rc_params.mjpeg_fixqp_params.quality_factor = quality > 0 ? quality : 50;
        params->mjpeg_enc_config.restart_interval = width / 16;
    }

    int32_t ret = hb_mm_mc_initialize(&enc->ctx);
    if (ret != 0)
        goto fail_without_release;
    ret = hb_mm_mc_configure(&enc->ctx);
    if (ret != 0)
        goto fail;

    mc_av_codec_startup_params_t startup;
    memset(&startup, 0, sizeof(startup));
    startup.video_enc_startup_params.receive_frame_number = 0;
    ret = hb_mm_mc_start(&enc->ctx, &startup);
    if (ret != 0)
        goto fail;

    enc->started = 1;
    if (codec_kind == X5_CODEC_KIND_H264 || codec_kind == X5_CODEC_KIND_H265) {
        (void)hb_mm_mc_request_idr_frame(&enc->ctx);
    }
    return enc;

fail:
    (void)hb_mm_mc_release(&enc->ctx);
fail_without_release:
    set_error(out_error, ret);
    free(enc);
    return NULL;
}

int32_t x5_encoder_encode(x5_encoder_t *enc, const uint8_t *y_plane, const uint8_t *uv_plane,
                          uint32_t y_stride, uint32_t uv_stride, uint32_t width, uint32_t height,
                          uint64_t pts, uint8_t *out_buf, uint32_t out_cap, int32_t *out_is_key) {
    if (!enc || !enc->started || !y_plane || !uv_plane || !out_buf || width == 0 || height == 0 ||
        (height & 1u) != 0 || y_stride < width || uv_stride < width) {
        return HB_MEDIA_ERR_INVALID_PARAMS;
    }

    media_codec_buffer_t input;
    memset(&input, 0, sizeof(input));
    int32_t ret = hb_mm_mc_dequeue_input_buffer(&enc->ctx, &input, 2000);
    if (ret != 0)
        return ret;

    uint32_t dst_y_stride = input.vframe_buf.stride > 0 ? (uint32_t)input.vframe_buf.stride : width;
    uint32_t dst_uv_stride =
        input.vframe_buf.vstride > 0 ? (uint32_t)input.vframe_buf.vstride : dst_y_stride;
    ret =
        x5_copy_nv12_planes(input.vframe_buf.vir_ptr[0], input.vframe_buf.vir_ptr[1], dst_y_stride,
                            dst_uv_stride, y_plane, uv_plane, y_stride, uv_stride, width, height);
    if (ret != 0) {
        input.type = MC_VIDEO_FRAME_BUFFER;
        input.vframe_buf.size = 0;
        (void)hb_mm_mc_queue_input_buffer(&enc->ctx, &input, 2000);
        return ret;
    }

    input.type = MC_VIDEO_FRAME_BUFFER;
    input.vframe_buf.width = (hb_s32)width;
    input.vframe_buf.height = (hb_s32)height;
    input.vframe_buf.pix_fmt = MC_PIXEL_FORMAT_NV12;
    input.vframe_buf.size = width * height * 3u / 2u;
    input.vframe_buf.pts = pts;
    ret = hb_mm_mc_queue_input_buffer(&enc->ctx, &input, 2000);
    if (ret != 0)
        return ret;

    media_codec_buffer_t output;
    media_codec_output_buffer_info_t info;
    memset(&output, 0, sizeof(output));
    memset(&info, 0, sizeof(info));
    output.type = MC_VIDEO_STREAM_BUFFER;
    ret = hb_mm_mc_dequeue_output_buffer(&enc->ctx, &output, &info, 2000);
    if (ret != 0)
        return ret;

    uint32_t encoded_size = output.vstream_buf.size;
    int32_t result = (int32_t)encoded_size;
    if (!output.vstream_buf.vir_ptr || encoded_size > out_cap) {
        result = HB_MEDIA_ERR_INVALID_BUFFER;
    } else {
        memcpy(out_buf, output.vstream_buf.vir_ptr, encoded_size);
        if (out_is_key) {
            *out_is_key =
                x5_annexb_is_keyframe(enc->codec_kind == X5_CODEC_KIND_H264   ? X5_CODEC_H264
                                      : enc->codec_kind == X5_CODEC_KIND_H265 ? X5_CODEC_H265
                                                                              : X5_CODEC_MJPEG,
                                      out_buf, encoded_size);
        }
    }

    ret = hb_mm_mc_queue_output_buffer(&enc->ctx, &output, 2000);
    return ret != 0 ? ret : result;
}

int32_t x5_encoder_request_keyframe(x5_encoder_t *enc) {
    if (!enc || !enc->started)
        return HB_MEDIA_ERR_INVALID_PARAMS;
    if (enc->codec_kind == X5_CODEC_KIND_MJPEG)
        return 0;
    return hb_mm_mc_request_idr_frame(&enc->ctx);
}

void x5_encoder_destroy(x5_encoder_t *enc) {
    if (!enc)
        return;
    if (enc->started) {
        (void)hb_mm_mc_pause(&enc->ctx);
        enc->started = 0;
    }
    (void)hb_mm_mc_release(&enc->ctx);
    free(enc);
}

x5_mjpeg_decoder_t *x5_mjpeg_decoder_create(uint32_t width, uint32_t height,
                                            uint32_t first_payload_size, int32_t *out_error) {
    set_error(out_error, 0);
    uint32_t capacity = x5_mjpeg_decoder_bitstream_capacity(width, height, first_payload_size);
    if (capacity == 0 || (width & 1u) != 0 || (height & 1u) != 0) {
        set_error(out_error, HB_MEDIA_ERR_INVALID_PARAMS);
        return NULL;
    }

    x5_mjpeg_decoder_t *dec = (x5_mjpeg_decoder_t *)calloc(1, sizeof(*dec));
    if (!dec) {
        set_error(out_error, HB_MEDIA_ERR_INVALID_BUFFER);
        return NULL;
    }
    dec->width = width;
    dec->height = height;
    dec->bitstream_capacity = capacity;
    dec->ctx.encoder = 0;
    dec->ctx.codec_id = MEDIA_CODEC_ID_MJPEG;

    mc_video_codec_dec_params_t *params = &dec->ctx.video_dec_params;
    params->feed_mode = MC_FEEDING_MODE_FRAME_SIZE;
    params->pix_fmt = MC_PIXEL_FORMAT_NV12;
    params->bitstream_buf_size = capacity;
    params->bitstream_buf_count = 3;
    params->external_bitstream_buf = 0;
    params->frame_buf_count = 3;
    params->mjpeg_dec_config.rot_degree = MC_CCW_0;
    params->mjpeg_dec_config.mir_direction = MC_DIRECTION_NONE;
    params->mjpeg_dec_config.frame_crop_enable = 0;

    int32_t ret = hb_mm_mc_initialize(&dec->ctx);
    if (ret != 0)
        goto fail_without_release;
    ret = hb_mm_mc_configure(&dec->ctx);
    if (ret != 0)
        goto fail;

    mc_av_codec_startup_params_t startup;
    memset(&startup, 0, sizeof(startup));
    ret = hb_mm_mc_start(&dec->ctx, &startup);
    if (ret != 0)
        goto fail;

    dec->started = 1;
    return dec;

fail:
    (void)hb_mm_mc_release(&dec->ctx);
fail_without_release:
    set_error(out_error, ret);
    free(dec);
    return NULL;
}

int32_t x5_mjpeg_decoder_decode(x5_mjpeg_decoder_t *dec, const uint8_t *payload,
                                uint32_t payload_size, uint64_t pts,
                                x5_decoded_frame_t *out_frame) {
    if (!dec || !dec->started || dec->frame_held || !payload || payload_size == 0 ||
        payload_size > dec->bitstream_capacity || !out_frame) {
        return HB_MEDIA_ERR_INVALID_PARAMS;
    }
    memset(out_frame, 0, sizeof(*out_frame));

    media_codec_buffer_t input;
    memset(&input, 0, sizeof(input));
    int32_t ret = hb_mm_mc_dequeue_input_buffer(&dec->ctx, &input, 2000);
    if (ret != 0)
        return ret;

    uint32_t input_capacity = input.vstream_buf.size;
    if (!input.vstream_buf.vir_ptr || input_capacity < payload_size) {
        input.type = MC_VIDEO_STREAM_BUFFER;
        input.vstream_buf.size = 0;
        input.vstream_buf.stream_end = 0;
        (void)hb_mm_mc_queue_input_buffer(&dec->ctx, &input, 2000);
        return HB_MEDIA_ERR_INVALID_BUFFER;
    }

    memcpy(input.vstream_buf.vir_ptr, payload, payload_size);
    input.type = MC_VIDEO_STREAM_BUFFER;
    input.vstream_buf.size = payload_size;
    input.vstream_buf.pts = pts;
    input.vstream_buf.stream_end = 0;
    ret = hb_mm_mc_queue_input_buffer(&dec->ctx, &input, 2000);
    if (ret != 0)
        return ret;

    media_codec_output_buffer_info_t info;
    memset(&dec->held_frame, 0, sizeof(dec->held_frame));
    memset(&info, 0, sizeof(info));
    dec->held_frame.type = MC_VIDEO_FRAME_BUFFER;
    ret = hb_mm_mc_dequeue_output_buffer(&dec->ctx, &dec->held_frame, &info, 2000);
    if (ret != 0)
        return ret;
    dec->frame_held = 1;

    mc_video_frame_buffer_info_t *frame = &dec->held_frame.vframe_buf;
    uint32_t y_stride = frame->stride > 0 ? (uint32_t)frame->stride : 0;
    uint32_t uv_stride = frame->vstride > 0 ? (uint32_t)frame->vstride : y_stride;
    uint8_t *uv_plane = frame->vir_ptr[1];
    if (!uv_plane && frame->vir_ptr[0] && y_stride > 0) {
        size_t y_size = frame->compSize[0] > 0 ? frame->compSize[0]
                                               : (size_t)y_stride * (uint32_t)frame->height;
        uv_plane = frame->vir_ptr[0] + y_size;
    }

    if (frame->pix_fmt != MC_PIXEL_FORMAT_NV12 || !frame->vir_ptr[0] || !uv_plane ||
        frame->width <= 0 || frame->height <= 0 || y_stride < (uint32_t)frame->width ||
        uv_stride < (uint32_t)frame->width) {
        (void)x5_mjpeg_decoder_release_frame(dec);
        return HB_MEDIA_ERR_INVALID_BUFFER;
    }

    out_frame->y_plane = frame->vir_ptr[0];
    out_frame->uv_plane = uv_plane;
    out_frame->y_stride = y_stride;
    out_frame->uv_stride = uv_stride;
    out_frame->width = (uint32_t)frame->width;
    out_frame->height = (uint32_t)frame->height;
    return 0;
}

int32_t x5_mjpeg_decoder_release_frame(x5_mjpeg_decoder_t *dec) {
    if (!dec || !dec->started || !dec->frame_held) {
        return HB_MEDIA_ERR_INVALID_PARAMS;
    }
    int32_t ret = hb_mm_mc_queue_output_buffer(&dec->ctx, &dec->held_frame, 2000);
    if (ret == 0) {
        dec->frame_held = 0;
        memset(&dec->held_frame, 0, sizeof(dec->held_frame));
    }
    return ret;
}

void x5_mjpeg_decoder_destroy(x5_mjpeg_decoder_t *dec) {
    if (!dec)
        return;
    if (dec->frame_held) {
        (void)hb_mm_mc_queue_output_buffer(&dec->ctx, &dec->held_frame, 2000);
        dec->frame_held = 0;
    }
    if (dec->started) {
        (void)hb_mm_mc_pause(&dec->ctx);
        dec->started = 0;
    }
    (void)hb_mm_mc_release(&dec->ctx);
    free(dec);
}
