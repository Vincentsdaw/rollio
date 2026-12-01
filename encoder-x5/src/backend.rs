//! Horizon Robotics X5 JPU/VPU encoder backend.
//!
//! Raw camera formats are converted to NV12 with libswscale. MJPG camera
//! packets are normalized to complete JPEG, decoded by the X5 JPU, and
//! optionally resized in NV12 before the X5 VPU/JPU encoder consumes them:
//!
//! ```text
//! raw ───────────────► swscale ───────────────► NV12 ─► X5 encoder
//! MJPG ─► mjpeg2jpeg ─► X5 JPU decode ─► NV12 ─┬──────► X5 encoder
//!                                               └─► swscale resize ─┘
//! ```
//!
//! Same-size MJPG sessions do not allocate a Rust-owned raw frame buffer.
//! The encoder still copies the strided decoder planes into its own BSP input
//! buffer; this is not a zero-copy JPU-to-VPU pipeline.

use std::marker::PhantomData;
use std::ptr;
use std::time::Instant;

use ffmpeg_next as ffmpeg;
use rollio_encoder::backend::bsf::Mjpeg2JpegBsf;
use rollio_encoder::backend::color::{ColorBackendId, ColorCodec, ColorEncoderBackend};
use rollio_encoder::codec::{
    encoded_codec_id, CodecSession, CodecSessionParams, EncodedPacketSink, OwnedFrame,
};
use rollio_encoder::error::{EncoderError, Result};
use rollio_encoder::media::EncodeMetrics;
use rollio_types::config::{
    EncoderBackend, EncoderCapability, EncoderCapabilityDirection, EncoderCapabilityReport,
    EncoderCodec, EncoderImplementationFamily,
};
use rollio_types::messages::{
    EncodedCodecId, EncodedPacketHeader, EncodedPacketKind, PixelFormat,
    ENCODED_PACKET_FLAG_KEYFRAME,
};

#[repr(C)]
struct X5Encoder {
    _opaque: [u8; 0],
}

#[repr(C)]
struct X5MjpegDecoder {
    _opaque: [u8; 0],
}

#[repr(C)]
#[derive(Clone, Copy)]
struct X5DecodedFrame {
    y_plane: *const u8,
    uv_plane: *const u8,
    y_stride: u32,
    uv_stride: u32,
    width: u32,
    height: u32,
}

extern "C" {
    fn x5_encoder_create(
        codec_id: i32,
        width: u32,
        height: u32,
        frame_rate: u32,
        bit_rate: u32,
        gop_size: u32,
        quality: i32,
        out_error: *mut i32,
    ) -> *mut X5Encoder;

    fn x5_encoder_encode(
        enc: *mut X5Encoder,
        y_plane: *const u8,
        uv_plane: *const u8,
        y_stride: u32,
        uv_stride: u32,
        width: u32,
        height: u32,
        pts: u64,
        out_buf: *mut u8,
        out_cap: u32,
        out_is_key: *mut i32,
    ) -> i32;

    fn x5_encoder_request_keyframe(enc: *mut X5Encoder) -> i32;
    fn x5_encoder_destroy(enc: *mut X5Encoder);

    fn x5_mjpeg_decoder_create(
        width: u32,
        height: u32,
        first_payload_size: u32,
        out_error: *mut i32,
    ) -> *mut X5MjpegDecoder;

    fn x5_mjpeg_decoder_decode(
        dec: *mut X5MjpegDecoder,
        payload: *const u8,
        payload_size: u32,
        pts: u64,
        out_frame: *mut X5DecodedFrame,
    ) -> i32;

    fn x5_mjpeg_decoder_release_frame(dec: *mut X5MjpegDecoder) -> i32;
    fn x5_mjpeg_decoder_destroy(dec: *mut X5MjpegDecoder);

    #[cfg(test)]
    fn x5_mjpeg_decoder_bitstream_capacity(width: u32, height: u32, first_payload_size: u32)
        -> u32;

    #[cfg(test)]
    fn x5_annexb_is_keyframe(codec_id: i32, data: *const u8, size: u32) -> i32;

    #[cfg(test)]
    fn x5_copy_nv12_planes(
        dst_y: *mut u8,
        dst_uv: *mut u8,
        dst_y_stride: u32,
        dst_uv_stride: u32,
        src_y: *const u8,
        src_uv: *const u8,
        src_y_stride: u32,
        src_uv_stride: u32,
        width: u32,
        height: u32,
    ) -> i32;
}

const X5_CODEC_H264: i32 = 0;
const X5_CODEC_MJPEG: i32 = 1;
const X5_CODEC_H265: i32 = 2;

fn color_codec_to_x5(codec: ColorCodec) -> Option<i32> {
    match codec {
        ColorCodec::H264 => Some(X5_CODEC_H264),
        ColorCodec::H265 => Some(X5_CODEC_H265),
        ColorCodec::Mjpg => Some(X5_CODEC_MJPEG),
        ColorCodec::Av1 => None,
    }
}

#[derive(Clone, Copy)]
struct Nv12Planes {
    y_plane: *const u8,
    uv_plane: *const u8,
    y_stride: u32,
    uv_stride: u32,
}

struct Nv12Converter {
    sws_ctx: *mut ffmpeg::ffi::SwsContext,
    nv12_buf: Vec<u8>,
    src_width: u32,
    src_height: u32,
    dst_width: u32,
    dst_height: u32,
}

impl Nv12Converter {
    fn new(
        src_format: PixelFormat,
        src_width: u32,
        src_height: u32,
        dst_width: u32,
        dst_height: u32,
    ) -> Result<Self> {
        if src_width == 0
            || src_height == 0
            || dst_width == 0
            || dst_height == 0
            || !src_width.is_multiple_of(2)
            || !src_height.is_multiple_of(2)
            || !dst_width.is_multiple_of(2)
            || !dst_height.is_multiple_of(2)
        {
            return Err(EncoderError::message(format!(
                "horizon-x5: invalid conversion dimensions {src_width}x{src_height} -> {dst_width}x{dst_height}"
            )));
        }

        let src_pix_fmt = pixel_format_to_av(src_format)?;
        let sws_ctx = unsafe {
            ffmpeg::ffi::sws_getContext(
                src_width as i32,
                src_height as i32,
                src_pix_fmt,
                dst_width as i32,
                dst_height as i32,
                ffmpeg::ffi::AVPixelFormat::AV_PIX_FMT_NV12,
                ffmpeg::ffi::SWS_BILINEAR,
                ptr::null_mut(),
                ptr::null_mut(),
                ptr::null(),
            )
        };
        if sws_ctx.is_null() {
            return Err(EncoderError::message(format!(
                "horizon-x5: failed to create swscale context for {src_format:?} {src_width}x{src_height} -> NV12 {dst_width}x{dst_height}"
            )));
        }

        let y_size = checked_plane_size(dst_width, dst_height)?;
        let uv_size = checked_plane_size(dst_width, dst_height / 2)?;
        Ok(Self {
            sws_ctx,
            nv12_buf: vec![0u8; y_size + uv_size],
            src_width,
            src_height,
            dst_width,
            dst_height,
        })
    }

    fn convert_raw(&mut self, payload: &[u8], src_format: PixelFormat) -> Result<Nv12Planes> {
        let (src_data, src_linesize) =
            source_planes(payload, src_format, self.src_width, self.src_height)?;
        self.scale(src_data, src_linesize)
    }

    fn scale_decoded(&mut self, decoded: X5DecodedFrame) -> Result<Nv12Planes> {
        if decoded.width != self.src_width || decoded.height != self.src_height {
            return Err(EncoderError::message(format!(
                "horizon-x5: JPU output dimensions changed: expected {}x{}, got {}x{}",
                self.src_width, self.src_height, decoded.width, decoded.height
            )));
        }
        if decoded.y_plane.is_null()
            || decoded.uv_plane.is_null()
            || decoded.y_stride < decoded.width
            || decoded.uv_stride < decoded.width
        {
            return Err(EncoderError::message(
                "horizon-x5: JPU returned invalid NV12 planes or strides",
            ));
        }
        self.scale(
            [decoded.y_plane, decoded.uv_plane, ptr::null(), ptr::null()],
            [decoded.y_stride as i32, decoded.uv_stride as i32, 0, 0],
        )
    }

    fn scale(&mut self, src_data: [*const u8; 4], src_linesize: [i32; 4]) -> Result<Nv12Planes> {
        let y_size = checked_plane_size(self.dst_width, self.dst_height)?;
        let dst_data = [
            self.nv12_buf.as_mut_ptr(),
            unsafe { self.nv12_buf.as_mut_ptr().add(y_size) },
            ptr::null_mut(),
            ptr::null_mut(),
        ];
        let dst_linesize = [self.dst_width as i32, self.dst_width as i32, 0, 0];
        let rows = unsafe {
            ffmpeg::ffi::sws_scale(
                self.sws_ctx,
                src_data.as_ptr(),
                src_linesize.as_ptr(),
                0,
                self.src_height as i32,
                dst_data.as_ptr(),
                dst_linesize.as_ptr(),
            )
        };
        if rows != self.dst_height as i32 {
            return Err(EncoderError::message(format!(
                "horizon-x5: swscale produced {rows} rows, expected {}",
                self.dst_height
            )));
        }
        Ok(self.output_planes())
    }

    fn output_planes(&self) -> Nv12Planes {
        let y_size = (self.dst_width as usize) * (self.dst_height as usize);
        Nv12Planes {
            y_plane: self.nv12_buf.as_ptr(),
            uv_plane: unsafe { self.nv12_buf.as_ptr().add(y_size) },
            y_stride: self.dst_width,
            uv_stride: self.dst_width,
        }
    }
}

impl Drop for Nv12Converter {
    fn drop(&mut self) {
        if !self.sws_ctx.is_null() {
            unsafe { ffmpeg::ffi::sws_freeContext(self.sws_ctx) };
        }
    }
}

fn checked_plane_size(width: u32, height: u32) -> Result<usize> {
    (width as usize)
        .checked_mul(height as usize)
        .ok_or_else(|| EncoderError::message("horizon-x5: frame dimensions overflow usize"))
}

fn pixel_format_to_av(format: PixelFormat) -> Result<ffmpeg::ffi::AVPixelFormat> {
    use ffmpeg::ffi::AVPixelFormat;
    match format {
        PixelFormat::Rgb24 => Ok(AVPixelFormat::AV_PIX_FMT_RGB24),
        PixelFormat::Bgr24 => Ok(AVPixelFormat::AV_PIX_FMT_BGR24),
        PixelFormat::Yuyv => Ok(AVPixelFormat::AV_PIX_FMT_YUYV422),
        PixelFormat::Gray8 => Ok(AVPixelFormat::AV_PIX_FMT_GRAY8),
        PixelFormat::Nv12 => Ok(AVPixelFormat::AV_PIX_FMT_NV12),
        _ => Err(EncoderError::message(format!(
            "horizon-x5: unsupported raw input format {format:?}"
        ))),
    }
}

fn source_planes(
    payload: &[u8],
    format: PixelFormat,
    width: u32,
    height: u32,
) -> Result<([*const u8; 4], [i32; 4])> {
    let pixels = checked_plane_size(width, height)?;
    let (bytes_per_pixel, is_nv12) = match format {
        PixelFormat::Rgb24 | PixelFormat::Bgr24 => (3usize, false),
        PixelFormat::Yuyv => (2, false),
        PixelFormat::Gray8 => (1, false),
        PixelFormat::Nv12 => (1, true),
        _ => {
            return Err(EncoderError::message(format!(
                "horizon-x5: cannot build source planes for {format:?}"
            )))
        }
    };
    let required = if is_nv12 {
        pixels
            .checked_add(pixels / 2)
            .ok_or_else(|| EncoderError::message("horizon-x5: NV12 payload size overflow"))?
    } else {
        pixels
            .checked_mul(bytes_per_pixel)
            .ok_or_else(|| EncoderError::message("horizon-x5: packed payload size overflow"))?
    };
    let stride = width
        .checked_mul(bytes_per_pixel as u32)
        .ok_or_else(|| EncoderError::message("horizon-x5: source stride overflow"))?;
    if payload.len() < required {
        return Err(EncoderError::message(format!(
            "horizon-x5: {format:?} payload is too short: expected at least {required} bytes, got {}",
            payload.len()
        )));
    }

    let data = payload.as_ptr();
    if is_nv12 {
        Ok((
            [data, unsafe { data.add(pixels) }, ptr::null(), ptr::null()],
            [stride as i32, stride as i32, 0, 0],
        ))
    } else {
        Ok((
            [data, ptr::null(), ptr::null(), ptr::null()],
            [stride as i32, 0, 0, 0],
        ))
    }
}

struct EncoderHandle(*mut X5Encoder);

impl EncoderHandle {
    fn new(
        codec_id: i32,
        width: u32,
        height: u32,
        fps: u32,
        bit_rate: u32,
        gop_size: u32,
        quality: i32,
    ) -> Result<Self> {
        let mut error = 0;
        let encoder = unsafe {
            x5_encoder_create(
                codec_id, width, height, fps, bit_rate, gop_size, quality, &mut error,
            )
        };
        if encoder.is_null() {
            return Err(EncoderError::message(format!(
                "horizon-x5: VPU/JPU encoder create failed: bsp_error={error}"
            )));
        }
        Ok(Self(encoder))
    }
}

impl Drop for EncoderHandle {
    fn drop(&mut self) {
        if !self.0.is_null() {
            unsafe { x5_encoder_destroy(self.0) };
            self.0 = ptr::null_mut();
        }
    }
}

struct MjpegDecoderHandle(*mut X5MjpegDecoder);

impl MjpegDecoderHandle {
    fn new(width: u32, height: u32, first_payload_size: usize) -> Result<Self> {
        let first_payload_size = u32::try_from(first_payload_size).map_err(|_| {
            EncoderError::message("horizon-x5: first normalized MJPG frame exceeds 4 GiB")
        })?;
        let mut error = 0;
        let decoder =
            unsafe { x5_mjpeg_decoder_create(width, height, first_payload_size, &mut error) };
        if decoder.is_null() {
            return Err(EncoderError::message(format!(
                "horizon-x5: JPU MJPEG decoder create failed: bsp_error={error}"
            )));
        }
        Ok(Self(decoder))
    }

    fn decode(&mut self, payload: &[u8], pts: u64) -> Result<DecodedFrameGuard<'_>> {
        let payload_size = u32::try_from(payload.len()).map_err(|_| {
            EncoderError::message("horizon-x5: normalized MJPG frame exceeds 4 GiB")
        })?;
        let mut frame = X5DecodedFrame {
            y_plane: ptr::null(),
            uv_plane: ptr::null(),
            y_stride: 0,
            uv_stride: 0,
            width: 0,
            height: 0,
        };
        let ret = unsafe {
            x5_mjpeg_decoder_decode(self.0, payload.as_ptr(), payload_size, pts, &mut frame)
        };
        if ret != 0 {
            return Err(EncoderError::message(format!(
                "horizon-x5: JPU MJPEG decode failed: bsp_error={ret}"
            )));
        }
        Ok(DecodedFrameGuard {
            decoder: self.0,
            frame,
            released: false,
            _borrow: PhantomData,
        })
    }
}

impl Drop for MjpegDecoderHandle {
    fn drop(&mut self) {
        if !self.0.is_null() {
            unsafe { x5_mjpeg_decoder_destroy(self.0) };
            self.0 = ptr::null_mut();
        }
    }
}

struct DecodedFrameGuard<'a> {
    decoder: *mut X5MjpegDecoder,
    frame: X5DecodedFrame,
    released: bool,
    _borrow: PhantomData<&'a mut MjpegDecoderHandle>,
}

impl DecodedFrameGuard<'_> {
    fn planes(&self) -> Nv12Planes {
        Nv12Planes {
            y_plane: self.frame.y_plane,
            uv_plane: self.frame.uv_plane,
            y_stride: self.frame.y_stride,
            uv_stride: self.frame.uv_stride,
        }
    }

    fn release(mut self) -> Result<()> {
        let ret = unsafe { x5_mjpeg_decoder_release_frame(self.decoder) };
        if ret != 0 {
            return Err(EncoderError::message(format!(
                "horizon-x5: JPU output-frame release failed: bsp_error={ret}"
            )));
        }
        self.released = true;
        Ok(())
    }
}

impl Drop for DecodedFrameGuard<'_> {
    fn drop(&mut self) {
        if !self.released {
            let ret = unsafe { x5_mjpeg_decoder_release_frame(self.decoder) };
            if ret != 0 {
                eprintln!(
                    "rollio-encoder-x5: JPU output-frame release during cleanup failed: bsp_error={ret}"
                );
            } else {
                self.released = true;
            }
        }
    }
}

enum InputPipeline {
    Raw(Nv12Converter),
    Mjpeg {
        normalizer: Mjpeg2JpegBsf,
        decoder: MjpegDecoderHandle,
        scaler: Option<Nv12Converter>,
    },
}

pub struct HorizonX5Backend;

impl HorizonX5Backend {
    pub fn priority(&self) -> u32 {
        80
    }

    pub fn available(&self) -> bool {
        let name = b"libmultimedia.so.1\0";
        unsafe {
            let handle = libc::dlopen(name.as_ptr().cast(), libc::RTLD_LAZY);
            if handle.is_null() {
                return false;
            }
            libc::dlclose(handle);
            true
        }
    }

    pub fn supports(&self, codec: ColorCodec, input: PixelFormat) -> bool {
        color_codec_to_x5(codec).is_some()
            && matches!(
                input,
                PixelFormat::Rgb24
                    | PixelFormat::Bgr24
                    | PixelFormat::Yuyv
                    | PixelFormat::Gray8
                    | PixelFormat::Nv12
                    | PixelFormat::Mjpeg
            )
    }

    pub fn open_session(
        &self,
        params: &CodecSessionParams<'_>,
        first_frame: &OwnedFrame,
    ) -> Result<Box<dyn CodecSession>> {
        HorizonX5Session::open(params, first_frame)
    }
}

impl ColorEncoderBackend for HorizonX5Backend {
    fn id(&self) -> ColorBackendId {
        ColorBackendId::HorizonX5
    }

    fn priority(&self) -> u32 {
        self.priority()
    }

    fn available(&self) -> bool {
        self.available()
    }

    fn supports(&self, codec: ColorCodec, input: PixelFormat) -> bool {
        self.supports(codec, input)
    }

    fn open_session(
        &self,
        params: &CodecSessionParams<'_>,
        first_frame: &OwnedFrame,
    ) -> Result<Box<dyn CodecSession>> {
        self.open_session(params, first_frame)
    }
}

pub fn capability_report(available: bool) -> EncoderCapabilityReport {
    let pixel_formats = vec![
        PixelFormat::Rgb24,
        PixelFormat::Bgr24,
        PixelFormat::Gray8,
        PixelFormat::Yuyv,
        PixelFormat::Nv12,
        PixelFormat::Mjpeg,
    ];
    let mut codecs = Vec::new();
    for (codec, codec_name) in [
        (EncoderCodec::H264, "x5-vpu-h264"),
        (EncoderCodec::H265, "x5-vpu-h265"),
        (EncoderCodec::Mjpg, "x5-jpu-mjpeg"),
    ] {
        codecs.push(EncoderCapability {
            codec,
            implementation: EncoderImplementationFamily::HorizonX5,
            direction: EncoderCapabilityDirection::Encode,
            backend: EncoderBackend::HorizonX5,
            pixel_formats: pixel_formats.clone(),
            available,
            codec_name: Some(codec_name.to_string()),
            note: Some("Horizon X5 hardware codec; MJPG input uses JPU decode".to_string()),
        });
    }
    codecs.push(EncoderCapability {
        codec: EncoderCodec::Mjpg,
        implementation: EncoderImplementationFamily::HorizonX5,
        direction: EncoderCapabilityDirection::Decode,
        backend: EncoderBackend::HorizonX5,
        pixel_formats: vec![PixelFormat::Mjpeg],
        available,
        codec_name: Some("x5-jpu-mjpeg".to_string()),
        note: Some("Horizon X5 JPU MJPEG decode to NV12".to_string()),
    });
    EncoderCapabilityReport { codecs }
}

const MAX_ENCODED_BUF: usize = 8 * 1024 * 1024;

#[derive(Debug, Clone, Copy, PartialEq, Eq)]
struct PacketTimestamps {
    pts_us: i64,
    source_timestamp_us: u64,
    source_frame_index: u64,
}

fn packet_timestamps(
    recording_start_us: u64,
    source_timestamp_us: u64,
    source_frame_index: u64,
) -> PacketTimestamps {
    PacketTimestamps {
        pts_us: source_timestamp_us.saturating_sub(recording_start_us) as i64,
        source_timestamp_us,
        source_frame_index,
    }
}

struct HorizonX5Session {
    encoder: EncoderHandle,
    input: InputPipeline,
    encoded_codec_id: EncodedCodecId,
    source_format: PixelFormat,
    source_width: u32,
    source_height: u32,
    width: u32,
    height: u32,
    fps: u32,
    recording_start_us: u64,
    sequence: u64,
    episode_index: u32,
    out_buf: Vec<u8>,
    metrics: EncodeMetrics,
}

impl HorizonX5Session {
    fn open(
        params: &CodecSessionParams<'_>,
        first_frame: &OwnedFrame,
    ) -> Result<Box<dyn CodecSession>> {
        ffmpeg::init()?;
        let color_codec = ColorCodec::try_from(params.codec)?;
        let x5_codec_id = color_codec_to_x5(color_codec).ok_or_else(|| {
            EncoderError::message(format!(
                "horizon-x5: codec {color_codec:?} is not supported"
            ))
        })?;
        let source_format = first_frame.header.pixel_format;
        if !HorizonX5Backend.supports(color_codec, source_format) {
            return Err(EncoderError::message(format!(
                "horizon-x5: unsupported codec/input combination: codec={color_codec:?} input={source_format:?}"
            )));
        }
        if params.fps == 0 {
            return Err(EncoderError::message("horizon-x5: fps must be non-zero"));
        }

        let source_width = first_frame.header.width;
        let source_height = first_frame.header.height;
        let width = params.output_width;
        let height = params.output_height;
        if source_width == 0
            || source_height == 0
            || width == 0
            || height == 0
            || !source_width.is_multiple_of(2)
            || !source_height.is_multiple_of(2)
            || !width.is_multiple_of(2)
            || !height.is_multiple_of(2)
        {
            return Err(EncoderError::message(format!(
                "horizon-x5: source and output dimensions must be non-zero and even: source={source_width}x{source_height} output={width}x{height}"
            )));
        }
        if !params.allow_rescale && (source_width != width || source_height != height) {
            return Err(EncoderError::message(format!(
                "horizon-x5: recording input dimensions {source_width}x{source_height} do not match output {width}x{height}"
            )));
        }

        let input = if source_format == PixelFormat::Mjpeg {
            let mut normalizer = Mjpeg2JpegBsf::new()?;
            let mut first_packet = ffmpeg::Packet::copy(&first_frame.payload);
            normalizer.filter(&mut first_packet)?;
            let first_payload_size = first_packet.size();
            let decoder = MjpegDecoderHandle::new(source_width, source_height, first_payload_size)?;
            let scaler = if source_width == width && source_height == height {
                None
            } else {
                Some(Nv12Converter::new(
                    PixelFormat::Nv12,
                    source_width,
                    source_height,
                    width,
                    height,
                )?)
            };
            InputPipeline::Mjpeg {
                normalizer,
                decoder,
                scaler,
            }
        } else {
            InputPipeline::Raw(Nv12Converter::new(
                source_format,
                source_width,
                source_height,
                width,
                height,
            )?)
        };

        let bit_rate = match color_codec {
            ColorCodec::H264 | ColorCodec::H265 => 4_000_000,
            ColorCodec::Mjpg => 0,
            ColorCodec::Av1 => unreachable!(),
        };
        let quality = if color_codec == ColorCodec::Mjpg {
            85
        } else {
            0
        };
        let encoder = EncoderHandle::new(
            x5_codec_id,
            width,
            height,
            params.fps,
            bit_rate,
            params.fps,
            quality,
        )?;

        Ok(Box::new(Self {
            encoder,
            input,
            encoded_codec_id: encoded_codec_id(params.codec),
            source_format,
            source_width,
            source_height,
            width,
            height,
            fps: params.fps,
            recording_start_us: params.recording_start_us,
            sequence: 0,
            episode_index: params.episode_index,
            out_buf: vec![0u8; MAX_ENCODED_BUF],
            metrics: EncodeMetrics::default(),
        }))
    }

    fn validate_frame(&self, frame: &OwnedFrame) -> Result<()> {
        validate_source_frame(
            self.source_format,
            self.source_width,
            self.source_height,
            frame,
        )
    }

    fn make_header(
        &self,
        kind: EncodedPacketKind,
        timestamps: PacketTimestamps,
        is_key: bool,
        payload_len: u32,
    ) -> EncodedPacketHeader {
        EncodedPacketHeader {
            kind,
            codec: self.encoded_codec_id,
            flags: if is_key {
                ENCODED_PACKET_FLAG_KEYFRAME
            } else {
                0
            },
            width: self.width,
            height: self.height,
            pixel_format: PixelFormat::Nv12,
            _reserved0: 0,
            time_base_num: 1,
            time_base_den: 1_000_000,
            pts_us: timestamps.pts_us,
            dts_us: timestamps.pts_us,
            duration_us: 1_000_000 / self.fps as i64,
            sequence_number: self.sequence,
            source_timestamp_us: timestamps.source_timestamp_us,
            source_frame_index: timestamps.source_frame_index,
            episode_index: self.episode_index,
            payload_len,
        }
    }
}

fn validate_source_frame(
    expected_format: PixelFormat,
    expected_width: u32,
    expected_height: u32,
    frame: &OwnedFrame,
) -> Result<()> {
    if frame.header.pixel_format != expected_format {
        return Err(EncoderError::message(format!(
            "horizon-x5: input format changed mid-session: expected {expected_format:?}, got {:?}",
            frame.header.pixel_format
        )));
    }
    if frame.header.width != expected_width || frame.header.height != expected_height {
        return Err(EncoderError::message(format!(
            "horizon-x5: input dimensions changed mid-session: expected {expected_width}x{expected_height}, got {}x{}",
            frame.header.width, frame.header.height
        )));
    }
    Ok(())
}

fn encode_planes(
    encoder: *mut X5Encoder,
    planes: Nv12Planes,
    width: u32,
    height: u32,
    pts: u64,
    out_buf: &mut [u8],
) -> Result<(usize, bool)> {
    let out_cap = u32::try_from(out_buf.len())
        .map_err(|_| EncoderError::message("horizon-x5: output buffer exceeds 4 GiB"))?;
    let mut is_key = 0;
    let encoded_len = unsafe {
        x5_encoder_encode(
            encoder,
            planes.y_plane,
            planes.uv_plane,
            planes.y_stride,
            planes.uv_stride,
            width,
            height,
            pts,
            out_buf.as_mut_ptr(),
            out_cap,
            &mut is_key,
        )
    };
    if encoded_len < 0 {
        return Err(EncoderError::message(format!(
            "horizon-x5: VPU/JPU encode failed: bsp_error={encoded_len}"
        )));
    }
    Ok((encoded_len as usize, is_key != 0))
}

impl CodecSession for HorizonX5Session {
    fn encode(&mut self, frame: &OwnedFrame, sink: &mut dyn EncodedPacketSink) -> Result<()> {
        self.validate_frame(frame)?;
        let start = Instant::now();
        let timestamps = packet_timestamps(
            self.recording_start_us,
            frame.header.timestamp_us,
            frame.header.frame_index,
        );
        let pts = timestamps.pts_us as u64;

        let (encoded_bytes, is_key) = match &mut self.input {
            InputPipeline::Raw(converter) => {
                let planes = converter.convert_raw(&frame.payload, self.source_format)?;
                encode_planes(
                    self.encoder.0,
                    planes,
                    self.width,
                    self.height,
                    pts,
                    &mut self.out_buf,
                )?
            }
            InputPipeline::Mjpeg {
                normalizer,
                decoder,
                scaler,
            } => {
                let mut packet = ffmpeg::Packet::copy(&frame.payload);
                normalizer.filter(&mut packet)?;
                let payload = packet.data().ok_or_else(|| {
                    EncoderError::message("horizon-x5: normalized MJPG packet is empty")
                })?;
                let decoded = decoder.decode(payload, pts)?;
                if decoded.frame.width != self.source_width
                    || decoded.frame.height != self.source_height
                {
                    return Err(EncoderError::message(format!(
                        "horizon-x5: JPU decoded unexpected dimensions: expected {}x{}, got {}x{}",
                        self.source_width,
                        self.source_height,
                        decoded.frame.width,
                        decoded.frame.height
                    )));
                }
                let planes = match scaler {
                    Some(scaler) => scaler.scale_decoded(decoded.frame)?,
                    None => decoded.planes(),
                };
                let result = encode_planes(
                    self.encoder.0,
                    planes,
                    self.width,
                    self.height,
                    pts,
                    &mut self.out_buf,
                );
                decoded.release()?;
                result?
            }
        };

        self.metrics
            .record_frame(frame.payload.len(), encoded_bytes, start.elapsed());
        let header = self.make_header(
            EncodedPacketKind::Packet,
            timestamps,
            is_key,
            encoded_bytes as u32,
        );
        sink.write_packet(header, &self.out_buf[..encoded_bytes])?;
        self.sequence = self.sequence.saturating_add(1);
        Ok(())
    }

    fn finish(self: Box<Self>, sink: &mut dyn EncodedPacketSink) -> Result<()> {
        let header = self.make_header(
            EncodedPacketKind::EndOfStream,
            packet_timestamps(self.recording_start_us, self.recording_start_us, 0),
            false,
            0,
        );
        sink.write_eos(header)
    }

    fn metrics(&self) -> &EncodeMetrics {
        &self.metrics
    }

    fn record_dropped(&mut self) {
        self.metrics.dropped_frames = self.metrics.dropped_frames.saturating_add(1);
    }

    fn request_keyframe(&mut self) -> Result<()> {
        let ret = unsafe { x5_encoder_request_keyframe(self.encoder.0) };
        if ret != 0 {
            return Err(EncoderError::message(format!(
                "horizon-x5: IDR request failed: bsp_error={ret}"
            )));
        }
        Ok(())
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use rollio_types::messages::CameraFrameHeader;

    #[test]
    fn support_matrix_includes_mjpg_to_hardware_codecs_but_not_av1() {
        let backend = HorizonX5Backend;
        for codec in [ColorCodec::H264, ColorCodec::H265, ColorCodec::Mjpg] {
            assert!(backend.supports(codec, PixelFormat::Mjpeg));
        }
        assert!(!backend.supports(ColorCodec::Av1, PixelFormat::Mjpeg));
    }

    #[test]
    fn packet_timestamps_preserve_source_clock_and_use_relative_pts() {
        let recording_start_us = 1_785_663_651_000_000;
        let source_timestamp_us = recording_start_us + 33_333;
        assert_eq!(
            packet_timestamps(recording_start_us, source_timestamp_us, 42),
            PacketTimestamps {
                pts_us: 33_333,
                source_timestamp_us,
                source_frame_index: 42,
            }
        );
    }

    #[test]
    fn decoder_capacity_uses_larger_bound_and_aligns_to_1k() {
        unsafe {
            assert_eq!(
                x5_mjpeg_decoder_bitstream_capacity(640, 480, 100_000),
                921_600
            );
            assert_eq!(x5_mjpeg_decoder_bitstream_capacity(16, 16, 70_000), 136_192);
            assert_eq!(x5_mjpeg_decoder_bitstream_capacity(0, 480, 1), 0);
        }
    }

    #[test]
    fn annexb_keyframe_detection_handles_h264_idr_and_h265_irap() {
        let h264_idr = [0, 0, 0, 1, 0x67, 1, 0, 0, 1, 0x65, 2];
        let h264_p = [0, 0, 1, 0x41, 2];
        let h265_idr_w_radl = [0, 0, 0, 1, 19 << 1, 1, 2];
        let h265_cra = [0, 0, 1, 21 << 1, 1, 2];
        let h265_trail = [0, 0, 1, 1 << 1, 1, 2];
        unsafe {
            assert_eq!(
                x5_annexb_is_keyframe(X5_CODEC_H264, h264_idr.as_ptr(), h264_idr.len() as u32),
                1
            );
            assert_eq!(
                x5_annexb_is_keyframe(X5_CODEC_H264, h264_p.as_ptr(), h264_p.len() as u32),
                0
            );
            assert_eq!(
                x5_annexb_is_keyframe(
                    X5_CODEC_H265,
                    h265_idr_w_radl.as_ptr(),
                    h265_idr_w_radl.len() as u32
                ),
                1
            );
            assert_eq!(
                x5_annexb_is_keyframe(X5_CODEC_H265, h265_cra.as_ptr(), h265_cra.len() as u32),
                1
            );
            assert_eq!(
                x5_annexb_is_keyframe(X5_CODEC_H265, h265_trail.as_ptr(), h265_trail.len() as u32),
                0
            );
        }
    }

    #[test]
    fn nv12_copy_respects_source_and_destination_strides() {
        let src_y = [1, 2, 3, 9, 4, 5, 6, 9];
        let src_uv = [7, 8, 9, 9];
        let mut dst_y = [0u8; 10];
        let mut dst_uv = [0u8; 5];
        let ret = unsafe {
            x5_copy_nv12_planes(
                dst_y.as_mut_ptr(),
                dst_uv.as_mut_ptr(),
                5,
                5,
                src_y.as_ptr(),
                src_uv.as_ptr(),
                4,
                4,
                3,
                2,
            )
        };
        assert_eq!(ret, 0);
        assert_eq!(dst_y, [1, 2, 3, 0, 0, 4, 5, 6, 0, 0]);
        assert_eq!(dst_uv, [7, 8, 9, 0, 0]);
    }

    #[test]
    fn probe_reports_hardware_encode_and_mjpg_input() {
        let report = capability_report(true);
        for codec in [EncoderCodec::H264, EncoderCodec::H265, EncoderCodec::Mjpg] {
            let capability = report
                .codecs
                .iter()
                .find(|entry| {
                    entry.codec == codec && entry.direction == EncoderCapabilityDirection::Encode
                })
                .expect("encode capability");
            assert_eq!(
                capability.implementation,
                EncoderImplementationFamily::HorizonX5
            );
            assert_eq!(capability.backend, EncoderBackend::HorizonX5);
            assert!(capability.available);
            assert!(capability.pixel_formats.contains(&PixelFormat::Mjpeg));
        }
        assert!(!report
            .codecs
            .iter()
            .any(|entry| entry.codec == EncoderCodec::Av1));
    }

    #[test]
    fn source_plane_validation_rejects_short_payloads() {
        let err = source_planes(&[0; 8], PixelFormat::Nv12, 4, 4)
            .expect_err("short NV12 payload must fail");
        assert!(err.to_string().contains("too short"));
    }

    #[test]
    fn source_format_and_dimensions_cannot_change_mid_session() {
        let mut frame = OwnedFrame {
            header: CameraFrameHeader {
                timestamp_us: 1,
                width: 640,
                height: 480,
                pixel_format: PixelFormat::Mjpeg,
                frame_index: 2,
            },
            payload: Vec::new(),
        };
        validate_source_frame(PixelFormat::Mjpeg, 640, 480, &frame).expect("matching frame");

        frame.header.pixel_format = PixelFormat::Yuyv;
        assert!(validate_source_frame(PixelFormat::Mjpeg, 640, 480, &frame)
            .expect_err("format change")
            .to_string()
            .contains("format changed"));

        frame.header.pixel_format = PixelFormat::Mjpeg;
        frame.header.width = 320;
        assert!(validate_source_frame(PixelFormat::Mjpeg, 640, 480, &frame)
            .expect_err("dimension change")
            .to_string()
            .contains("dimensions changed"));
    }
}
