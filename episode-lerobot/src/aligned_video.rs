//! Decode selected source frames and encode an exact i/fps training timeline.
//! Selection is supplied by alignment.rs; no independent per-camera reset.
use ffmpeg_next as ffmpeg;
use serde::{Deserialize, Serialize};
use std::{error::Error, path::Path};

#[derive(Debug, Clone, Serialize, Deserialize)]
pub(crate) struct SourceFrame {
    pub pts_us: i64,
    pub packet_pts_us: Option<i64>,
    pub timestamp_us: u64,
    pub source_frame_index: Option<u64>,
}

fn drain_frames(
    decoder: &mut ffmpeg::decoder::Video,
    visit: &mut impl FnMut(&ffmpeg::frame::Video) -> Result<(), Box<dyn Error>>,
) -> Result<(), Box<dyn Error>> {
    let mut frame = ffmpeg::frame::Video::empty();
    loop {
        match decoder.receive_frame(&mut frame) {
            Ok(()) => visit(&frame)?,
            Err(ffmpeg::Error::Eof) => return Ok(()),
            Err(ffmpeg::Error::Other { errno }) if errno == ffmpeg::error::EAGAIN => return Ok(()),
            Err(error) => return Err(error.into()),
        }
    }
}

fn decode(
    path: &Path,
    mut visit: impl FnMut(&ffmpeg::frame::Video, i64) -> Result<(), Box<dyn Error>>,
) -> Result<(), Box<dyn Error>> {
    ffmpeg::init()?;
    let mut input = ffmpeg::format::input(path)?;
    let stream = input
        .streams()
        .best(ffmpeg::media::Type::Video)
        .ok_or("missing video stream")?;
    let index = stream.index();
    let tb = stream.time_base();
    let mut decoder = ffmpeg::codec::context::Context::from_parameters(stream.parameters())?
        .decoder()
        .video()?;
    let mut consume = |frame: &ffmpeg::frame::Video| {
        let pts = frame
            .timestamp()
            .or(frame.pts())
            .ok_or("decoded frame has no timestamp")?;
        let us = (pts as f64 * f64::from(tb) * 1e6).round() as i64;
        visit(frame, us)
    };
    for (stream, packet) in input.packets() {
        if stream.index() == index {
            decoder.send_packet(&packet)?;
            drain_frames(&mut decoder, &mut consume)?;
        }
    }
    decoder.send_eof()?;
    drain_frames(&mut decoder, &mut consume)
}

/// Read actual decoded PTS; mapping to capture timestamps is done by the caller.
pub(crate) fn timestamps(path: &Path) -> Result<Vec<i64>, Box<dyn Error>> {
    let mut times = Vec::new();
    decode(path, |_, pts| {
        times.push(pts);
        Ok(())
    })?;
    if times.is_empty() || times.windows(2).any(|w| w[0] >= w[1]) {
        return Err("video timestamps must be nonempty and strictly increasing".into());
    }
    Ok(times)
}

pub(crate) fn write(
    source: &Path,
    target: &Path,
    frames: &[SourceFrame],
    selected: &[usize],
    fps: u32,
    width: u32,
    height: u32,
) -> Result<(), Box<dyn Error>> {
    if selected.is_empty() || selected.windows(2).any(|w| w[0] > w[1]) {
        return Err("video selection must be nonempty and monotonic".into());
    }
    std::fs::create_dir_all(target.parent().ok_or("video path has no parent")?)?;
    let codec =
        ffmpeg::encoder::find_by_name("libx264").ok_or("aligned export requires libx264")?;
    let mut output = ffmpeg::format::output(target)?;
    let global_header = output
        .format()
        .flags()
        .contains(ffmpeg::format::flag::Flags::GLOBAL_HEADER);
    let mut encoder = ffmpeg::codec::context::Context::new_with_codec(codec)
        .encoder()
        .video()?;
    encoder.set_width(width);
    encoder.set_height(height);
    encoder.set_format(ffmpeg::format::Pixel::YUV420P);
    encoder.set_time_base(ffmpeg::Rational(1, fps as i32));
    encoder.set_frame_rate(Some(ffmpeg::Rational(fps as i32, 1)));
    encoder.set_max_b_frames(0);
    if global_header {
        encoder.set_flags(ffmpeg::codec::flag::Flags::GLOBAL_HEADER);
    }
    let mut options = ffmpeg::Dictionary::new();
    options.set("preset", "veryfast");
    options.set("crf", "18");
    options.set("threads", "2");
    let mut encoder = encoder.open_as_with(codec, options)?;
    {
        let mut stream = output.add_stream(codec)?;
        stream.set_parameters(&encoder);
        stream.set_time_base(ffmpeg::Rational(1, fps as i32));
        stream.set_rate(ffmpeg::Rational(fps as i32, 1));
    }
    output.write_header()?;
    let output_tb = output.stream(0).ok_or("missing output stream")?.time_base();
    let mut scaler: Option<ffmpeg::software::scaling::context::Context> = None;
    let mut source_index = 0;
    let mut row = 0;
    decode(source, |decoded, pts| {
        if frames.get(source_index).map(|f| f.pts_us) != Some(pts) {
            return Err("decoded video changed between alignment and export".into());
        }
        if decoded.width() != width || decoded.height() != height {
            return Err("decoded dimensions disagree with configured camera profile".into());
        }
        if row < selected.len() && selected[row] == source_index {
            if scaler.is_none() {
                scaler = Some(ffmpeg::software::scaling::context::Context::get(
                    decoded.format(),
                    width,
                    height,
                    ffmpeg::format::Pixel::YUV420P,
                    width,
                    height,
                    ffmpeg::software::scaling::flag::Flags::BILINEAR,
                )?);
            }
            let mut image = ffmpeg::frame::Video::empty();
            scaler.as_mut().unwrap().run(decoded, &mut image)?;
            image.set_kind(ffmpeg::picture::Type::None);
            while row < selected.len() && selected[row] == source_index {
                image.set_pts(Some(row as i64));
                encoder.send_frame(&image)?;
                drain_packets(&mut encoder, &mut output, fps, output_tb)?;
                row += 1;
            }
        }
        source_index += 1;
        Ok(())
    })?;
    if row != selected.len() || source_index != frames.len() {
        return Err("video frame count does not match alignment plan".into());
    }
    encoder.send_eof()?;
    drain_packets(&mut encoder, &mut output, fps, output_tb)?;
    output.write_trailer()?;
    // Validate the final container, not just the intended encoder timestamps.
    let exported = timestamps(target)?;
    if exported.len() != selected.len()
        || exported
            .iter()
            .enumerate()
            .any(|(i, &us)| (us as f64 / 1e6 - i as f64 / fps as f64).abs() > 0.000_1)
    {
        return Err("training video failed frame count / 0.1ms PTS validation".into());
    }
    Ok(())
}

fn drain_packets(
    encoder: &mut ffmpeg::encoder::Video,
    output: &mut ffmpeg::format::context::Output,
    fps: u32,
    output_tb: ffmpeg::Rational,
) -> Result<(), Box<dyn Error>> {
    let mut packet = ffmpeg::Packet::empty();
    loop {
        match encoder.receive_packet(&mut packet) {
            Ok(()) => {
                packet.set_stream(0);
                packet.set_duration(1);
                packet.rescale_ts(ffmpeg::Rational(1, fps as i32), output_tb);
                packet.write_interleaved(output)?;
            }
            Err(ffmpeg::Error::Eof) => return Ok(()),
            Err(ffmpeg::Error::Other { errno }) if errno == ffmpeg::error::EAGAIN => return Ok(()),
            Err(error) => return Err(error.into()),
        }
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    #[test]
    fn selected_pixels_survive_dropping_and_repeating_frames() {
        let source = crate::muxer::ffmpeg_video::tests::build_annex_b_h264_stream()
            .unwrap()
            .unwrap();
        let dir =
            std::env::temp_dir().join(format!("rollio-selected-pixels-{}", std::process::id()));
        std::fs::create_dir_all(&dir).unwrap();
        let raw = dir.join("source.mp4");
        let target = dir.join("training.mp4");
        crate::muxer::ffmpeg_video::write_stream(&raw, &source).unwrap();
        let frames = timestamps(&raw)
            .unwrap()
            .into_iter()
            .map(|pts_us| SourceFrame {
                pts_us,
                packet_pts_us: Some(pts_us),
                timestamp_us: pts_us as u64,
                source_frame_index: None,
            })
            .collect::<Vec<_>>();
        write(&raw, &target, &frames, &[0, 0, 2], 30, 64, 48).unwrap();
        fn luma_means(path: &Path) -> Vec<f64> {
            let mut means = Vec::new();
            decode(path, |f, _| {
                let sum: u64 = (0..f.height() as usize)
                    .flat_map(|y| &f.data(0)[y * f.stride(0)..y * f.stride(0) + f.width() as usize])
                    .map(|&x| u64::from(x))
                    .sum();
                means.push(sum as f64 / (f.width() * f.height()) as f64);
                Ok(())
            })
            .unwrap();
            means
        }
        let original = luma_means(&raw);
        let exported = luma_means(&target);
        for (i, source) in [0, 0, 2].into_iter().enumerate() {
            assert!((exported[i] - original[source]).abs() < 2.0);
        }
        assert!(
            (exported[0] - exported[2]).abs() > 5.0,
            "must not accidentally repeat one frame throughout"
        );
        std::fs::remove_dir_all(dir).unwrap();
    }
}
