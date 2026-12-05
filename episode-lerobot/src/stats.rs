//! Dataset statistics from the actual staged rows and decoded RGB video.
use crate::dataset::{observation_key, EpisodeAssemblyInput};
use crate::lerobot::{build_episode_rows, staged_video_relative_path};
use rollio_types::config::AssemblerRuntimeConfigV2;
use serde_json::{json, Value};
use std::{collections::BTreeMap, error::Error, fs, path::Path};

struct Moments {
    n: u64,
    min: Vec<f64>,
    max: Vec<f64>,
    mean: Vec<f64>,
    m2: Vec<f64>,
}
impl Moments {
    fn new(width: usize) -> Self {
        Self {
            n: 0,
            min: vec![f64::INFINITY; width],
            max: vec![f64::NEG_INFINITY; width],
            mean: vec![0.; width],
            m2: vec![0.; width],
        }
    }
    fn add(&mut self, values: &[f64]) {
        self.n += 1;
        for (i, &x) in values.iter().enumerate() {
            self.min[i] = self.min[i].min(x);
            self.max[i] = self.max[i].max(x);
            let d = x - self.mean[i];
            self.mean[i] += d / self.n as f64;
            self.m2[i] += d * (x - self.mean[i]);
        }
    }
    fn value(&self, images: Option<u64>) -> Value {
        let shape = |v: Vec<f64>| -> Value {
            if images.is_some() {
                json!(v.iter().map(|x| vec![vec![x]]).collect::<Vec<_>>())
            } else {
                json!(v)
            }
        };
        json!({"min":shape(self.min.clone()),"max":shape(self.max.clone()),"mean":shape(self.mean.clone()),
            "std":shape(self.m2.iter().map(|x| (x / self.n.max(1) as f64).sqrt()).collect()),"count":[images.unwrap_or(self.n)]})
    }
}

pub(crate) fn write(
    root: &Path,
    config: &AssemblerRuntimeConfigV2,
    episode: &EpisodeAssemblyInput,
) -> Result<(), Box<dyn Error>> {
    let started = std::time::Instant::now();
    eprintln!(
        "rollio-episode-lerobot: statistics episode={} building robot rows",
        episode.episode_index
    );
    let rows = build_episode_rows(config, episode);
    let mut stats = BTreeMap::new();
    let mut add = |key: &str, values: &[Vec<f64>]| {
        let mut moments = Moments::new(values.first().map_or(0, Vec::len));
        for row in values {
            moments.add(row);
        }
        stats.insert(key.to_owned(), moments.value(None));
    };
    add("action", &rows.action_rows);
    if config.lerobot.is_some() {
        add(
            "observation.state",
            &crate::lerobot::training_state_rows(config, &rows),
        );
    }
    for observation in &config.observations {
        let key = observation_key(&observation.channel_id, observation.state_kind);
        let feature = format!(
            "observation.state.{}.{}",
            crate::dataset::sanitize_component(&observation.channel_id),
            observation.state_kind.topic_suffix()
        );
        add(&feature, &rows.observation_columns[&key]);
    }
    for (key, values) in [
        ("frame_index", &rows.frame_indices),
        ("episode_index", &rows.episode_indices),
        ("task_index", &rows.task_indices),
        ("global_index", &rows.global_indices),
        ("index", &rows.global_indices),
    ] {
        add(
            key,
            &values.iter().map(|v| vec![*v as f64]).collect::<Vec<_>>(),
        );
    }
    add(
        "timestamp",
        &rows
            .timestamps_s
            .iter()
            .map(|v| vec![*v])
            .collect::<Vec<_>>(),
    );
    add(
        "done",
        &rows
            .done_flags
            .iter()
            .map(|v| vec![u8::from(*v) as f64])
            .collect::<Vec<_>>(),
    );
    for camera in &config.cameras {
        if camera.container().extension() == "rvl" {
            continue;
        }
        let path = root.join(staged_video_relative_path(
            episode.episode_index,
            config.chunk_size,
            &camera.channel_id,
            camera.container().extension(),
        ));
        stats.insert(
            format!(
                "observation.images.{}",
                crate::dataset::sanitize_component(&camera.channel_id)
            ),
            video_stats(&path)?,
        );
    }
    fs::write(
        root.join("meta/episodes_stats.jsonl"),
        format!(
            "{}\n",
            json!({"episode_index":episode.episode_index,"stats":stats})
        ),
    )?;
    eprintln!(
        "rollio-episode-lerobot: statistics episode={} complete elapsed={:.2}s",
        episode.episode_index,
        started.elapsed().as_secs_f64()
    );
    Ok(())
}

// Integer accumulation avoids one allocation and three Welford updates per pixel.
// Pixel values are exact u8 samples; normalize only the final channel statistics.
struct RgbMoments {
    pixels: u64,
    min: [u8; 3],
    max: [u8; 3],
    sum: [u64; 3],
    sum_sq: [u64; 3],
}
impl RgbMoments {
    fn new() -> Self {
        Self {
            pixels: 0,
            min: [255; 3],
            max: [0; 3],
            sum: [0; 3],
            sum_sq: [0; 3],
        }
    }
    fn add_image(&mut self, data: &[u8], stride: usize, width: usize, height: usize) {
        for y in 0..height {
            for pixel in data[y * stride..y * stride + width * 3].chunks_exact(3) {
                for (channel, &value) in pixel.iter().enumerate() {
                    self.min[channel] = self.min[channel].min(value);
                    self.max[channel] = self.max[channel].max(value);
                    self.sum[channel] += u64::from(value);
                    self.sum_sq[channel] += u64::from(value) * u64::from(value);
                }
                self.pixels += 1;
            }
        }
    }
    fn value(&self, frames: u64) -> Value {
        let mut moments = Moments::new(3);
        moments.n = self.pixels;
        for channel in 0..3 {
            let mean = self.sum[channel] as f64 / self.pixels.max(1) as f64;
            let variance =
                (self.sum_sq[channel] as f64 / self.pixels.max(1) as f64 - mean * mean).max(0.);
            moments.min[channel] = f64::from(self.min[channel]) / 255.;
            moments.max[channel] = f64::from(self.max[channel]) / 255.;
            moments.mean[channel] = mean / 255.;
            moments.m2[channel] = variance / (255. * 255.) * self.pixels as f64;
        }
        moments.value(Some(frames))
    }
}

fn video_stats(path: &Path) -> Result<Value, Box<dyn Error>> {
    use ffmpeg_next as ffmpeg;
    let started = std::time::Instant::now();
    eprintln!(
        "rollio-episode-lerobot: video statistics start path={}",
        path.display()
    );
    let mut last_progress = started;
    let mut input = ffmpeg::format::input(path)?;
    let stream = input
        .streams()
        .best(ffmpeg::media::Type::Video)
        .ok_or("missing video stream")?;
    let index = stream.index();
    let mut decoder = ffmpeg::codec::context::Context::from_parameters(stream.parameters())?
        .decoder()
        .video()?;
    let mut scaler = ffmpeg::software::scaling::context::Context::get(
        decoder.format(),
        decoder.width(),
        decoder.height(),
        ffmpeg::format::Pixel::RGB24,
        64,
        48,
        ffmpeg::software::scaling::flag::Flags::BILINEAR,
    )?;
    let mut moments = RgbMoments::new();
    let mut frames = 0;
    let mut drain = |decoder: &mut ffmpeg::decoder::Video| -> Result<(), Box<dyn Error>> {
        let mut decoded = ffmpeg::util::frame::Video::empty();
        loop {
            match decoder.receive_frame(&mut decoded) {
                Ok(()) => {}
                Err(ffmpeg::Error::Eof) => break,
                Err(ffmpeg::Error::Other { errno }) if errno == ffmpeg::error::EAGAIN => break,
                Err(error) => return Err(error.into()),
            }
            let mut rgb = ffmpeg::util::frame::Video::empty();
            scaler.run(&decoded, &mut rgb)?;
            moments.add_image(rgb.data(0), rgb.stride(0), 64, 48);
            frames += 1;
            if last_progress.elapsed() >= std::time::Duration::from_secs(5) {
                eprintln!("rollio-episode-lerobot: video statistics path={} frames={frames} elapsed={:.2}s", path.display(), started.elapsed().as_secs_f64());
                last_progress = std::time::Instant::now();
            }
        }
        Ok(())
    };
    for (stream, packet) in input.packets() {
        if stream.index() == index {
            decoder.send_packet(&packet)?;
            drain(&mut decoder)?;
        }
    }
    decoder.send_eof()?;
    drain(&mut decoder)?;
    if frames == 0 {
        return Err("video contains no decodable frames".into());
    }
    eprintln!(
        "rollio-episode-lerobot: video statistics complete path={} frames={frames} elapsed={:.2}s",
        path.display(),
        started.elapsed().as_secs_f64()
    );
    Ok(moments.value(frames))
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn rgb_statistics_match_reference_with_padding_and_multiple_frames() {
        let mut reference = Moments::new(3);
        let mut fast = RgbMoments::new();
        for frame in 0..5 {
            let mut bytes = vec![231; 24 * 4];
            for y in 0..4 {
                for x in 0..7 {
                    for c in 0..3 {
                        bytes[y * 24 + x * 3 + c] =
                            ((x * 39 + y * 21 + c * 81 + frame * 13) % 256) as u8;
                    }
                    let p = &bytes[y * 24 + x * 3..y * 24 + x * 3 + 3];
                    reference.add(&[
                        f64::from(p[0]) / 255.,
                        f64::from(p[1]) / 255.,
                        f64::from(p[2]) / 255.,
                    ]);
                }
            }
            fast.add_image(&bytes, 24, 7, 4);
        }
        let expected = reference.value(Some(5));
        let actual = fast.value(5);
        assert_eq!(actual["count"], expected["count"]);
        for key in ["min", "max", "mean", "std"] {
            for c in 0..3 {
                assert!(
                    (actual[key][c][0][0].as_f64().unwrap()
                        - expected[key][c][0][0].as_f64().unwrap())
                    .abs()
                        < 1e-12,
                    "{key} channel {c}"
                );
            }
        }
        let mut constant = RgbMoments::new();
        constant.add_image(&[128; 18], 9, 3, 2);
        assert_eq!(constant.value(1)["std"], json!([[[0.]], [[0.]], [[0.]]]));
    }

    #[test]
    #[ignore = "offline diagnostic; set ROLLIO_STATS_VIDEO to a saved video"]
    fn saved_video_statistics() {
        let path = std::env::var("ROLLIO_STATS_VIDEO").expect("ROLLIO_STATS_VIDEO");
        let started = std::time::Instant::now();
        let value = video_stats(Path::new(&path)).unwrap();
        eprintln!("video_stats elapsed={:?} value={value}", started.elapsed());
    }
}
