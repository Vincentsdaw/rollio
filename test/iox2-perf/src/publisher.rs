mod common;

use clap::Parser;
use iceoryx2::prelude::*;
use rollio_types::messages::{CameraFrameHeader, PixelFormat};
use std::time::{Duration, Instant, SystemTime, UNIX_EPOCH};

use common::{
    create_service, DEFAULT_DURATION_SECS, DEFAULT_FPS, DEFAULT_HEIGHT, DEFAULT_PAYLOAD_SIZE,
    DEFAULT_WIDTH, SERVICE_NAME,
};

#[derive(Parser, Debug)]
#[command(name = "iox2-perf-publisher")]
#[command(about = "Publishes simulated camera frames for iceoryx2 performance testing")]
struct Args {
    #[arg(long, default_value_t = DEFAULT_FPS)]
    fps: u32,

    #[arg(long, default_value_t = DEFAULT_WIDTH)]
    width: u32,

    #[arg(long, default_value_t = DEFAULT_HEIGHT)]
    height: u32,

    /// Payload size in bytes (overrides width*height*bpp if set)
    #[arg(long)]
    payload_size: Option<usize>,

    /// Duration in seconds (0 = infinite)
    #[arg(long, default_value_t = DEFAULT_DURATION_SECS)]
    duration: u64,

    /// Service name override
    #[arg(long, default_value = SERVICE_NAME)]
    service: String,
}

fn main() -> Result<(), Box<dyn std::error::Error>> {
    let args = Args::parse();
    let payload_size = args.payload_size.unwrap_or(DEFAULT_PAYLOAD_SIZE);
    let frame_duration = Duration::from_secs_f64(1.0 / args.fps as f64);

    eprintln!(
        "iox2-perf-publisher: service={}, fps={}, payload={}B, duration={}s",
        args.service, args.fps, payload_size, args.duration,
    );

    let node = NodeBuilder::new().create::<ipc::Service>()?;
    let service = create_service(&node, &args.service, payload_size)?;

    let publisher = service
        .publisher_builder()
        .initial_max_slice_len(payload_size)
        .allocation_strategy(AllocationStrategy::PowerOfTwo)
        .create()?;

    let frame_buf = vec![0xABu8; payload_size];
    let start = Instant::now();
    let mut frame_index: u64 = 0;
    let mut next_frame_time = Instant::now();

    eprintln!("publishing...");

    loop {
        if args.duration > 0 && start.elapsed().as_secs() >= args.duration {
            break;
        }

        let timestamp_us = SystemTime::now()
            .duration_since(UNIX_EPOCH)
            .unwrap_or_default()
            .as_micros() as u64;

        let mut sample = publisher.loan_slice_uninit(payload_size)?;
        *sample.user_header_mut() = CameraFrameHeader {
            timestamp_us,
            width: args.width,
            height: args.height,
            pixel_format: PixelFormat::Rgb24,
            frame_index,
        };
        let sample = sample.write_from_slice(&frame_buf);
        sample.send()?;

        frame_index += 1;
        next_frame_time += frame_duration;
        let now = Instant::now();
        if next_frame_time > now {
            std::thread::sleep(next_frame_time - now);
        } else {
            next_frame_time = now;
        }
    }

    eprintln!("done. published {frame_index} frames.");
    Ok(())
}
