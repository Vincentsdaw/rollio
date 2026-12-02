mod common;

use clap::Parser;
use iceoryx2::prelude::*;
use std::time::{Duration, Instant, SystemTime, UNIX_EPOCH};

use common::{
    create_service, LatencyStats, DEFAULT_DURATION_SECS, DEFAULT_PAYLOAD_SIZE, DEFAULT_WARMUP_SECS,
    SERVICE_NAME,
};

#[derive(Parser, Debug)]
#[command(name = "iox2-perf-subscriber")]
#[command(about = "Subscribes to camera frames and measures iceoryx2 performance")]
struct Args {
    /// Duration in seconds (0 = infinite)
    #[arg(long, default_value_t = DEFAULT_DURATION_SECS)]
    duration: u64,

    /// Warmup period in seconds (stats discarded)
    #[arg(long, default_value_t = DEFAULT_WARMUP_SECS)]
    warmup: u64,

    /// Expected payload size (for service creation)
    #[arg(long, default_value_t = DEFAULT_PAYLOAD_SIZE)]
    payload_size: usize,

    /// Service name override
    #[arg(long, default_value = SERVICE_NAME)]
    service: String,
}

fn main() -> Result<(), Box<dyn std::error::Error>> {
    let args = Args::parse();

    eprintln!(
        "iox2-perf-subscriber: service={}, duration={}s, warmup={}s",
        args.service, args.duration, args.warmup,
    );

    let node = NodeBuilder::new().create::<ipc::Service>()?;
    let service = create_service(&node, &args.service, args.payload_size)?;
    let subscriber = service.subscriber_builder().create()?;

    let mut stats = LatencyStats::new();
    let start = Instant::now();
    let warmup_end = start + Duration::from_secs(args.warmup);
    let mut warmed_up = false;
    let mut measure_start = start;
    let mut last_status = Instant::now();
    let mut frames_since_status: u64 = 0;

    eprintln!("waiting for frames...");

    loop {
        if args.duration > 0 && start.elapsed().as_secs() >= args.duration + args.warmup {
            break;
        }

        while let Some(sample) = subscriber.receive()? {
            let now_us = SystemTime::now()
                .duration_since(UNIX_EPOCH)
                .unwrap_or_default()
                .as_micros() as u64;

            let header = sample.user_header();
            let latency_us = now_us.saturating_sub(header.timestamp_us) as f64;
            let payload_len = sample.payload().len();
            let seq = header.frame_index;

            let now = Instant::now();
            if !warmed_up && now >= warmup_end {
                warmed_up = true;
                measure_start = now;
                eprintln!("warmup complete, measuring...");
            }

            if warmed_up {
                stats.record(latency_us, payload_len, seq);
            }
            frames_since_status += 1;

            if now.duration_since(last_status) >= Duration::from_secs(1) {
                let fps =
                    frames_since_status as f64 / now.duration_since(last_status).as_secs_f64();
                eprintln!("  seq={seq}, latency={latency_us:.0}us, fps={fps:.1}");
                last_status = now;
                frames_since_status = 0;
            }
        }

        std::thread::sleep(Duration::from_micros(100));
    }

    let elapsed = measure_start.elapsed().as_secs_f64();
    stats.report(elapsed);
    Ok(())
}
