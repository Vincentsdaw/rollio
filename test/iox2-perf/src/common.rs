#![allow(dead_code)]

use iceoryx2::prelude::*;
use rollio_types::messages::CameraFrameHeader;

pub const SERVICE_NAME: &str = "perf/camera/frames";
pub const DEFAULT_WIDTH: u32 = 640;
pub const DEFAULT_HEIGHT: u32 = 480;
pub const DEFAULT_FPS: u32 = 30;
pub const DEFAULT_PAYLOAD_SIZE: usize = 40_000;
pub const DEFAULT_DURATION_SECS: u64 = 10;
pub const DEFAULT_WARMUP_SECS: u64 = 2;
pub const BUFFER_SIZE: usize = 1024;
pub const MAX_PUBLISHERS: usize = 16;
pub const MAX_SUBSCRIBERS: usize = 16;
pub const MAX_NODES: usize = 16;

pub type PerfService = iceoryx2::service::ipc::Service;

pub fn create_service(
    node: &Node<PerfService>,
    service_name: &str,
    _payload_size: usize,
) -> Result<
    iceoryx2::service::port_factory::publish_subscribe::PortFactory<
        PerfService,
        [u8],
        CameraFrameHeader,
    >,
    Box<dyn std::error::Error>,
> {
    let name: ServiceName = service_name.try_into()?;
    let service = node
        .service_builder(&name)
        .publish_subscribe::<[u8]>()
        .user_header::<CameraFrameHeader>()
        .max_publishers(MAX_PUBLISHERS)
        .max_subscribers(MAX_SUBSCRIBERS)
        .max_nodes(MAX_NODES)
        .history_size(0)
        .subscriber_max_buffer_size(BUFFER_SIZE)
        .enable_safe_overflow(true)
        .open_or_create()?;
    Ok(service)
}

pub struct LatencyStats {
    samples: Vec<f64>,
    total_bytes: u64,
    dropped_frames: u64,
    last_seq: Option<u64>,
}

impl LatencyStats {
    pub fn new() -> Self {
        Self {
            samples: Vec::with_capacity(65536),
            total_bytes: 0,
            dropped_frames: 0,
            last_seq: None,
        }
    }

    pub fn record(&mut self, latency_us: f64, payload_bytes: usize, seq: u64) {
        self.samples.push(latency_us);
        self.total_bytes += payload_bytes as u64;
        if let Some(last) = self.last_seq {
            let gap = seq.saturating_sub(last + 1);
            self.dropped_frames += gap;
        }
        self.last_seq = Some(seq);
    }

    pub fn report(&mut self, elapsed_secs: f64) {
        if self.samples.is_empty() {
            eprintln!("No samples collected.");
            return;
        }
        self.samples.sort_by(|a, b| a.partial_cmp(b).unwrap());
        let n = self.samples.len();
        let min = self.samples[0];
        let max = self.samples[n - 1];
        let avg: f64 = self.samples.iter().sum::<f64>() / n as f64;
        let p50 = self.samples[n * 50 / 100];
        let p95 = self.samples[n * 95 / 100];
        let p99 = self.samples[n * 99 / 100];
        let fps = n as f64 / elapsed_secs;
        let mbps = (self.total_bytes as f64 * 8.0) / (elapsed_secs * 1_000_000.0);

        println!("--- Performance Report ---");
        println!("Frames received: {n}");
        println!("Frames dropped:  {}", self.dropped_frames);
        println!("Duration:        {elapsed_secs:.2} s");
        println!("Throughput:      {fps:.1} fps, {mbps:.2} Mbps");
        println!("Latency (us):    min={min:.0} avg={avg:.0} p50={p50:.0} p95={p95:.0} p99={p99:.0} max={max:.0}");
    }
}
