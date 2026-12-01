// Copyright (c) 2026 Contributors to the Eclipse Foundation
//
// See the NOTICE file(s) distributed with this work for additional
// information regarding copyright ownership.
//
// This program and the accompanying materials are made available under the
// terms of the Apache Software License 2.0 which is available at
// https://www.apache.org/licenses/LICENSE-2.0, or the MIT license
// which is available at https://opensource.org/licenses/MIT.
//
// SPDX-License-Identifier: Apache-2.0 OR MIT

use std::time::{Duration, Instant};

use clap::{Parser, Subcommand};
use iceoryx2::port::publisher::Publisher;
use iceoryx2::port::subscriber::Subscriber;
use iceoryx2::prelude::*;
use iceoryx2_services_discovery::service_discovery::{
    Config as DiscoveryConfig, Service as DiscoveryService,
};

const DEFAULT_BUFFER_SIZE: usize = 8192;
const DEFAULT_BORROWED_SAMPLES: usize = 512;

#[derive(Debug, Clone, Copy, Default, ZeroCopySend)]
#[repr(C)]
struct PerfHeader {
    seq: u64,
    sent_ns: u64,
}

#[derive(Parser, Debug)]
#[command(about = "iceoryx2 tunnel performance helper")]
struct Args {
    #[command(subcommand)]
    command: Command,
}

#[derive(Subcommand, Debug)]
enum Command {
    Discovery {
        #[arg(long, default_value_t = 1)]
        interval_ms: u64,
    },
    Server {
        #[arg(long)]
        service_prefix: String,
    },
    Client {
        #[arg(long)]
        service_prefix: String,

        #[arg(long, default_value_t = 1000)]
        messages: u64,

        #[arg(long, default_value_t = 64)]
        payload_size: usize,

        #[arg(long, default_value_t = 1)]
        window: usize,

        #[arg(long, default_value_t = 30)]
        timeout_secs: u64,

        #[arg(long, default_value_t = 1000)]
        start_delay_ms: u64,

        #[arg(long, default_value_t = 0)]
        send_interval_us: u64,
    },
}

fn main() -> Result<(), Box<dyn std::error::Error>> {
    set_log_level_from_env_or(LogLevel::Warn);

    let args = Args::parse();
    match args.command {
        Command::Discovery { interval_ms } => run_discovery(interval_ms),
        Command::Server { service_prefix } => run_server(&service_prefix),
        Command::Client {
            service_prefix,
            messages,
            payload_size,
            window,
            timeout_secs,
            start_delay_ms,
            send_interval_us,
        } => run_client(
            &service_prefix,
            messages,
            payload_size,
            window,
            Duration::from_secs(timeout_secs),
            Duration::from_millis(start_delay_ms),
            (send_interval_us > 0).then(|| Duration::from_micros(send_interval_us)),
        ),
    }
}

fn run_discovery(interval_ms: u64) -> Result<(), Box<dyn std::error::Error>> {
    let iceoryx_config = Config::default();
    let discovery_config = DiscoveryConfig {
        sync_on_initialization: true,
        include_internal: false,
        publish_events: true,
        max_subscribers: 8,
        max_buffer_size: 1024,
        max_borrrowed_samples: 128,
        history_size: 0,
        send_notifications: true,
        max_listeners: 8,
        enable_server: true,
        initial_max_slice_len: 256,
    };
    let mut discovery_service =
        DiscoveryService::<ipc::Service>::create(&discovery_config, &iceoryx_config)?;

    loop {
        discovery_service.spin(|_| {}, |_| {})?;
        std::thread::sleep(Duration::from_millis(interval_ms));
    }
}

fn run_server(service_prefix: &str) -> Result<(), Box<dyn std::error::Error>> {
    let node = NodeBuilder::new().create::<ipc::Service>()?;
    let ping_name = service_name(service_prefix, "ping")?;
    let pong_name = service_name(service_prefix, "pong")?;

    let ping_service = node
        .service_builder(&ping_name)
        .publish_subscribe::<[u8]>()
        .user_header::<PerfHeader>()
        .max_publishers(8)
        .max_subscribers(8)
        .subscriber_max_buffer_size(DEFAULT_BUFFER_SIZE)
        .subscriber_max_borrowed_samples(DEFAULT_BORROWED_SAMPLES)
        .open_or_create()?;
    let ping_subscriber = ping_service.subscriber_builder().create()?;

    let pong_service = node
        .service_builder(&pong_name)
        .publish_subscribe::<[u8]>()
        .user_header::<PerfHeader>()
        .max_publishers(8)
        .max_subscribers(8)
        .subscriber_max_buffer_size(DEFAULT_BUFFER_SIZE)
        .subscriber_max_borrowed_samples(DEFAULT_BORROWED_SAMPLES)
        .open_or_create()?;
    let pong_publisher = pong_service
        .publisher_builder()
        .initial_max_slice_len(4096)
        .allocation_strategy(AllocationStrategy::PowerOfTwo)
        .create()?;

    let waitset = WaitSetBuilder::new().create::<ipc::Service>()?;
    let ping_guard = waitset.attach_notification(&ping_subscriber)?;

    println!("server_ready service_prefix={service_prefix}");

    loop {
        let mut failed = None;
        waitset.wait_and_process_once(|id| {
            if id.has_event_from(&ping_guard) {
                if let Err(e) = echo_available(&ping_subscriber, &pong_publisher) {
                    failed = Some(e);
                    return CallbackProgression::Stop;
                }
            }
            CallbackProgression::Continue
        })?;

        if let Some(e) = failed {
            return Err(e);
        }
    }
}

fn echo_available(
    subscriber: &Subscriber<ipc::Service, [u8], PerfHeader>,
    publisher: &Publisher<ipc::Service, [u8], PerfHeader>,
) -> Result<(), Box<dyn std::error::Error>> {
    while let Some(sample) = subscriber.receive()? {
        let payload = sample.payload();
        let mut reply = publisher.loan_slice_uninit(payload.len())?;
        *reply.user_header_mut() = *sample.user_header();
        let reply = reply.write_from_fn(|i| payload[i]);
        reply.send()?;
    }
    Ok(())
}

fn run_client(
    service_prefix: &str,
    messages: u64,
    payload_size: usize,
    window: usize,
    timeout: Duration,
    start_delay: Duration,
    send_interval: Option<Duration>,
) -> Result<(), Box<dyn std::error::Error>> {
    let node = NodeBuilder::new().create::<ipc::Service>()?;
    let ping_name = service_name(service_prefix, "ping")?;
    let pong_name = service_name(service_prefix, "pong")?;

    let ping_service = node
        .service_builder(&ping_name)
        .publish_subscribe::<[u8]>()
        .user_header::<PerfHeader>()
        .max_publishers(8)
        .max_subscribers(8)
        .subscriber_max_buffer_size(DEFAULT_BUFFER_SIZE)
        .subscriber_max_borrowed_samples(DEFAULT_BORROWED_SAMPLES)
        .open_or_create()?;
    let ping_publisher = ping_service
        .publisher_builder()
        .initial_max_slice_len(payload_size)
        .allocation_strategy(AllocationStrategy::PowerOfTwo)
        .create()?;

    let pong_service = node
        .service_builder(&pong_name)
        .publish_subscribe::<[u8]>()
        .user_header::<PerfHeader>()
        .max_publishers(8)
        .max_subscribers(8)
        .subscriber_max_buffer_size(DEFAULT_BUFFER_SIZE)
        .subscriber_max_borrowed_samples(DEFAULT_BORROWED_SAMPLES)
        .open_or_create()?;
    let pong_subscriber = pong_service.subscriber_builder().create()?;

    let waitset = WaitSetBuilder::new().create::<ipc::Service>()?;
    let pong_guard = waitset.attach_notification(&pong_subscriber)?;

    std::thread::sleep(start_delay);

    let mut sent = 0;
    let mut received = 0;
    let mut rtts = Vec::with_capacity(messages as usize);
    let mut send_times = vec![None; messages as usize];
    let start = Instant::now();
    let deadline = start + timeout;
    let mut next_send_at = start;

    if let Some(interval) = send_interval {
        send_due(
            &ping_publisher,
            payload_size,
            messages,
            window,
            &mut sent,
            received,
            &mut send_times,
            start,
            &mut next_send_at,
            interval,
        )?;
    } else {
        send_until_window_full(
            &ping_publisher,
            payload_size,
            messages,
            window,
            &mut sent,
            received,
            &mut send_times,
            start,
        )?;
    }

    while received < messages {
        if Instant::now() >= deadline {
            return Err(format!(
                "timed out after {:?}: sent={sent} received={received} messages={messages}",
                timeout
            )
            .into());
        }

        let wait_timeout = if send_interval.is_some() && sent < messages {
            let now = Instant::now();
            next_send_at
                .saturating_duration_since(now)
                .min(Duration::from_millis(100))
        } else {
            Duration::from_millis(100)
        };

        let mut failed = None;
        waitset.wait_and_process_once_with_timeout(
            |id| {
                if id.has_event_from(&pong_guard) {
                    if let Err(e) = drain_replies(
                        &pong_subscriber,
                        &mut received,
                        &mut rtts,
                        &mut send_times,
                        start,
                    ) {
                        failed = Some(e);
                        return CallbackProgression::Stop;
                    }
                }
                CallbackProgression::Continue
            },
            wait_timeout,
        )?;

        if let Some(e) = failed {
            return Err(e);
        }

        if let Some(interval) = send_interval {
            send_due(
                &ping_publisher,
                payload_size,
                messages,
                window,
                &mut sent,
                received,
                &mut send_times,
                start,
                &mut next_send_at,
                interval,
            )?;
        } else {
            send_until_window_full(
                &ping_publisher,
                payload_size,
                messages,
                window,
                &mut sent,
                received,
                &mut send_times,
                start,
            )?;
        }
    }

    let elapsed = start.elapsed();
    rtts.sort_unstable();

    let logical_mib = (messages as f64 * payload_size as f64) / (1024.0 * 1024.0);
    let seconds = elapsed.as_secs_f64();
    println!("result service_prefix={service_prefix}");
    println!("messages={messages}");
    println!("payload_size_bytes={payload_size}");
    println!("window={window}");
    println!(
        "send_interval_us={}",
        send_interval.map_or(0, |value| value.as_micros())
    );
    println!("elapsed_ms={:.3}", seconds * 1000.0);
    println!("messages_per_second={:.3}", messages as f64 / seconds);
    println!(
        "one_way_payload_mib_per_second={:.3}",
        logical_mib / seconds
    );
    println!(
        "aggregate_echo_payload_mib_per_second={:.3}",
        2.0 * logical_mib / seconds
    );
    println!("rtt_min_us={:.3}", ns_to_us(*rtts.first().unwrap_or(&0)));
    println!("rtt_p50_us={:.3}", ns_to_us(percentile(&rtts, 50.0)));
    println!("rtt_p95_us={:.3}", ns_to_us(percentile(&rtts, 95.0)));
    println!("rtt_p99_us={:.3}", ns_to_us(percentile(&rtts, 99.0)));
    println!("rtt_max_us={:.3}", ns_to_us(*rtts.last().unwrap_or(&0)));

    Ok(())
}

fn send_until_window_full(
    publisher: &Publisher<ipc::Service, [u8], PerfHeader>,
    payload_size: usize,
    messages: u64,
    window: usize,
    sent: &mut u64,
    received: u64,
    send_times: &mut [Option<u64>],
    start: Instant,
) -> Result<(), Box<dyn std::error::Error>> {
    while *sent < messages && (*sent - received) < window as u64 {
        send_one(publisher, payload_size, sent, send_times, start)?;
    }

    Ok(())
}

fn send_due(
    publisher: &Publisher<ipc::Service, [u8], PerfHeader>,
    payload_size: usize,
    messages: u64,
    window: usize,
    sent: &mut u64,
    received: u64,
    send_times: &mut [Option<u64>],
    start: Instant,
    next_send_at: &mut Instant,
    interval: Duration,
) -> Result<(), Box<dyn std::error::Error>> {
    let now = Instant::now();
    while *sent < messages && (*sent - received) < window as u64 && now >= *next_send_at {
        send_one(publisher, payload_size, sent, send_times, start)?;
        *next_send_at += interval;
    }

    Ok(())
}

fn send_one(
    publisher: &Publisher<ipc::Service, [u8], PerfHeader>,
    payload_size: usize,
    sent: &mut u64,
    send_times: &mut [Option<u64>],
    start: Instant,
) -> Result<(), Box<dyn std::error::Error>> {
    let seq = *sent;
    let sent_ns = start.elapsed().as_nanos() as u64;
    let mut sample = publisher.loan_slice_uninit(payload_size)?;
    *sample.user_header_mut() = PerfHeader { seq, sent_ns };
    let sample = sample.write_from_fn(|i| (seq as u8).wrapping_add(i as u8));
    sample.send()?;
    send_times[seq as usize] = Some(sent_ns);
    *sent += 1;

    Ok(())
}

fn drain_replies(
    subscriber: &Subscriber<ipc::Service, [u8], PerfHeader>,
    received: &mut u64,
    rtts: &mut Vec<u64>,
    send_times: &mut [Option<u64>],
    start: Instant,
) -> Result<(), Box<dyn std::error::Error>> {
    while let Some(sample) = subscriber.receive()? {
        let header = *sample.user_header();
        let seq = header.seq as usize;
        if seq >= send_times.len() {
            return Err(format!("received out-of-range seq {}", header.seq).into());
        }

        let sent_ns = send_times[seq].take().ok_or_else(|| {
            format!(
                "received duplicate or unsent seq {} with payload size {}",
                header.seq,
                sample.payload().len()
            )
        })?;

        let now_ns = start.elapsed().as_nanos() as u64;
        rtts.push(now_ns.saturating_sub(sent_ns));
        *received += 1;
    }

    Ok(())
}

fn service_name(
    service_prefix: &str,
    suffix: &str,
) -> Result<ServiceName, Box<dyn std::error::Error>> {
    let name = format!("{service_prefix}/{suffix}");
    Ok(name.as_str().try_into()?)
}

fn percentile(values: &[u64], percentile: f64) -> u64 {
    if values.is_empty() {
        return 0;
    }
    let rank = (percentile / 100.0) * (values.len().saturating_sub(1) as f64);
    values[rank.round() as usize]
}

fn ns_to_us(value: u64) -> f64 {
    value as f64 / 1000.0
}
