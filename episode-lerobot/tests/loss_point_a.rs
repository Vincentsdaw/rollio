//! Loss-point-A regression: verify the bumped iceoryx2 ring depth
//! actually buffers 250 Hz state samples while the consumer is stalled.
//!
//! This is the integration-level proof that Phase 6a + Phase 6b together
//! eliminate the silent-overwrite window we measured before the fix:
//!
//! * Producer publishes ~250 samples into a `JointVector15` service opened
//!   with `STATE_BUFFER = 1024` (matching the helpers used by every robot
//!   driver and LeRobot staging).
//! * Consumer, running in another thread, sleeps for 1 second to mimic
//!   `stage_episode` blocking the main loop, then drains the subscriber.
//!
//! With the iceoryx2 default `subscriber_max_buffer_size = 2`, we would
//! see at most 2 samples after the sleep. With 1024 we expect to see all
//! 250.
//!
//! iceoryx2 IPC tests in this repo take a process-wide guard so parallel
//! `cargo test` workers do not contend on the shared-memory backplane.

use iceoryx2::port::update_connections::UpdateConnections;
use iceoryx2::prelude::*;
use rollio_bus::{STATE_BUFFER, STATE_MAX_NODES, STATE_MAX_PUBLISHERS, STATE_MAX_SUBSCRIBERS};
use rollio_types::messages::JointVector15;
use std::collections::BTreeSet;
use std::sync::{mpsc, Mutex, MutexGuard, OnceLock};
use std::thread;
use std::time::{Duration, Instant, SystemTime, UNIX_EPOCH};

const TARGET_SAMPLES: usize = 250;
const PUBLISH_INTERVAL: Duration = Duration::from_micros(1_000_000 / 250);
const WARMUP_INDEX: u64 = u64::MAX;

fn test_guard() -> MutexGuard<'static, ()> {
    static LOCK: OnceLock<Mutex<()>> = OnceLock::new();
    LOCK.get_or_init(|| Mutex::new(()))
        .lock()
        .unwrap_or_else(|poisoned| poisoned.into_inner())
}

fn open_joint_service(
    node: &Node<ipc::Service>,
    service_name: &ServiceName,
) -> iceoryx2::service::port_factory::publish_subscribe::PortFactory<ipc::Service, JointVector15, ()>
{
    node.service_builder(service_name)
        .publish_subscribe::<JointVector15>()
        .subscriber_max_buffer_size(STATE_BUFFER)
        .history_size(STATE_BUFFER)
        .max_publishers(STATE_MAX_PUBLISHERS)
        .max_subscribers(STATE_MAX_SUBSCRIBERS)
        .max_nodes(STATE_MAX_NODES)
        .open_or_create()
        .expect("joint service should open or create")
}

fn wait_for_subscriber(
    node: &Node<ipc::Service>,
    service: &iceoryx2::service::port_factory::publish_subscribe::PortFactory<
        ipc::Service,
        JointVector15,
        (),
    >,
    publisher: &iceoryx2::port::publisher::Publisher<ipc::Service, JointVector15, ()>,
) {
    let deadline = Instant::now() + Duration::from_secs(5);
    while service.dynamic_config().number_of_subscribers() < 1 {
        assert!(
            Instant::now() < deadline,
            "timed out waiting for subscriber to connect"
        );
        publisher
            .update_connections()
            .expect("publisher update_connections should succeed");
        node.wait(Duration::from_millis(10))
            .expect("node wait should succeed");
    }
    publisher
        .update_connections()
        .expect("publisher update_connections should succeed after subscriber connected");
}

fn receive_warmup(
    subscriber: &iceoryx2::port::subscriber::Subscriber<ipc::Service, JointVector15, ()>,
) {
    let deadline = Instant::now() + Duration::from_secs(5);
    while Instant::now() < deadline {
        subscriber
            .update_connections()
            .expect("subscriber update_connections should succeed");
        let sample = subscriber
            .receive()
            .expect("subscriber receive should not error");
        if let Some(sample) = sample {
            assert_eq!(
                sample.payload().timestamp_us,
                WARMUP_INDEX,
                "warmup sample should use the sentinel timestamp"
            );
            return;
        }
        thread::sleep(Duration::from_millis(1));
    }
    panic!("timed out waiting for warmup sample");
}

#[test]
fn state_buffer_absorbs_250_hz_burst_while_consumer_sleeps_one_second() {
    let _guard = test_guard();

    let unique_suffix = SystemTime::now()
        .duration_since(UNIX_EPOCH)
        .unwrap_or_default()
        .as_nanos();
    let service_name_str = format!("test/loss_point_a/{unique_suffix}");
    let service_name: ServiceName = service_name_str
        .as_str()
        .try_into()
        .expect("service name should validate");

    let (sub_ready_tx, sub_ready_rx) = mpsc::channel::<()>();
    let (pub_ready_tx, pub_ready_rx) = mpsc::channel::<()>();
    let (warmup_done_tx, warmup_done_rx) = mpsc::channel::<()>();
    let (stall_start_tx, stall_start_rx) = mpsc::channel::<()>();
    let (count_tx, count_rx) = mpsc::channel::<usize>();

    // ----------------------------------------------------------------------
    // Consumer: create its OWN node + subscriber (the iceoryx2 subscriber
    // handle is `!Send`, so it cannot move across threads). Block on a warmup
    // round-trip so the pub/sub link is live, then sleep for 1 second while
    // the producer publishes at 250 Hz, then drain the queue.
    // ----------------------------------------------------------------------
    let consumer_service_name = service_name.clone();
    let consumer_handle = thread::Builder::new()
        .name("consumer".into())
        .spawn(move || -> usize {
            let node = NodeBuilder::new()
                .signal_handling_mode(SignalHandlingMode::Disabled)
                .create::<ipc::Service>()
                .expect("consumer node should create");
            let service = open_joint_service(&node, &consumer_service_name);
            let subscriber = service
                .subscriber_builder()
                .buffer_size(STATE_BUFFER)
                .create()
                .expect("subscriber should create");
            assert_eq!(
                subscriber.buffer_size(),
                STATE_BUFFER,
                "subscriber should request the full state ring depth"
            );

            sub_ready_tx.send(()).expect("subscriber ready should send");
            pub_ready_rx
                .recv_timeout(Duration::from_secs(5))
                .expect("publisher should signal readiness");

            receive_warmup(&subscriber);
            warmup_done_tx.send(()).expect("warmup done should send");

            stall_start_rx
                .recv_timeout(Duration::from_secs(5))
                .expect("producer should start the stall window");

            // Mimic `stage_episode` blocking the main loop for 1 s while the
            // robot keeps publishing at 250 Hz.
            thread::sleep(Duration::from_secs(1));

            let drain_deadline = Instant::now() + Duration::from_secs(3);
            let mut seen = BTreeSet::new();
            while Instant::now() < drain_deadline {
                subscriber
                    .update_connections()
                    .expect("subscriber update_connections should succeed");
                let mut drained = 0_usize;
                loop {
                    let sample = subscriber
                        .receive()
                        .expect("subscriber receive should not error");
                    let Some(sample) = sample else {
                        break;
                    };
                    let index = sample.payload().values[0] as usize;
                    seen.insert(index);
                    drained += 1;
                }
                if seen.len() >= TARGET_SAMPLES {
                    break;
                }
                if drained == 0 {
                    thread::sleep(Duration::from_millis(10));
                }
            }

            let total = seen.len();
            count_tx.send(total).expect("count send should succeed");
            total
        })
        .expect("consumer thread should spawn");

    // Wait for the consumer to open the service before creating the publisher.
    sub_ready_rx
        .recv_timeout(Duration::from_secs(5))
        .expect("consumer should signal readiness");

    let producer_node = NodeBuilder::new()
        .signal_handling_mode(SignalHandlingMode::Disabled)
        .create::<ipc::Service>()
        .expect("producer node should create");
    let producer_service = open_joint_service(&producer_node, &service_name);
    let publisher = producer_service
        .publisher_builder()
        .create()
        .expect("publisher should create");

    wait_for_subscriber(&producer_node, &producer_service, &publisher);

    pub_ready_tx.send(()).expect("publisher ready should send");

    publisher
        .send_copy(JointVector15::from_slice(
            WARMUP_INDEX,
            &[f64::from_bits(WARMUP_INDEX)],
        ))
        .expect("warmup publish should succeed");

    warmup_done_rx
        .recv_timeout(Duration::from_secs(5))
        .expect("consumer should acknowledge warmup");

    stall_start_tx.send(()).expect("stall window should start");

    for index in 0..TARGET_SAMPLES {
        let sample = JointVector15::from_slice(index as u64, &[index as f64]);
        publisher
            .send_copy(sample)
            .expect("publisher send_copy should succeed");
        thread::sleep(PUBLISH_INTERVAL);
    }

    let drained = count_rx
        .recv_timeout(Duration::from_secs(15))
        .expect("consumer should report a count");
    consumer_handle.join().expect("consumer thread should join");

    // With the old default `subscriber_max_buffer_size = 2` the consumer
    // would only see at most 2 samples here. With STATE_BUFFER = 1024 we
    // expect every published sample to make it through.
    assert_eq!(
        drained, TARGET_SAMPLES,
        "consumer should drain every {TARGET_SAMPLES} published samples; got {drained}"
    );
}
