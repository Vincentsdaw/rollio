//! Recording-role encoder runtime.
//!
//! Subscribes to the per-camera frame topic + the project's
//! ControlEvent service, opens a [`crate::codec::EncoderSession`] on
//! `RecordingStart`, ships the resulting packets through an
//! [`crate::sink::IpcRecordingSink`], and emits an `EndOfStream`
//! packet on `RecordingStop` (or when the encoder process is being
//! shut down).
//!
//! There is no longer any file output: the assembler subscribes to
//! the same `…/recording-packets` topic this runtime publishes and muxes
//! the final video container itself.

use crate::codec::{
    open_session, CodecSessionParams, EncodedPacketSink, EncoderSession, OwnedFrame,
};
use crate::error::{map_iceoryx_error, EncoderError, Result};
use crate::sink::IpcRecordingSink;
use iceoryx2::prelude::*;
use rollio_bus::{
    channel_camera_control_service_name, BACKPRESSURE_MAX_NODES, BACKPRESSURE_MAX_PUBLISHERS,
    BACKPRESSURE_MAX_SUBSCRIBERS, BACKPRESSURE_SERVICE, CAMERA_FRAMES_MAX_SUBSCRIBERS,
    CONTROL_EVENTS_MAX_NODES, CONTROL_EVENTS_MAX_PUBLISHERS, CONTROL_EVENTS_MAX_SUBSCRIBERS,
    CONTROL_EVENTS_SERVICE,
};
use rollio_types::config::EncoderRuntimeConfigV2;
use rollio_types::messages::{BackpressureEvent, CameraFrameHeader, ControlEvent, FixedString64};
use std::sync::mpsc;
use std::thread;
use std::time::{Duration, Instant};

/// How long after `RecordingStop` to keep draining frames before forcing the
/// session to finish. The forwarding gate normally finalizes as soon as it sees
/// the first frame with `timestamp_us > stop` (single-camera streams are
/// monotonic, so that frame proves the window is fully drained). This deadline
/// only fires when the camera stops producing frames after stop — covering
/// in-flight (capture→bus→encoder) latency for the last `ts <= stop` frames
/// while guaranteeing the session can never hang waiting for a frame that will
/// never arrive.
const TAIL_GRACE: Duration = Duration::from_secs(1);

/// Window decision for a frame's `timestamp_us` against the recording window
/// `[start, stop]`. Pure so the gate logic is unit-testable without iceoryx.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
enum FrameAction {
    /// Captured before the window opened — drop (stale pre-roll).
    DropEarly,
    /// Captured after the window closed — drop (and the window is drained).
    DropLate,
    /// Inside the window — forward to the encoder worker.
    Keep,
}

/// Classify a frame by capture timestamp against the recording window.
/// `stop == None` means `RecordingStop` has not been seen yet, so the window is
/// still open at the tail.
fn classify(ts_us: u64, start_us: u64, stop_us: Option<u64>) -> FrameAction {
    if ts_us < start_us {
        return FrameAction::DropEarly;
    }
    match stop_us {
        Some(stop) if ts_us > stop => FrameAction::DropLate,
        _ => FrameAction::Keep,
    }
}

// Control boundaries and frames share one FIFO. Separate queues let a later
// Start/Shutdown overtake frames that were already accepted for an episode.
enum WorkerMessage {
    Frame(OwnedFrame),
    RecordingStart {
        episode_index: u32,
        controller_ts_us: u64,
    },
    RecordingStop,
    DroppedFrame,
    Shutdown,
}

enum WorkerEvent {
    Error(String),
    ShutdownComplete,
}

pub fn run(config: EncoderRuntimeConfigV2) -> Result<()> {
    let recording = config
        .recording
        .clone()
        .ok_or_else(|| EncoderError::message("recording-role config missing [recording] block"))?;

    let node = NodeBuilder::new()
        .signal_handling_mode(SignalHandlingMode::Disabled)
        .create::<ipc::Service>()
        .map_err(map_iceoryx_error)?;

    let frame_service_name: ServiceName = config
        .frame_topic
        .as_str()
        .try_into()
        .map_err(map_iceoryx_error)?;
    let frame_service = node
        .service_builder(&frame_service_name)
        .publish_subscribe::<[u8]>()
        .user_header::<CameraFrameHeader>()
        .max_subscribers(CAMERA_FRAMES_MAX_SUBSCRIBERS)
        .open_or_create()
        .map_err(map_iceoryx_error)?;
    let frame_subscriber = frame_service
        .subscriber_builder()
        .create()
        .map_err(map_iceoryx_error)?;

    let control_service_name: ServiceName = CONTROL_EVENTS_SERVICE
        .try_into()
        .map_err(map_iceoryx_error)?;
    let control_service = node
        .service_builder(&control_service_name)
        .publish_subscribe::<ControlEvent>()
        .max_publishers(CONTROL_EVENTS_MAX_PUBLISHERS)
        .max_subscribers(CONTROL_EVENTS_MAX_SUBSCRIBERS)
        .max_nodes(CONTROL_EVENTS_MAX_NODES)
        .open_or_create()
        .map_err(map_iceoryx_error)?;
    let control_subscriber = control_service
        .subscriber_builder()
        .create()
        .map_err(map_iceoryx_error)?;

    let backpressure_service_name: ServiceName =
        BACKPRESSURE_SERVICE.try_into().map_err(map_iceoryx_error)?;
    let backpressure_service = node
        .service_builder(&backpressure_service_name)
        .publish_subscribe::<BackpressureEvent>()
        .max_publishers(BACKPRESSURE_MAX_PUBLISHERS)
        .max_subscribers(BACKPRESSURE_MAX_SUBSCRIBERS)
        .max_nodes(BACKPRESSURE_MAX_NODES)
        .open_or_create()
        .map_err(map_iceoryx_error)?;
    let backpressure_publisher = backpressure_service
        .publisher_builder()
        .create()
        .map_err(map_iceoryx_error)?;

    let (worker_tx, worker_rx) = mpsc::sync_channel(recording.queue_size.max(1) as usize);
    let (event_tx, event_rx) = mpsc::channel();

    let worker_config = config.clone();
    let worker = thread::Builder::new()
        .name("rollio-encoder-recording".to_string())
        .spawn(move || worker_main(worker_config, worker_rx, event_tx))
        .map_err(|error| EncoderError::message(format!("failed to spawn worker: {error}")))?;

    let mut recording_active = false;
    // Recording window `[window_start_us, window_stop_us]` from the controller's
    // `RecordingStart`/`RecordingStop` `controller_ts_us`. Frames are clipped to
    // this window at the forwarding gate (by capture `timestamp_us`). Each
    // camera keeps its actual sampling offset within the shared interval.
    let mut window_start_us: u64 = 0;
    let mut window_stop_us: Option<u64> = None;
    let mut stop_deadline: Option<Instant> = None;
    let mut shutdown_requested = false;
    while !shutdown_requested {
        let mut request_shutdown = false;

        while let Ok(event) = event_rx.try_recv() {
            match event {
                WorkerEvent::Error(message) => {
                    let _ = worker_tx.send(WorkerMessage::Shutdown);
                    let _ = worker.join();
                    return Err(EncoderError::message(message));
                }
                WorkerEvent::ShutdownComplete => shutdown_requested = true,
            }
        }

        while let Some(sample) = control_subscriber.receive().map_err(map_iceoryx_error)? {
            match sample.payload() {
                ControlEvent::RecordingStart {
                    episode_index,
                    controller_ts_us,
                } => {
                    worker_tx
                        .send(WorkerMessage::RecordingStart {
                            episode_index: *episode_index,
                            controller_ts_us: *controller_ts_us,
                        })
                        .map_err(|error| {
                            EncoderError::message(format!("failed to signal worker: {error}"))
                        })?;
                    recording_active = true;
                    window_start_us = *controller_ts_us;
                    window_stop_us = None;
                    stop_deadline = None;
                }
                ControlEvent::RecordingStop {
                    controller_ts_us, ..
                } => {
                    // Do not cut forwarding yet: keep draining frames captured at
                    // or before `stop` so the tail is not truncated. The gate
                    // finalizes once a `ts > stop` frame proves the window is
                    // drained, or `TAIL_GRACE` elapses if the camera goes quiet.
                    window_stop_us = Some(*controller_ts_us);
                    stop_deadline = Some(Instant::now() + TAIL_GRACE);
                }
                ControlEvent::Shutdown => {
                    request_shutdown = true;
                }
                ControlEvent::EpisodeKeep { .. }
                | ControlEvent::EpisodeDiscard { .. }
                | ControlEvent::ModeSwitch { .. }
                | ControlEvent::FaultShutdown => {}
            }
        }

        // Recording role only forwards frames during an active recording, and
        // only those whose capture timestamp falls inside the recording window.
        // `window_drained` is set when a `ts > stop` frame proves no further
        // in-window frames remain (timestamps are monotonic per camera).
        let mut window_drained = false;
        while let Some(sample) = frame_subscriber.receive().map_err(map_iceoryx_error)? {
            if !recording_active {
                continue;
            }
            let header: CameraFrameHeader = *sample.user_header();
            match classify(header.timestamp_us, window_start_us, window_stop_us) {
                FrameAction::DropEarly => continue,
                FrameAction::DropLate => {
                    window_drained = true;
                    continue;
                }
                FrameAction::Keep => {}
            }
            let owned = OwnedFrame {
                header,
                payload: sample.payload().to_vec(),
            };
            match worker_tx.try_send(WorkerMessage::Frame(owned)) {
                Ok(()) => {}
                Err(mpsc::TrySendError::Full(_frame)) => {
                    publish_backpressure(&backpressure_publisher, &config.process_id)?;
                    worker_tx
                        .send(WorkerMessage::DroppedFrame)
                        .map_err(|error| {
                            EncoderError::message(format!(
                                "failed to signal dropped frame: {error}"
                            ))
                        })?;
                }
                Err(mpsc::TrySendError::Disconnected(_frame)) => {
                    return Err(EncoderError::message(
                        "encoder worker disconnected while sending frame",
                    ));
                }
            }
        }

        // Finalize the episode once the window is drained (saw a post-stop
        // frame) or the tail grace expires (camera went quiet after stop).
        let tail_timed_out = stop_deadline.is_some_and(|deadline| Instant::now() >= deadline);
        if window_stop_us.is_some() && (window_drained || tail_timed_out) {
            worker_tx
                .send(WorkerMessage::RecordingStop)
                .map_err(|error| {
                    EncoderError::message(format!("failed to signal worker: {error}"))
                })?;
            recording_active = false;
            window_stop_us = None;
            stop_deadline = None;
        }

        if request_shutdown {
            worker_tx.send(WorkerMessage::Shutdown).map_err(|error| {
                EncoderError::message(format!("failed to signal worker: {error}"))
            })?;
            recording_active = false;
        }

        thread::sleep(Duration::from_millis(2));
    }

    worker
        .join()
        .map_err(|_| EncoderError::message("encoder worker panicked"))??;
    Ok(())
}

#[derive(Debug, Clone, Copy)]
struct PendingEpisode {
    episode_index: u32,
    controller_ts_us: u64,
}

fn worker_main(
    config: EncoderRuntimeConfigV2,
    worker_rx: mpsc::Receiver<WorkerMessage>,
    event_tx: mpsc::Sender<WorkerEvent>,
) -> Result<()> {
    let recording = config
        .recording
        .as_ref()
        .ok_or_else(|| EncoderError::message("recording-role worker missing [recording] block"))?;
    let node = NodeBuilder::new()
        .signal_handling_mode(SignalHandlingMode::Disabled)
        .create::<ipc::Service>()
        .map_err(map_iceoryx_error)?;
    let camera_control_topic = config
        .channel_id
        .split_once('/')
        .map(|(bus_root, channel_type)| {
            channel_camera_control_service_name(bus_root, channel_type)
        });
    let mut sink = IpcRecordingSink::open(
        &node,
        &recording.packet_topic,
        camera_control_topic.as_deref(),
        16 * 1024 * 1024,
    )?;

    let result = worker_loop(&config, worker_rx, &event_tx, &mut sink);
    if let Err(error) = &result {
        let _ = event_tx.send(WorkerEvent::Error(error.to_string()));
    }
    result
}

fn worker_loop(
    config: &EncoderRuntimeConfigV2,
    worker_rx: mpsc::Receiver<WorkerMessage>,
    event_tx: &mpsc::Sender<WorkerEvent>,
    sink: &mut dyn EncodedPacketSink,
) -> Result<()> {
    let recording = config.recording.as_ref().expect("recording config");
    let mut pending_episode: Option<PendingEpisode> = None;
    let mut active_session: Option<EncoderSession> = None;
    while let Ok(message) = worker_rx.recv() {
        match message {
            WorkerMessage::RecordingStart {
                episode_index,
                controller_ts_us,
            } => {
                if let Some(session) = active_session.take() {
                    session.finish(sink)?;
                }
                pending_episode = Some(PendingEpisode {
                    episode_index,
                    controller_ts_us,
                });
            }
            WorkerMessage::Frame(frame) => {
                handle_frame(
                    config,
                    recording,
                    &frame,
                    &mut active_session,
                    &pending_episode,
                    sink,
                )?;
            }
            WorkerMessage::RecordingStop => {
                // FIFO ordering guarantees every accepted tail frame has been
                // encoded before this boundary, even if the next Start is queued.
                pending_episode = None;
                if let Some(session) = active_session.take() {
                    session.finish(sink)?;
                }
            }
            WorkerMessage::DroppedFrame => {
                if let Some(session) = active_session.as_mut() {
                    session.record_dropped();
                }
            }
            WorkerMessage::Shutdown => break,
        }
    }
    // Both explicit shutdown and producer disconnect flush accepted frames.
    if let Some(session) = active_session.take() {
        session.finish(sink)?;
    }
    let _ = event_tx.send(WorkerEvent::ShutdownComplete);
    Ok(())
}

fn handle_frame(
    config: &EncoderRuntimeConfigV2,
    recording: &rollio_types::config::RecordingEncoderConfig,
    frame: &OwnedFrame,
    active_session: &mut Option<EncoderSession>,
    pending_episode: &Option<PendingEpisode>,
    sink: &mut dyn EncodedPacketSink,
) -> Result<()> {
    if active_session.is_none() {
        let Some(episode) = pending_episode.as_ref() else {
            return Ok(());
        };
        let params = CodecSessionParams::from_recording(
            recording,
            &config.process_id,
            episode.episode_index,
            episode.controller_ts_us,
            frame.header.width,
            frame.header.height,
        );
        *active_session = Some(open_session(params, frame)?);
        if let Some(session) = active_session.as_mut() {
            session.request_keyframe()?;
        }
    }
    if let Some(session) = active_session.as_mut() {
        session.encode(frame, sink)?;
    }
    Ok(())
}

fn publish_backpressure(
    publisher: &iceoryx2::port::publisher::Publisher<ipc::Service, BackpressureEvent, ()>,
    process_id: &str,
) -> Result<()> {
    publisher
        .send_copy(BackpressureEvent {
            process_id: FixedString64::new(process_id),
            queue_name: FixedString64::new("frame_queue"),
        })
        .map_err(map_iceoryx_error)?;
    Ok(())
}

#[cfg(test)]
mod tests {
    use super::*;
    use rollio_types::messages::{EncodedPacketHeader, PixelFormat};

    enum MockSinkCall {
        Packet { header: EncodedPacketHeader },
        Eos { header: EncodedPacketHeader },
    }

    #[derive(Default)]
    struct MockSink {
        calls: Vec<MockSinkCall>,
    }

    impl EncodedPacketSink for MockSink {
        fn write_packet(&mut self, header: EncodedPacketHeader, _: &[u8]) -> Result<()> {
            self.calls.push(MockSinkCall::Packet { header });
            Ok(())
        }
        fn write_eos(&mut self, header: EncodedPacketHeader) -> Result<()> {
            self.calls.push(MockSinkCall::Eos { header });
            Ok(())
        }
    }

    fn test_config() -> EncoderRuntimeConfigV2 {
        serde_json::from_value(serde_json::json!({
            "process_id": "test.recording", "channel_id": "test/depth",
            "frame_topic": "test/depth/frames", "role": "recording",
            "recording": {"codec": "rvl", "backend": "cpu", "fps": 30,
                "packet_topic": "test/depth/packets", "queue_size": 16}
        }))
        .unwrap()
    }

    fn depth_frame(timestamp_us: u64) -> OwnedFrame {
        OwnedFrame {
            header: CameraFrameHeader {
                timestamp_us,
                width: 2,
                height: 2,
                pixel_format: PixelFormat::Depth16,
                frame_index: timestamp_us,
            },
            payload: vec![1, 0, 2, 0, 3, 0, 4, 0],
        }
    }

    #[test]
    fn shutdown_encodes_already_queued_frames_before_eos() {
        let (worker_tx, worker_rx) = mpsc::sync_channel(16);
        let (event_tx, _) = mpsc::channel();
        worker_tx
            .send(WorkerMessage::RecordingStart {
                episode_index: 1,
                controller_ts_us: START,
            })
            .unwrap();
        worker_tx
            .send(WorkerMessage::Frame(depth_frame(START + 10)))
            .unwrap();
        worker_tx.send(WorkerMessage::Shutdown).unwrap();
        drop(worker_tx);
        let mut sink = MockSink::default();
        worker_loop(&test_config(), worker_rx, &event_tx, &mut sink).unwrap();
        assert_eq!(
            sink.calls.len(),
            2,
            "queued frame and EOS must both be emitted"
        );
        assert!(matches!(&sink.calls[0], MockSinkCall::Packet { header, .. }
            if header.episode_index == 1 && header.pts_us == 10));
        assert!(matches!(&sink.calls[1], MockSinkCall::Eos { header }
            if header.episode_index == 1));
    }

    #[test]
    fn queued_frames_keep_their_episode_across_rapid_restart() {
        let (worker_tx, worker_rx) = mpsc::sync_channel(16);
        let (event_tx, _) = mpsc::channel();
        for episode_index in 1..=2 {
            let start = u64::from(episode_index) * START;
            worker_tx
                .send(WorkerMessage::RecordingStart {
                    episode_index,
                    controller_ts_us: start,
                })
                .unwrap();
            worker_tx
                .send(WorkerMessage::Frame(depth_frame(start + 10)))
                .unwrap();
            worker_tx.send(WorkerMessage::RecordingStop).unwrap();
        }
        drop(worker_tx);
        let mut sink = MockSink::default();
        worker_loop(&test_config(), worker_rx, &event_tx, &mut sink).unwrap();
        let packets: Vec<_> = sink
            .calls
            .iter()
            .filter_map(|call| match call {
                MockSinkCall::Packet { header, .. } => Some((header.episode_index, header.pts_us)),
                _ => None,
            })
            .collect();
        assert_eq!(packets, vec![(1, 10), (2, 10)]);
        assert_eq!(
            sink.calls.len(),
            4,
            "each episode must finish after its own frame"
        );
    }

    #[test]
    fn producer_disconnect_flushes_the_last_episode() {
        let (worker_tx, worker_rx) = mpsc::sync_channel(16);
        let (event_tx, event_rx) = mpsc::channel();
        worker_tx
            .send(WorkerMessage::RecordingStart {
                episode_index: 1,
                controller_ts_us: START,
            })
            .unwrap();
        worker_tx
            .send(WorkerMessage::Frame(depth_frame(START + 10)))
            .unwrap();
        drop(worker_tx);
        let mut sink = MockSink::default();
        worker_loop(&test_config(), worker_rx, &event_tx, &mut sink).unwrap();
        assert_eq!(sink.calls.len(), 2);
        assert!(matches!(&sink.calls[1], MockSinkCall::Eos { header }
            if header.episode_index == 1));
        assert!(matches!(
            event_rx.try_recv(),
            Ok(WorkerEvent::ShutdownComplete)
        ));
    }

    #[test]
    fn frames_after_stop_do_not_reopen_the_finished_episode() {
        let (worker_tx, worker_rx) = mpsc::sync_channel(16);
        let (event_tx, _) = mpsc::channel();
        worker_tx
            .send(WorkerMessage::RecordingStart {
                episode_index: 1,
                controller_ts_us: START,
            })
            .unwrap();
        worker_tx
            .send(WorkerMessage::Frame(depth_frame(START + 10)))
            .unwrap();
        worker_tx.send(WorkerMessage::RecordingStop).unwrap();
        worker_tx
            .send(WorkerMessage::Frame(depth_frame(START + 20)))
            .unwrap();
        drop(worker_tx);
        let mut sink = MockSink::default();
        worker_loop(&test_config(), worker_rx, &event_tx, &mut sink).unwrap();
        assert_eq!(sink.calls.len(), 2);
        assert!(matches!(&sink.calls[1], MockSinkCall::Eos { .. }));
    }

    const START: u64 = 1_000;
    const STOP: u64 = 2_000;

    #[test]
    fn drops_frames_captured_before_window_start() {
        assert_eq!(classify(STOP - 1, START, Some(STOP)), FrameAction::Keep);
        assert_eq!(
            classify(START - 1, START, Some(STOP)),
            FrameAction::DropEarly
        );
        // Boundary: a frame exactly at start is inside the window.
        assert_eq!(classify(START, START, Some(STOP)), FrameAction::Keep);
    }

    #[test]
    fn drops_frames_captured_after_window_stop() {
        assert_eq!(classify(STOP + 1, START, Some(STOP)), FrameAction::DropLate);
        // Boundary: a frame exactly at stop is still inside the window.
        assert_eq!(classify(STOP, START, Some(STOP)), FrameAction::Keep);
    }

    #[test]
    fn keeps_in_window_frames_while_stop_unknown() {
        // Before RecordingStop, the tail is open: never DropLate, but the
        // pre-start clip still applies.
        assert_eq!(classify(START + 500, START, None), FrameAction::Keep);
        assert_eq!(classify(u64::MAX, START, None), FrameAction::Keep);
        assert_eq!(classify(START - 1, START, None), FrameAction::DropEarly);
    }
}
