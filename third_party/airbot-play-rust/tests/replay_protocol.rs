use airbot_play_rust::protocol::board::BoardProtocol;
use airbot_play_rust::arm::{
    PLAY_ARM_JOINT_POSITION_MAX, PLAY_ARM_JOINT_POSITION_MIN,
};
use airbot_play_rust::replay::{
    ReplayBaseBoardProtocol, ReplayEncoderProtocol, ReplayLossWatchdog, ReplayPollCycle,
    ReplayPollError, active_encoder_ids, is_replay_product_serial,
};
use airbot_play_rust::types::{DecodedFrame, ParamValue, RawCanFrame};
use std::time::{Duration, Instant};

fn frame(can_id: u32, payload: &[u8]) -> RawCanFrame {
    RawCanFrame::new(can_id, payload).expect("valid test CAN frame")
}

fn encoder_response(encoder_id: u8, degrees: f32) -> RawCanFrame {
    let bytes = degrees.to_le_bytes();
    frame(
        0x100 + u32::from(encoder_id),
        &[0x11, 0x01, bytes[0], bytes[1], bytes[2], bytes[3]],
    )
}

#[test]
fn replay_product_serial_assembles_four_out_of_order_frames() {
    let mut protocol = ReplayBaseBoardProtocol::new();
    let segments = [
        frame(0x100, &[0x04, 0x03, b'3', b'2', b'0', b'0']),
        frame(0x100, &[0x04, 0x01, b'P', b'B', b'1', b'1']),
        frame(0x100, &[0x04, 0x04, b'0', b'1', b'8', b'0']),
        frame(0x100, &[0x04, 0x02, b'C', b'0', b'2', b'5']),
    ];

    for segment in &segments[..3] {
        assert!(protocol.inspect(segment).is_none());
    }
    let decoded = protocol
        .inspect(&segments[3])
        .expect("fourth unique segment completes the serial");

    let DecodedFrame::ParamResponse { values, .. } = decoded else {
        panic!("expected parameter response");
    };
    assert_eq!(
        values.get("product_sn"),
        Some(&ParamValue::String("PB11C02532000180".to_owned()))
    );
}

#[test]
fn replay_product_serial_prefix_is_case_insensitive_and_exclusive() {
    assert!(is_replay_product_serial("PB11C02532000180"));
    assert!(is_replay_product_serial("pb11c02532000180"));
    assert!(is_replay_product_serial("  Pb11C02532000180  "));
    assert!(!is_replay_product_serial("PZ11C02532000180"));
    assert!(!is_replay_product_serial(""));
}

#[test]
fn encoder_position_request_and_reply_use_replay_ids_and_radians() {
    let protocol = ReplayEncoderProtocol::new(7).expect("valid Replay encoder");
    assert_eq!(
        protocol.position_request().expect("position request"),
        frame(0x007, &[0x11])
    );

    let radians = protocol
        .decode_position(&encoder_response(7, 180.0))
        .expect("valid position reply");
    assert!((radians - std::f64::consts::PI).abs() < 1e-6);
}

#[test]
fn encoder_position_rejects_wrong_register_and_can_id() {
    let protocol = ReplayEncoderProtocol::new(3).expect("valid Replay encoder");
    let wrong_register = frame(0x103, &[0x12, 0x01, 0, 0, 0, 0]);
    assert!(protocol.decode_position(&wrong_register).is_err());

    let wrong_id = encoder_response(4, 90.0);
    assert!(protocol.decode_position(&wrong_id).is_err());
}

#[test]
fn poll_cycle_emits_one_coherent_out_of_order_snapshot() {
    let started_at = Instant::now();
    let mut cycle = ReplayPollCycle::new(active_encoder_ids(true, true), started_at)
        .expect("valid seven-encoder cycle");
    let order = [7, 2, 5, 1, 6, 4, 3];

    for encoder_id in &order[..6] {
        assert!(
            cycle
                .ingest(
                    &encoder_response(*encoder_id, f32::from(*encoder_id) * 10.0),
                    100 + u128::from(*encoder_id),
                )
                .expect("unique required response")
                .is_none()
        );
    }

    let snapshot = cycle
        .ingest(&encoder_response(order[6], 30.0), 999)
        .expect("final required response")
        .expect("cycle should complete");
    assert_eq!(snapshot.timestamp_micros, 999);
    assert_eq!(snapshot.required_encoder_ids, vec![1, 2, 3, 4, 5, 6, 7]);
    assert_eq!(snapshot.positions_rad.len(), 7);
    assert!((snapshot.positions_rad[0] - 10_f64.to_radians()).abs() < 1e-6);
    assert!((snapshot.positions_rad[6] - 70_f64.to_radians()).abs() < 1e-6);
}

#[test]
fn poll_cycle_rejects_duplicates_and_drops_missing_cycles() {
    let started_at = Instant::now();
    let mut cycle =
        ReplayPollCycle::new(vec![1, 2], started_at).expect("valid two-encoder cycle");
    assert!(
        cycle
            .ingest(&encoder_response(1, 10.0), 100)
            .expect("first response")
            .is_none()
    );
    assert_eq!(
        cycle.ingest(&encoder_response(1, 20.0), 101),
        Err(ReplayPollError::DuplicateEncoder(1))
    );
    assert!(cycle.finish_if_complete().is_none());
    assert!(cycle.is_expired(started_at + Duration::from_millis(5), Duration::from_millis(4)));
}

#[test]
fn active_encoder_sets_cover_arm_e2_and_disabled_modes() {
    assert_eq!(active_encoder_ids(true, false), vec![1, 2, 3, 4, 5, 6]);
    assert_eq!(active_encoder_ids(false, true), vec![7]);
    assert_eq!(
        active_encoder_ids(true, true),
        vec![1, 2, 3, 4, 5, 6, 7]
    );
    assert!(active_encoder_ids(false, false).is_empty());
}

#[test]
fn loss_watchdog_expires_only_while_channels_are_active() {
    let now = Instant::now();
    let mut watchdog = ReplayLossWatchdog::new(Duration::from_millis(500));

    watchdog.set_active(true, now);
    assert!(!watchdog.expired(now + Duration::from_millis(499)));
    assert!(watchdog.expired(now + Duration::from_millis(500)));

    watchdog.observe_complete(now + Duration::from_millis(450));
    assert!(!watchdog.expired(now + Duration::from_millis(949)));

    watchdog.set_active(false, now + Duration::from_millis(950));
    assert!(!watchdog.expired(now + Duration::from_secs(10)));

    watchdog.set_active(true, now + Duration::from_secs(10));
    assert!(!watchdog.expired(now + Duration::from_millis(10_499)));
    assert!(watchdog.expired(now + Duration::from_millis(10_500)));
}

#[test]
fn replay_and_play_share_the_public_mechanical_joint_limits() {
    assert_eq!(
        PLAY_ARM_JOINT_POSITION_MIN,
        [
            -std::f64::consts::PI,
            -2.9671,
            -0.087266,
            -3.0107,
            -1.7628,
            -3.0107,
        ]
    );
    assert_eq!(
        PLAY_ARM_JOINT_POSITION_MAX,
        [
            2.0944,
            0.17453,
            std::f64::consts::PI,
            3.0107,
            1.7628,
            3.0107,
        ]
    );
}
