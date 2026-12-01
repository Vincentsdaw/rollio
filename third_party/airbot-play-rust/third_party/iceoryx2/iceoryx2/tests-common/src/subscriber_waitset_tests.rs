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

use core::time::Duration;

use iceoryx2::prelude::*;
use iceoryx2::testing::*;
use iceoryx2::waitset::WaitSetRunResult;
use iceoryx2_bb_testing::assert_that;
use iceoryx2_bb_testing::watchdog::Watchdog;
use iceoryx2_bb_testing_macros::test;

const WAITSET_TIMEOUT: Duration = Duration::from_millis(25);

#[test]
fn publisher_send_wakes_subscriber_waitset_attachment() {
    let _watchdog = Watchdog::new();
    type ServiceType = ipc::Service;

    let config = generate_isolated_config();
    let service_name = generate_service_name();
    let node = NodeBuilder::new()
        .config(&config)
        .create::<ServiceType>()
        .unwrap();
    let service = node
        .service_builder(&service_name)
        .publish_subscribe::<usize>()
        .create()
        .unwrap();
    let publisher = service.publisher_builder().create().unwrap();
    let subscriber = service.subscriber_builder().create().unwrap();
    let waitset = WaitSetBuilder::new().create::<ServiceType>().unwrap();
    let guard = waitset.attach_notification(&subscriber).unwrap();

    publisher.send_copy(1337).unwrap();

    let mut was_woken = false;
    let result = waitset
        .wait_and_process_once_with_timeout(
            |id| {
                if id.has_event_from(&guard) {
                    was_woken = true;
                }
                CallbackProgression::Continue
            },
            WAITSET_TIMEOUT,
        )
        .unwrap();

    assert_that!(result, eq WaitSetRunResult::AllEventsHandled);
    assert_that!(was_woken, eq true);
    assert_that!(*subscriber.receive().unwrap().unwrap(), eq 1337);
}

#[test]
fn burst_sends_coalesce_readiness_without_losing_samples() {
    let _watchdog = Watchdog::new();
    type ServiceType = ipc::Service;

    let config = generate_isolated_config();
    let service_name = generate_service_name();
    let node = NodeBuilder::new()
        .config(&config)
        .create::<ServiceType>()
        .unwrap();
    let service = node
        .service_builder(&service_name)
        .publish_subscribe::<usize>()
        .subscriber_max_buffer_size(3)
        .create()
        .unwrap();
    let publisher = service.publisher_builder().create().unwrap();
    let subscriber = service.subscriber_builder().create().unwrap();
    let waitset = WaitSetBuilder::new().create::<ServiceType>().unwrap();
    let guard = waitset.attach_notification(&subscriber).unwrap();

    for value in 0..3 {
        publisher.send_copy(value).unwrap();
    }

    let mut wake_count = 0;
    waitset
        .wait_and_process_once_with_timeout(
            |id| {
                if id.has_event_from(&guard) {
                    wake_count += 1;
                }
                CallbackProgression::Continue
            },
            WAITSET_TIMEOUT,
        )
        .unwrap();

    let mut received = [false; 3];
    while let Some(sample) = subscriber.receive().unwrap() {
        received[*sample] = true;
    }

    assert_that!(wake_count, eq 1);
    assert_that!(received, eq [true, true, true]);

    let mut late_wake_count = 0;
    waitset
        .wait_and_process_once_with_timeout(
            |id| {
                if id.has_event_from(&guard) {
                    late_wake_count += 1;
                }
                CallbackProgression::Continue
            },
            WAITSET_TIMEOUT,
        )
        .unwrap();
    assert_that!(late_wake_count, eq 0);
}

#[test]
fn draining_empty_subscriber_readiness_is_safe() {
    let _watchdog = Watchdog::new();
    type ServiceType = ipc::Service;

    let config = generate_isolated_config();
    let service_name = generate_service_name();
    let node = NodeBuilder::new()
        .config(&config)
        .create::<ServiceType>()
        .unwrap();
    let service = node
        .service_builder(&service_name)
        .publish_subscribe::<usize>()
        .create()
        .unwrap();
    let subscriber = service.subscriber_builder().create().unwrap();
    let waitset = WaitSetBuilder::new().create::<ServiceType>().unwrap();
    let guard = waitset.attach_notification(&subscriber).unwrap();

    assert_that!(subscriber.has_samples().unwrap(), eq false);
    assert_that!(subscriber.receive().unwrap().is_none(), eq true);

    let mut wake_count = 0;
    waitset
        .wait_and_process_once_with_timeout(
            |id| {
                if id.has_event_from(&guard) {
                    wake_count += 1;
                }
                CallbackProgression::Continue
            },
            WAITSET_TIMEOUT,
        )
        .unwrap();

    assert_that!(wake_count, eq 0);
}
