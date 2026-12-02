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

use std::{
    collections::VecDeque,
    sync::{Arc, Mutex},
};

use iceoryx2_bb_posix::{
    file_descriptor::{FileDescriptor, FileDescriptorBased},
    file_descriptor_set::SynchronousMultiplexing,
    socket_pair::{StreamingSocket, StreamingSocketPairCreationError},
};
use iceoryx2_log::warn;

const WAKE_TOKEN: &[u8] = &[1];

#[derive(Debug)]
pub struct WakeQueue<T> {
    sender: StreamingSocket,
    receiver: StreamingSocket,
    queue: Mutex<VecDeque<T>>,
}

impl<T> WakeQueue<T> {
    pub fn create() -> Result<Arc<Self>, StreamingSocketPairCreationError> {
        let (receiver, sender) = StreamingSocket::create_pair()?;
        Ok(Arc::new(Self {
            sender,
            receiver,
            queue: Mutex::new(VecDeque::new()),
        }))
    }

    pub fn push(&self, value: T) {
        self.queue.lock().unwrap().push_back(value);
        if let Err(e) = self.sender.try_send(WAKE_TOKEN) {
            warn!(
                from "WakeQueue::push",
                "Failed to wake Zenoh tunnel queue after ingress: {:?}",
                e
            );
        }
    }

    pub fn pop(&self) -> Option<T> {
        let value = {
            let mut queue = self.queue.lock().unwrap();
            let value = queue.pop_front();
            if value.is_some() && !queue.is_empty() {
                return value;
            }
            value
        };

        self.drain_wake_tokens();
        value
    }

    fn drain_wake_tokens(&self) {
        let mut buffer = [0_u8; 64];
        loop {
            match self.receiver.try_receive(&mut buffer) {
                Ok(0) => break,
                Ok(_) => (),
                Err(e) => {
                    warn!(
                        from "WakeQueue::drain_wake_tokens",
                        "Failed to drain Zenoh tunnel queue wake tokens: {:?}",
                        e
                    );
                    break;
                }
            }
        }
    }
}

impl<T> FileDescriptorBased for WakeQueue<T> {
    fn file_descriptor(&self) -> &FileDescriptor {
        self.receiver.file_descriptor()
    }
}

impl<T> SynchronousMultiplexing for WakeQueue<T> {}

#[cfg(test)]
mod tests {
    use super::*;

    use core::time::Duration;

    use iceoryx2::prelude::*;
    use iceoryx2::waitset::WaitSetRunResult;

    const WAITSET_TIMEOUT: Duration = Duration::from_millis(25);

    #[test]
    fn pushed_value_wakes_waitset_and_can_be_popped() {
        let queue = WakeQueue::create().unwrap();
        let waitset = WaitSetBuilder::new().create::<ipc::Service>().unwrap();
        let guard = waitset.attach_notification(queue.as_ref()).unwrap();

        queue.push(7);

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

        assert_eq!(result, WaitSetRunResult::AllEventsHandled);
        assert!(was_woken);
        assert_eq!(queue.pop(), Some(7));
    }

    #[test]
    fn burst_values_are_drained_without_late_wakeup() {
        let queue = WakeQueue::create().unwrap();
        let waitset = WaitSetBuilder::new().create::<ipc::Service>().unwrap();
        let guard = waitset.attach_notification(queue.as_ref()).unwrap();

        queue.push(1);
        queue.push(2);
        queue.push(3);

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

        assert_eq!(wake_count, 1);
        assert_eq!(queue.pop(), Some(1));
        assert_eq!(queue.pop(), Some(2));
        assert_eq!(queue.pop(), Some(3));
        assert_eq!(queue.pop(), None);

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

        assert_eq!(late_wake_count, 0);
    }

    #[test]
    fn empty_pop_is_safe() {
        let queue = WakeQueue::<usize>::create().unwrap();

        assert_eq!(queue.pop(), None);
        assert_eq!(queue.pop(), None);
    }
}
