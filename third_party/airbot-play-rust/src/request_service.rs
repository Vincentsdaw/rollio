use crate::can::socketcan_io::{SocketCanIo, SocketCanIoError};
use crate::can::worker::{CanTxPriority, CanWorker, CanWorkerError};
use crate::session::{RoutedFrame, SessionRouter};
use crate::types::{DecodedFrame, RawCanFrame};
use crate::warnings::{WarningEvent, WarningKind};
use serde::{Deserialize, Serialize};
use std::time::Duration;
use thiserror::Error;

#[derive(Debug, Error)]
pub enum RequestError {
    #[error("socket CAN error: {0}")]
    Io(#[from] SocketCanIoError),
    #[error("CAN worker error: {0}")]
    Worker(#[from] CanWorkerError),
    #[error("CAN send did not complete within {0:?}")]
    SendTimeout(Duration),
}

#[derive(Clone, Debug, Default, PartialEq, Serialize, Deserialize)]
pub struct RequestOutcome {
    pub raw_frames: Vec<RawCanFrame>,
    pub decoded_frames: Vec<DecodedFrame>,
    pub warnings: Vec<WarningEvent>,
}

/// Keep a decoded frame only when it is a reply for the requested parameter.
///
/// SocketCAN delivers frames sent by other sockets on the same interface. A
/// concurrent probe's outbound request therefore reaches this process too,
/// and protocol inspectors intentionally decode that frame as a
/// [`DecodedFrame::ParamRequest`]. Treating any decoded frame as completion
/// makes the request return before the real, potentially multi-frame, reply
/// arrives. Replies for other parameters must be ignored for the same reason.
pub(crate) fn matching_param_response(
    decoded: Option<DecodedFrame>,
    expected_name: &str,
) -> Option<DecodedFrame> {
    let decoded = decoded?;
    match &decoded {
        DecodedFrame::ParamResponse { values, .. } if values.contains_key(expected_name) => {
            Some(decoded)
        }
        _ => None,
    }
}

#[derive(Debug, Clone, Copy)]
pub struct RequestService {
    timeout: Duration,
}

impl Default for RequestService {
    fn default() -> Self {
        Self {
            timeout: Duration::from_millis(300),
        }
    }
}

impl RequestService {
    pub fn new(timeout: Duration) -> Self {
        Self { timeout }
    }

    pub fn timeout(&self) -> Duration {
        self.timeout
    }

    pub async fn exchange<F>(
        &self,
        io: &SocketCanIo,
        outbound_frames: &[RawCanFrame],
        mut inspect: F,
    ) -> Result<RequestOutcome, RequestError>
    where
        F: FnMut(&RawCanFrame) -> Option<DecodedFrame>,
    {
        let _ = io.drain_pending(256);

        // Bound the send exactly like the receive loop below. On a CAN bus with no
        // other node to ACK frames (e.g. a wired-but-unanswered CAN header), the
        // controller never completes the transmission, the TX queue fills, and the
        // socket never reports writable again — so an unbounded `send().await` blocks
        // forever. A wall-clock timeout turns that permanent stall into a recoverable
        // error the caller can skip past.
        for frame in outbound_frames {
            match tokio::time::timeout(self.timeout, io.send(frame)).await {
                Ok(result) => result?,
                Err(_) => return Err(RequestError::SendTimeout(self.timeout)),
            }
        }

        let mut outcome = RequestOutcome::default();

        // Wall-clock bound for the whole receive loop. `timeout()` alone only measures
        // idle time between awaits; on a busy CAN bus (e.g. other devices spamming frames)
        // `recv()` returns immediately every iteration, so the inner future never idles
        // long enough for `timeout` to fire and the probe can hang indefinitely.
        let deadline = tokio::time::Instant::now() + self.timeout;
        let recv_result = tokio::time::timeout_at(deadline, async {
            loop {
                let frame = io.recv().await?;
                let decoded = inspect(&frame);
                outcome.raw_frames.push(frame);
                if let Some(decoded) = decoded {
                    outcome.decoded_frames.push(decoded);
                    return Ok::<(), RequestError>(());
                }
            }
        })
        .await;

        match recv_result {
            Ok(result) => {
                result?;
            }
            Err(_) => {
                outcome.warnings.push(
                    WarningEvent::new(
                        WarningKind::RequestedReplyTimeout,
                        "request timed out before a matching semantic reply was decoded",
                    )
                    .with_interface(io.interface().to_owned())
                    .with_detail("timeout_ms", self.timeout.as_millis().to_string()),
                );
            }
        }

        Ok(outcome)
    }

    pub async fn exchange_via_session<F>(
        &self,
        session: &SessionRouter,
        outbound_frames: &[RawCanFrame],
        mut inspect: F,
    ) -> Result<RequestOutcome, RequestError>
    where
        F: FnMut(&RoutedFrame) -> Option<DecodedFrame>,
    {
        let mut frames_rx = session.subscribe_frames();
        for frame in outbound_frames {
            match tokio::time::timeout(self.timeout, session.io().send(frame)).await {
                Ok(result) => result?,
                Err(_) => return Err(RequestError::SendTimeout(self.timeout)),
            }
        }

        let mut outcome = RequestOutcome::default();
        let deadline = tokio::time::Instant::now() + self.timeout;
        let recv_result = tokio::time::timeout_at(deadline, async {
            loop {
                match frames_rx.recv().await {
                    Ok(routed) => {
                        if let Some(decoded) = inspect(&routed) {
                            outcome.raw_frames.push(routed.raw_frame);
                            outcome.decoded_frames.push(decoded);
                            return Ok::<(), RequestError>(());
                        }
                    }
                    Err(tokio::sync::broadcast::error::RecvError::Lagged(_)) => continue,
                    Err(tokio::sync::broadcast::error::RecvError::Closed) => return Ok(()),
                }
            }
        })
        .await;

        match recv_result {
            Ok(result) => {
                result?;
            }
            Err(_) => {
                outcome.warnings.push(
                    WarningEvent::new(
                        WarningKind::RequestedReplyTimeout,
                        "request timed out before a matching routed reply was observed",
                    )
                    .with_interface(session.interface().to_owned())
                    .with_detail("timeout_ms", self.timeout.as_millis().to_string()),
                );
            }
        }

        Ok(outcome)
    }

    pub async fn exchange_via_worker<F>(
        &self,
        worker: &CanWorker,
        outbound_frames: &[RawCanFrame],
        mut inspect: F,
    ) -> Result<RequestOutcome, RequestError>
    where
        F: FnMut(&RawCanFrame) -> Option<DecodedFrame>,
    {
        let mut frames_rx = worker.subscribe_frames();
        match tokio::time::timeout(
            self.timeout,
            worker.send_frames(CanTxPriority::Lifecycle, outbound_frames.to_vec()),
        )
        .await
        {
            Ok(result) => result?,
            Err(_) => return Err(RequestError::SendTimeout(self.timeout)),
        }

        let mut outcome = RequestOutcome::default();
        let deadline = tokio::time::Instant::now() + self.timeout;
        let recv_result = tokio::time::timeout_at(deadline, async {
            loop {
                match frames_rx.recv().await {
                    Ok(frame) => {
                        let decoded = inspect(&frame);
                        outcome.raw_frames.push(frame);
                        if let Some(decoded) = decoded {
                            outcome.decoded_frames.push(decoded);
                            return Ok::<(), RequestError>(());
                        }
                    }
                    Err(tokio::sync::broadcast::error::RecvError::Lagged(_)) => continue,
                    Err(tokio::sync::broadcast::error::RecvError::Closed) => return Ok(()),
                }
            }
        })
        .await;

        match recv_result {
            Ok(result) => {
                result?;
            }
            Err(_) => {
                outcome.warnings.push(
                    WarningEvent::new(
                        WarningKind::RequestedReplyTimeout,
                        "request timed out before a matching worker-routed reply was observed",
                    )
                    .with_interface(worker.interface().to_owned())
                    .with_detail("timeout_ms", self.timeout.as_millis().to_string()),
                );
            }
        }

        Ok(outcome)
    }
}
