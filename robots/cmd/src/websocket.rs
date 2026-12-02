//! WebSocket server for the cmd device — fan out observations to algorithm clients,
//! receive their actions, forward to ipc thread via mpsc.

use std::net::SocketAddr;
use std::sync::Arc;

use futures_util::{SinkExt, StreamExt};
use tokio::net::TcpListener;
use tokio::sync::{broadcast, mpsc};
use tokio_tungstenite::tungstenite::protocol::Message;

use crate::protocol::ClientMessage;
use rollio_device_cmd_core::manifest::Manifest;

#[derive(Clone, Debug)]
pub enum BroadcastMessage {
    Binary(Arc<Vec<u8>>),
}

#[derive(Debug, Clone)]
pub struct ActionRequest {
    pub channel: String,
    pub state_kind: String,
    pub values: Vec<f64>,
    pub observation_recv_ts_us: Option<u64>,
    pub received_at_server_us: u64,
}

pub async fn run_server(
    addr: SocketAddr,
    hello: Arc<Manifest>,
    broadcast_tx: broadcast::Sender<BroadcastMessage>,
    action_tx: mpsc::Sender<ActionRequest>,
) {
    let listener = match TcpListener::bind(addr).await {
        Ok(l) => {
            log::info!("cmd ws server listening on {addr}");
            l
        }
        Err(e) => {
            log::error!("failed to bind ws server on {addr}: {e}");
            return;
        }
    };

    loop {
        match listener.accept().await {
            Ok((stream, peer)) => {
                log::info!("ws connection from {peer}");
                let rx = broadcast_tx.subscribe();
                tokio::spawn(handle_client(
                    stream,
                    peer,
                    rx,
                    hello.clone(),
                    action_tx.clone(),
                ));
            }
            Err(e) => log::warn!("accept error: {e}"),
        }
    }
}

async fn handle_client(
    stream: tokio::net::TcpStream,
    peer: SocketAddr,
    mut broadcast_rx: broadcast::Receiver<BroadcastMessage>,
    hello: Arc<Manifest>,
    action_tx: mpsc::Sender<ActionRequest>,
) {
    // Disable Nagle's algorithm — the ~40ms delayed-ACK interaction was
    // creating a bimodal latency distribution (sub-ms p50, ~40ms p99) when
    // small robot-state messages chased large camera packets.
    if let Err(e) = stream.set_nodelay(true) {
        log::warn!("set_nodelay failed for {peer}: {e}");
    }
    let ws_stream = match tokio_tungstenite::accept_async(stream).await {
        Ok(ws) => ws,
        Err(e) => {
            log::warn!("ws handshake failed for {peer}: {e}");
            return;
        }
    };

    let (mut ws_sink, mut ws_source) = ws_stream.split();

    let hello_json = hello.to_json();
    if let Err(e) = ws_sink.send(Message::Text(hello_json.into())).await {
        log::debug!("failed to send hello to {peer}: {e}");
        let _ = ws_sink.close().await;
        return;
    }

    loop {
        tokio::select! {
            incoming = ws_source.next() => {
                match incoming {
                    Some(Ok(Message::Text(text))) => {
                        match serde_json::from_str::<ClientMessage>(text.as_str()) {
                            Ok(ClientMessage::Action {
                                channel,
                                state_kind,
                                values,
                                observation_recv_ts_us,
                            }) => {
                                let req = ActionRequest {
                                    channel,
                                    state_kind,
                                    values,
                                    observation_recv_ts_us,
                                    received_at_server_us: crate::ipc::now_us(),
                                };
                                if action_tx.send(req).await.is_err() {
                                    log::warn!("action channel closed, dropping {peer}");
                                    break;
                                }
                            }
                            Err(e) => {
                                log::warn!("malformed client message from {peer}: {e}");
                            }
                        }
                    }
                    Some(Ok(Message::Binary(_))) => {
                        log::debug!("ignoring binary message from {peer}");
                    }
                    Some(Ok(Message::Close(_))) | None => {
                        log::info!("ws client {peer} closed");
                        break;
                    }
                    Some(Ok(_)) => {}
                    Some(Err(e)) => {
                        log::warn!("ws read error from {peer}: {e}");
                        break;
                    }
                }
            }
            msg = broadcast_rx.recv() => {
                match msg {
                    Ok(BroadcastMessage::Binary(bytes)) => {
                        let m = Message::Binary(bytes.as_slice().to_vec().into());
                        if ws_sink.send(m).await.is_err() {
                            break;
                        }
                    }
                    Err(broadcast::error::RecvError::Lagged(skipped)) => {
                        log::warn!("client {peer} lagged, dropped {skipped} frames");
                    }
                    Err(broadcast::error::RecvError::Closed) => break,
                }
            }
        }
    }

    let _ = ws_sink.close().await;
}
