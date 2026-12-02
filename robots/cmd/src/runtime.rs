//! Orchestrator: main thread owns IPC (iox2 publishers are not Send),
//! a background thread hosts the tokio runtime + WS server.

use std::error::Error;
use std::net::SocketAddr;
use std::sync::atomic::{AtomicBool, Ordering};
use std::sync::Arc;
use std::thread;
use std::time::Duration;

use tokio::sync::{broadcast, mpsc};

use crate::config::CmdConfig;
use crate::ipc::CmdIpc;
use crate::websocket::{self, ActionRequest, BroadcastMessage};
use rollio_device_cmd_core::manifest::Manifest;
use rollio_types::config::BinaryDeviceConfig;

pub fn run(device: BinaryDeviceConfig) -> Result<(), Box<dyn Error>> {
    let cfg = CmdConfig::from_device(&device)?;
    let listen: SocketAddr = cfg.websocket.listen.parse()?;
    let manifest = Arc::new(Manifest::build(&device, &cfg.observations));

    let ipc = CmdIpc::new(&device, &cfg)?;
    let (broadcast_tx, _) = broadcast::channel::<BroadcastMessage>(256);
    let (action_tx, mut action_rx) = mpsc::channel::<ActionRequest>(64);

    let shutdown = Arc::new(AtomicBool::new(false));

    // Tokio runtime hosted in a background thread (broadcast/mpsc handles cross
    // the boundary; iox2 ports stay on the main thread).
    let tokio_thread = {
        let manifest = manifest.clone();
        let broadcast_tx = broadcast_tx.clone();
        let shutdown = shutdown.clone();
        thread::Builder::new()
            .name("cmd-tokio".into())
            .spawn(move || {
                let rt = tokio::runtime::Builder::new_multi_thread()
                    .worker_threads(2)
                    .enable_all()
                    .build()
                    .expect("tokio runtime");
                rt.block_on(async move {
                    tokio::spawn(websocket::run_server(
                        listen,
                        manifest,
                        broadcast_tx,
                        action_tx,
                    ));
                    wait_for_signals(shutdown).await;
                });
            })?
    };

    // Main thread: drive IPC.
    ipc_loop(ipc, shutdown.clone(), broadcast_tx, &mut action_rx);
    tokio_thread.join().ok();
    Ok(())
}

async fn wait_for_signals(shutdown: Arc<AtomicBool>) {
    let mut sigint = match tokio::signal::unix::signal(tokio::signal::unix::SignalKind::interrupt())
    {
        Ok(s) => s,
        Err(_) => return,
    };
    let mut sigterm = match tokio::signal::unix::signal(tokio::signal::unix::SignalKind::terminate())
    {
        Ok(s) => s,
        Err(_) => return,
    };
    tokio::select! {
        _ = sigint.recv() => {}
        _ = sigterm.recv() => {}
    }
    shutdown.store(true, Ordering::SeqCst);
}

fn ipc_loop(
    ipc: CmdIpc,
    shutdown: Arc<AtomicBool>,
    broadcast_tx: broadcast::Sender<BroadcastMessage>,
    action_rx: &mut mpsc::Receiver<ActionRequest>,
) {
    let mut scratch = Vec::with_capacity(32);
    while !shutdown.load(Ordering::SeqCst) {
        // Drain any pending action requests from the WS server.
        while let Ok(req) = action_rx.try_recv() {
            match ipc.publish_action(&req.channel, &req.state_kind, &req.values) {
                Ok(publish_ts) => {
                    if let Some(obs_recv) = req.observation_recv_ts_us {
                        let e2e_us = publish_ts.saturating_sub(obs_recv);
                        log::trace!(
                            "action published channel={} state={} e2e_us={} server_recv_to_publish_us={}",
                            req.channel,
                            req.state_kind,
                            e2e_us,
                            publish_ts.saturating_sub(req.received_at_server_us)
                        );
                    }
                }
                Err(e) => log::warn!("publish_action failed: {e}"),
            }
        }

        scratch.clear();
        ipc.poll_observations(&mut scratch);
        for obs in scratch.drain(..) {
            let msg = BroadcastMessage::Binary(Arc::new(obs.bytes));
            let _ = broadcast_tx.send(msg);
        }

        ipc.wait(Duration::from_millis(2));
    }
}
