//! Manual probe: send one IDR request to the running cora bridge
//! (`cora/bridge/idr`), which forwards it to the cora `camera/idr/request` RPC.
//! Used to verify the bridge IDR path end-to-end on the robot.
//!
//!   request_idr [target]   (target defaults to "" = all cameras)

use std::time::Duration;

use cora_relay_client::CoraBridgeClient;

fn main() {
    let target = std::env::args().nth(1).unwrap_or_default();
    let client = match CoraBridgeClient::connect() {
        Ok(c) => c,
        Err(e) => {
            eprintln!("connect failed: {e}");
            std::process::exit(2);
        }
    };
    match client.request_idr(&target, Duration::from_secs(3)) {
        Ok(()) => println!("IDR request OK (target=\"{target}\")"),
        Err(e) => {
            eprintln!("IDR request failed: {e}");
            std::process::exit(1);
        }
    }
}
