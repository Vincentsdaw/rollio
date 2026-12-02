//! `rollio-device-cmd-native` runtime.
//!
//! Unlike `rollio-device-cmd`, this daemon does NOT sit on the data/tb5z035i/workspace plane.
//! On startup it:
//! 1. Opens the iceoryx2 services for the device's leader-state topics and
//!    its observation sources, using the project's standard params so that
//!    the algorithm's later `open_or_create` calls match.
//! 2. Publishes the `Manifest` JSON once on `{bus_root}/manifest` with
//!    `history_size = 1` so late-joining algorithm clients still receive it.
//! 3. Holds the service factories alive until SIGINT/SIGTERM.

use iceoryx2::prelude::*;
use iceoryx2::service::ipc::Service as IpcService;
use rollio_device_cmd_core::config::observations_from_extra;
use rollio_device_cmd_core::ipc::{open_action_services, open_observation_services};
use rollio_device_cmd_core::manifest::{
    manifest_service_name, Manifest, MANIFEST_HISTORY_SIZE, MANIFEST_MAX_NODES,
    MANIFEST_MAX_PAYLOAD, MANIFEST_MAX_PUBLISHERS, MANIFEST_MAX_SUBSCRIBERS,
    MANIFEST_SUBSCRIBER_BUFFER,
};
use rollio_types::config::BinaryDeviceConfig;
use std::error::Error;
use std::sync::atomic::{AtomicBool, Ordering};
use std::sync::Arc;
use std::time::Duration;

pub fn run(device: BinaryDeviceConfig) -> Result<(), Box<dyn Error>> {
    let observations = observations_from_extra(&device.extra)?;
    let manifest = Manifest::build(&device, &observations);
    let manifest_json = manifest.to_json();
    log::info!(
        "cmd-native: device={} bus_root={} channels={} observations={}",
        device.name,
        device.bus_root,
        manifest.channels.len(),
        manifest.observations.len()
    );

    let node = NodeBuilder::new()
        .signal_handling_mode(SignalHandlingMode::Disabled)
        .create::<IpcService>()?;

    // Hold action service factories alive for the daemon's lifetime so the
    // algorithm's `open_or_create` finds them with the correct params.
    let _action_services = open_action_services(&node, &device)?;

    // Same for observation services. The cmd-native daemon doesn't subscribe;
    // the algorithm does. Holding the factories open is defensive: upstream
    // devices already create these, but if cmd-native starts first we want the
    // params to come from our standard config rather than iox2 defaults.
    let _observation_services = open_observation_services(&node, &observations)?;

    // Publish the manifest on `{bus_root}/manifest` as a one-shot JSON sample.
    let manifest_topic = manifest_service_name(&device.bus_root);
    let manifest_service_name: ServiceName = manifest_topic.as_str().try_into()?;
    let manifest_service = node
        .service_builder(&manifest_service_name)
        .publish_subscribe::<[u8]>()
        .subscriber_max_buffer_size(MANIFEST_SUBSCRIBER_BUFFER)
        .history_size(MANIFEST_HISTORY_SIZE)
        .max_publishers(MANIFEST_MAX_PUBLISHERS)
        .max_subscribers(MANIFEST_MAX_SUBSCRIBERS)
        .max_nodes(MANIFEST_MAX_NODES)
        .open_or_create()?;
    let manifest_publisher = manifest_service
        .publisher_builder()
        .initial_max_slice_len(MANIFEST_MAX_PAYLOAD.max(manifest_json.len()))
        .allocation_strategy(AllocationStrategy::PowerOfTwo)
        .create()?;
    let bytes = manifest_json.as_bytes();
    log::info!(
        "cmd-native: publishing manifest ({} bytes) on {} every 1s",
        bytes.len(),
        manifest_topic
    );

    // Re-publish the manifest at a 1s heartbeat so late-joining algorithm
    // clients always see it within ~1s — iox2 `history_size = 1` on a slice
    // payload service doesn't reliably retain across all release boundaries,
    // and the heartbeat is cheap (a few hundred bytes/sec).
    let shutdown = Arc::new(AtomicBool::new(false));
    install_signal_handler(shutdown.clone())?;
    let heartbeat = Duration::from_secs(1);
    while !shutdown.load(Ordering::SeqCst) {
        let sample = manifest_publisher.loan_slice_uninit(bytes.len())?;
        let sample = sample.write_from_slice(bytes);
        let _ = sample.send();
        node.wait(heartbeat).ok();
    }
    log::info!("cmd-native: shutdown");
    Ok(())
}

fn install_signal_handler(shutdown: Arc<AtomicBool>) -> Result<(), Box<dyn Error>> {
    use signal_hook::consts::{SIGINT, SIGTERM};
    use signal_hook::flag::register;
    register(SIGINT, shutdown.clone())?;
    register(SIGTERM, shutdown)?;
    Ok(())
}
