use std::error::Error;
use std::ffi::{c_char, c_int, c_uint, c_void};
use std::path::PathBuf;
use std::slice;
use std::sync::atomic::{AtomicBool, AtomicU64, Ordering};
use std::sync::mpsc::{self, Receiver, SyncSender, TryRecvError, TrySendError};
use std::sync::Arc;
use std::time::{Duration, SystemTime, UNIX_EPOCH};

use clap::{Args, Parser, Subcommand};
use iceoryx2::prelude::*;
use libloading::Library;
use rollio_bus::{
    channel_controller_input_service_name, channel_state_service_name, CONTROL_EVENTS_MAX_NODES,
    CONTROL_EVENTS_MAX_PUBLISHERS, CONTROL_EVENTS_MAX_SUBSCRIBERS, CONTROL_EVENTS_SERVICE,
    STATE_BUFFER, STATE_MAX_NODES, STATE_MAX_PUBLISHERS, STATE_MAX_SUBSCRIBERS,
};
use rollio_device_xrobot::config::{load_device, load_optional_device, RuntimeConfig};
use rollio_device_xrobot::frame::{parse_frame, ControllerFrame, Hand};
use rollio_device_xrobot::query;
use rollio_device_xrobot::transform::PoseBasis;
use rollio_device_xrobot::DEFAULT_DEVICE_ID;
use rollio_types::config::RobotStateKind;
use rollio_types::messages::{ControlEvent, Pose7, XrConnectionState, XrControllerInput};

const PXREA_SERVER_CONNECT: c_int = 1 << 2;
const PXREA_SERVER_DISCONNECT: c_int = 1 << 3;
const PXREA_DEVICE_FIND: c_int = 1 << 4;
const PXREA_DEVICE_MISSING: c_int = 1 << 5;
const PXREA_DEVICE_CONNECT: c_int = 1 << 9;
const PXREA_DEVICE_STATE_JSON: c_int = 1 << 25;
const STATE_JSON_CAPACITY: usize = 16_352;
const DEVICE_ID_CAPACITY: usize = 32;
const QUEUE_CAPACITY: usize = 2_048;
const MAX_SDK_FRAME_GAP_NS: i64 = 250_000_000;

type Callback = unsafe extern "C" fn(*mut c_void, CallbackEventType, c_int, *mut c_void);
type InitFn = unsafe extern "C" fn(*mut c_void, Callback, c_uint) -> c_int;
type DeinitFn = unsafe extern "C" fn() -> c_int;
type ShutdownSubscriber = iceoryx2::port::subscriber::Subscriber<ipc::Service, ControlEvent, ()>;
type PosePublisher = iceoryx2::port::publisher::Publisher<ipc::Service, Pose7, ()>;
type InputPublisher = iceoryx2::port::publisher::Publisher<ipc::Service, XrControllerInput, ()>;

#[repr(C)]
struct PxreaDevStateJson {
    dev_id: [c_char; DEVICE_ID_CAPACITY],
    state_json: [c_char; STATE_JSON_CAPACITY],
}

#[derive(Debug, Clone, Copy, PartialEq, Eq)]
#[repr(transparent)]
struct CallbackEventType(c_int);

#[derive(Debug, Parser)]
#[command(name = "rollio-device-xrobot")]
#[command(about = "XRoboToolkit controller pose and input driver")]
#[command(version = rollio_build_info::VERSION, long_version = rollio_build_info::LONG_VERSION)]
struct Cli {
    #[command(subcommand)]
    command: Command,
}

#[derive(Debug, Subcommand)]
enum Command {
    Probe(OperatorArgs),
    Validate(ValidateArgs),
    Query(QueryArgs),
    Run(RunArgs),
}

#[derive(Debug, Clone, Args)]
struct OperatorArgs {
    #[arg(long)]
    json: bool,
    #[arg(long, value_name = "PATH", conflicts_with = "config_inline")]
    config: Option<PathBuf>,
    #[arg(long, value_name = "TOML", conflicts_with = "config")]
    config_inline: Option<String>,
}

#[derive(Debug, Clone, Args)]
struct ValidateArgs {
    id: String,
    #[arg(long = "channel-type")]
    channel_types: Vec<String>,
    #[command(flatten)]
    operator: OperatorArgs,
}

#[derive(Debug, Clone, Args)]
struct QueryArgs {
    id: String,
    #[command(flatten)]
    operator: OperatorArgs,
}

#[derive(Debug, Clone, Args)]
struct RunArgs {
    #[arg(long, value_name = "PATH", conflicts_with = "config_inline")]
    config: Option<PathBuf>,
    #[arg(long, value_name = "TOML", conflicts_with = "config")]
    config_inline: Option<String>,
    #[arg(long)]
    dry_run: bool,
}

#[derive(Debug, Clone, Copy, PartialEq, Eq)]
enum EventKind {
    State,
    Connected,
    Disconnected,
}

struct CallbackEvent {
    sequence: u64,
    kind: EventKind,
    host_realtime_us: u64,
    truncated: bool,
    raw_state_json: String,
}

struct CallbackCounters {
    sequence: AtomicU64,
    queue_drops: AtomicU64,
    last_dropped_sequence: AtomicU64,
    callback_panics: AtomicU64,
}

struct CallbackContext {
    sender: SyncSender<CallbackEvent>,
    counters: Arc<CallbackCounters>,
}

struct ControllerPublisher {
    hand: Hand,
    pose: PosePublisher,
    input: InputPublisher,
}

struct Publishers {
    controllers: Vec<ControllerPublisher>,
}

struct RuntimeState {
    config: RuntimeConfig,
    connection_state: XrConnectionState,
    last_sdk_timestamp_ns: Option<i64>,
    observed_queue_drops: u64,
    dropped_sequence_floor: Option<u64>,
}

fn main() {
    let _ = tracing_subscriber::fmt()
        .with_env_filter(
            tracing_subscriber::EnvFilter::try_from_default_env()
                .unwrap_or_else(|_| tracing_subscriber::EnvFilter::new("info")),
        )
        .try_init();
    if let Err(error) = run_cli(Cli::parse()) {
        eprintln!("rollio-device-xrobot: {error}");
        std::process::exit(1);
    }
}

fn run_cli(cli: Cli) -> Result<(), Box<dyn Error>> {
    match cli.command {
        Command::Probe(args) => {
            let device =
                load_optional_device(args.config.as_deref(), args.config_inline.as_deref())?;
            let id = device
                .as_ref()
                .map(|device| device.id.as_str())
                .unwrap_or(DEFAULT_DEVICE_ID);
            if args.json {
                println!("{}", serde_json::to_string(&[id])?);
            } else {
                println!("XRoboToolkit ({id})");
            }
            Ok(())
        }
        Command::Validate(args) => validate(args),
        Command::Query(args) => query_device(args),
        Command::Run(args) => run_device(args),
    }
}

fn validate(args: ValidateArgs) -> Result<(), Box<dyn Error>> {
    let device = load_optional_device(
        args.operator.config.as_deref(),
        args.operator.config_inline.as_deref(),
    )?;
    let valid = !args.id.trim().is_empty()
        && args
            .channel_types
            .iter()
            .all(|channel| channel == "left_controller" || channel == "right_controller");
    if let Some(device) = device.as_ref() {
        RuntimeConfig::parse(device)?;
    }
    let report = serde_json::json!({
        "valid": valid,
        "id": args.id,
        "channel_types": args.channel_types,
    });
    if args.operator.json {
        println!("{}", serde_json::to_string(&report)?);
    } else if valid {
        println!("{} is valid", report["id"]);
    }
    if valid {
        Ok(())
    } else {
        Err("xrobot validate failed".into())
    }
}

fn query_device(args: QueryArgs) -> Result<(), Box<dyn Error>> {
    if let Some(device) = load_optional_device(
        args.operator.config.as_deref(),
        args.operator.config_inline.as_deref(),
    )? {
        RuntimeConfig::parse(&device)?;
    }
    let response = query::response(&args.id);
    if args.operator.json {
        println!("{}", serde_json::to_string(&response)?);
    } else {
        println!("driver: {}", response.driver);
        println!("  device {} (left_controller/right_controller)", args.id);
    }
    Ok(())
}

fn run_device(args: RunArgs) -> Result<(), Box<dyn Error>> {
    let device = load_device(args.config.as_deref(), args.config_inline.as_deref())?;
    let config = RuntimeConfig::parse(&device)?;
    if args.dry_run {
        println!(
            "xrobot dry-run: id={} controllers={} sdk={}",
            config.id,
            config
                .controllers
                .iter()
                .map(|controller| controller.channel_type.as_str())
                .collect::<Vec<_>>()
                .join(","),
            config.sdk_library.display(),
        );
        return Ok(());
    }
    run_live(config)
}

fn run_live(config: RuntimeConfig) -> Result<(), Box<dyn Error>> {
    if !config.sdk_library.is_file() {
        return Err(format!("SDK library not found: {}", config.sdk_library.display()).into());
    }
    let stop = Arc::new(AtomicBool::new(false));
    signal_hook::flag::register(signal_hook::consts::SIGINT, Arc::clone(&stop))?;
    signal_hook::flag::register(signal_hook::consts::SIGTERM, Arc::clone(&stop))?;

    let node = NodeBuilder::new()
        .signal_handling_mode(SignalHandlingMode::Disabled)
        .create::<ipc::Service>()?;
    let shutdown = open_shutdown_subscriber(&node)?;
    let publishers = open_publishers(&node, &config)?;
    let (sender, receiver) = mpsc::sync_channel(QUEUE_CAPACITY);
    let counters = Arc::new(CallbackCounters {
        sequence: AtomicU64::new(0),
        queue_drops: AtomicU64::new(0),
        last_dropped_sequence: AtomicU64::new(0),
        callback_panics: AtomicU64::new(0),
    });
    let context = Box::new(CallbackContext {
        sender,
        counters: Arc::clone(&counters),
    });
    let context_pointer = (&*context as *const CallbackContext)
        .cast_mut()
        .cast::<c_void>();

    let library = unsafe { Library::new(&config.sdk_library)? };
    let init: InitFn = unsafe { *library.get::<InitFn>(b"PXREAInit\0")? };
    let deinit: DeinitFn = unsafe { *library.get::<DeinitFn>(b"PXREADeinit\0")? };
    let mask = (PXREA_SERVER_CONNECT
        | PXREA_SERVER_DISCONNECT
        | PXREA_DEVICE_FIND
        | PXREA_DEVICE_MISSING
        | PXREA_DEVICE_CONNECT
        | PXREA_DEVICE_STATE_JSON) as c_uint;
    let init_status = unsafe { init(context_pointer, sdk_callback, mask) };
    if init_status != 0 {
        return Err(format!("PXREAInit failed with status {init_status}").into());
    }

    let mut state = RuntimeState {
        config,
        connection_state: XrConnectionState::Unknown,
        last_sdk_timestamp_ns: None,
        observed_queue_drops: 0,
        dropped_sequence_floor: None,
    };
    let result = process_loop(
        &receiver,
        &publishers,
        &shutdown,
        &stop,
        &counters,
        &mut state,
    );
    let deinit_status = unsafe { deinit() };
    drop(context);
    if deinit_status != 0 {
        tracing::warn!(
            status = deinit_status,
            "PXREADeinit returned non-zero status"
        );
    }
    if counters.callback_panics.load(Ordering::Relaxed) != 0 {
        return Err("XR callback integrity failure: callback panic".into());
    }
    result
}

fn process_loop(
    receiver: &Receiver<CallbackEvent>,
    publishers: &Publishers,
    shutdown: &ShutdownSubscriber,
    stop: &AtomicBool,
    counters: &CallbackCounters,
    state: &mut RuntimeState,
) -> Result<(), Box<dyn Error>> {
    while !stop.load(Ordering::Relaxed) && !drain_shutdown(shutdown)? {
        publish_queue_drop_safety_floor(publishers, counters, state)?;
        match receiver.recv_timeout(Duration::from_millis(10)) {
            Ok(event) => {
                publish_queue_drop_safety_floor(publishers, counters, state)?;
                handle_queued_event(event, publishers, state)?;
                loop {
                    match receiver.try_recv() {
                        Ok(event) => {
                            publish_queue_drop_safety_floor(publishers, counters, state)?;
                            handle_queued_event(event, publishers, state)?;
                        }
                        Err(TryRecvError::Empty) => break,
                        Err(TryRecvError::Disconnected) => {
                            return Err("XR callback channel disconnected".into())
                        }
                    }
                }
            }
            Err(mpsc::RecvTimeoutError::Timeout) => {}
            Err(mpsc::RecvTimeoutError::Disconnected) => {
                return Err("XR callback channel disconnected".into())
            }
        }
    }
    Ok(())
}

fn handle_queued_event(
    event: CallbackEvent,
    publishers: &Publishers,
    state: &mut RuntimeState,
) -> Result<(), Box<dyn Error>> {
    if event_is_at_or_below_drop_floor(event.sequence, state.dropped_sequence_floor) {
        return Ok(());
    }
    handle_event(event, publishers, state)
}

fn event_is_at_or_below_drop_floor(sequence: u64, floor: Option<u64>) -> bool {
    floor.is_some_and(|floor| sequence <= floor)
}

fn handle_event(
    event: CallbackEvent,
    publishers: &Publishers,
    state: &mut RuntimeState,
) -> Result<(), Box<dyn Error>> {
    match event.kind {
        EventKind::Connected => {
            state.connection_state = XrConnectionState::Connected;
            state.last_sdk_timestamp_ns = None;
            publish_invalid_inputs(
                publishers,
                event.host_realtime_us,
                event.sequence,
                state.connection_state,
            )?;
        }
        EventKind::Disconnected => {
            state.connection_state = XrConnectionState::Disconnected;
            state.last_sdk_timestamp_ns = None;
            publish_invalid_inputs(
                publishers,
                event.host_realtime_us,
                event.sequence,
                state.connection_state,
            )?;
        }
        EventKind::State => {
            if event.truncated {
                state.last_sdk_timestamp_ns = None;
                return publish_invalid_inputs(
                    publishers,
                    event.host_realtime_us,
                    event.sequence,
                    state.connection_state,
                );
            }
            let frame = match parse_frame(&event.raw_state_json) {
                Ok(frame) => frame,
                Err(_) => {
                    state.last_sdk_timestamp_ns = None;
                    return publish_invalid_inputs(
                        publishers,
                        event.host_realtime_us,
                        event.sequence,
                        state.connection_state,
                    );
                }
            };
            let Some(timestamp_ns) = frame.sdk_timestamp_ns else {
                state.last_sdk_timestamp_ns = None;
                return publish_invalid_inputs(
                    publishers,
                    event.host_realtime_us,
                    event.sequence,
                    state.connection_state,
                );
            };
            if state.last_sdk_timestamp_ns.is_some_and(|previous| {
                timestamp_ns <= previous
                    || timestamp_ns
                        .checked_sub(previous)
                        .is_none_or(|gap| gap > MAX_SDK_FRAME_GAP_NS)
            }) {
                state.last_sdk_timestamp_ns = Some(timestamp_ns);
                return publish_invalid_inputs(
                    publishers,
                    event.host_realtime_us,
                    event.sequence,
                    state.connection_state,
                );
            }
            state.last_sdk_timestamp_ns = Some(timestamp_ns);
            for controller in publishers.controllers.iter() {
                let frame = frame.controller(controller.hand);
                publish_controller_sample(
                    controller,
                    frame,
                    &state.config.basis,
                    state.connection_state,
                    event.host_realtime_us,
                    event.sequence,
                )?;
            }
        }
    }
    Ok(())
}

fn publish_controller_sample(
    publisher: &ControllerPublisher,
    frame: ControllerFrame,
    basis: &PoseBasis,
    connection_state: XrConnectionState,
    timestamp_us: u64,
    sequence: u64,
) -> Result<(), Box<dyn Error>> {
    let pose = frame.pose.and_then(|pose| basis.apply(pose).ok());
    let input = controller_input(
        timestamp_us,
        sequence,
        connection_state,
        pose.is_some(),
        frame,
    );
    publisher.input.send_copy(input)?;
    if let Some(pose) = pose {
        publisher.pose.send_copy(Pose7 {
            timestamp_us,
            values: pose,
        })?;
    }
    Ok(())
}

fn controller_input(
    timestamp_us: u64,
    sequence: u64,
    connection_state: XrConnectionState,
    tracking_valid: bool,
    frame: ControllerFrame,
) -> XrControllerInput {
    let mut buttons = 0;
    if frame.menu.unwrap_or(false) {
        buttons |= rollio_types::messages::XR_BUTTON_MENU;
    }
    if frame.axis_click.unwrap_or(false) {
        buttons |= rollio_types::messages::XR_BUTTON_AXIS_CLICK;
    }
    if frame.primary.unwrap_or(false) {
        buttons |= rollio_types::messages::XR_BUTTON_PRIMARY;
    }
    if frame.secondary.unwrap_or(false) {
        buttons |= rollio_types::messages::XR_BUTTON_SECONDARY;
    }
    XrControllerInput {
        timestamp_us,
        sequence,
        connection_state,
        tracking_valid: u8::from(tracking_valid),
        reserved: [0; 2],
        buttons_bitset: buttons,
        trigger: frame.trigger.unwrap_or(0.0).clamp(0.0, 1.0) as f32,
        grip: frame.grip.unwrap_or(0.0).clamp(0.0, 1.0) as f32,
        joystick_x: frame.joystick_x.unwrap_or(0.0).clamp(-1.0, 1.0) as f32,
        joystick_y: frame.joystick_y.unwrap_or(0.0).clamp(-1.0, 1.0) as f32,
    }
}

fn publish_invalid_inputs(
    publishers: &Publishers,
    timestamp_us: u64,
    sequence: u64,
    connection_state: XrConnectionState,
) -> Result<(), Box<dyn Error>> {
    let input = XrControllerInput {
        timestamp_us,
        sequence,
        connection_state,
        ..Default::default()
    };
    for publisher in &publishers.controllers {
        publisher.input.send_copy(input)?;
    }
    Ok(())
}

fn publish_queue_drop_safety_floor(
    publishers: &Publishers,
    counters: &CallbackCounters,
    state: &mut RuntimeState,
) -> Result<(), Box<dyn Error>> {
    let drops = counters.queue_drops.load(Ordering::Acquire);
    if drops <= state.observed_queue_drops {
        return Ok(());
    }
    state.observed_queue_drops = drops;
    let dropped_sequence = counters.last_dropped_sequence.load(Ordering::Acquire);
    state.dropped_sequence_floor = Some(
        state
            .dropped_sequence_floor
            .unwrap_or_default()
            .max(dropped_sequence),
    );
    state.last_sdk_timestamp_ns = None;
    publish_invalid_inputs(
        publishers,
        now_realtime_us(),
        dropped_sequence,
        state.connection_state,
    )
}

unsafe extern "C" fn sdk_callback(
    context: *mut c_void,
    event_type: CallbackEventType,
    status: c_int,
    user_data: *mut c_void,
) {
    let result = std::panic::catch_unwind(std::panic::AssertUnwindSafe(|| unsafe {
        callback_inner(context, event_type.0, status, user_data)
    }));
    if result.is_err() && !context.is_null() {
        let context = unsafe { &*context.cast::<CallbackContext>() };
        context
            .counters
            .callback_panics
            .fetch_add(1, Ordering::Relaxed);
    }
}

unsafe fn callback_inner(
    context: *mut c_void,
    event_type: c_int,
    _status: c_int,
    user_data: *mut c_void,
) {
    if context.is_null() {
        return;
    }
    let context = &*context.cast::<CallbackContext>();
    let sequence = context.counters.sequence.fetch_add(1, Ordering::Relaxed) + 1;
    let (kind, raw_state_json, truncated) = match event_type {
        PXREA_DEVICE_STATE_JSON if !user_data.is_null() => {
            let state = &*user_data.cast::<PxreaDevStateJson>();
            let (json, truncated) = fixed_c_string(&state.state_json);
            (EventKind::State, json, truncated)
        }
        PXREA_SERVER_CONNECT | PXREA_DEVICE_FIND | PXREA_DEVICE_CONNECT => {
            (EventKind::Connected, String::new(), false)
        }
        PXREA_SERVER_DISCONNECT | PXREA_DEVICE_MISSING => {
            (EventKind::Disconnected, String::new(), false)
        }
        _ => return,
    };
    let event = CallbackEvent {
        sequence,
        kind,
        host_realtime_us: now_realtime_us(),
        truncated,
        raw_state_json,
    };
    if let Err(TrySendError::Full(_event) | TrySendError::Disconnected(_event)) =
        context.sender.try_send(event)
    {
        context
            .counters
            .last_dropped_sequence
            .fetch_max(sequence, Ordering::Release);
        // Publish the sequence before incrementing the drop counter. The
        // consumer acquires the counter first; reversing this order can make
        // it observe a new count with the old floor and never revisit it.
        context.counters.queue_drops.fetch_add(1, Ordering::Release);
    }
}

fn now_realtime_us() -> u64 {
    SystemTime::now()
        .duration_since(UNIX_EPOCH)
        .unwrap_or_default()
        .as_micros()
        .min(u128::from(u64::MAX)) as u64
}

fn fixed_c_string<const N: usize>(value: &[c_char; N]) -> (String, bool) {
    let bytes = unsafe { slice::from_raw_parts(value.as_ptr().cast::<u8>(), N) };
    match bytes.iter().position(|byte| *byte == 0) {
        Some(length) => (
            String::from_utf8_lossy(&bytes[..length]).into_owned(),
            false,
        ),
        None => (String::from_utf8_lossy(bytes).into_owned(), true),
    }
}

fn open_publishers(
    node: &Node<ipc::Service>,
    config: &RuntimeConfig,
) -> Result<Publishers, Box<dyn Error>> {
    let controllers = config
        .controllers
        .iter()
        .map(|controller| {
            let pose_name: ServiceName = channel_state_service_name(
                &config.bus_root,
                &controller.channel_type,
                RobotStateKind::Pose.topic_suffix(),
            )
            .as_str()
            .try_into()?;
            let pose_service = node
                .service_builder(&pose_name)
                .publish_subscribe::<Pose7>()
                .subscriber_max_buffer_size(STATE_BUFFER)
                .history_size(STATE_BUFFER)
                .max_publishers(STATE_MAX_PUBLISHERS)
                .max_subscribers(STATE_MAX_SUBSCRIBERS)
                .max_nodes(STATE_MAX_NODES)
                .open_or_create()?;
            let input_name: ServiceName =
                channel_controller_input_service_name(&config.bus_root, &controller.channel_type)
                    .as_str()
                    .try_into()?;
            let input_service = node
                .service_builder(&input_name)
                .publish_subscribe::<XrControllerInput>()
                .subscriber_max_buffer_size(STATE_BUFFER)
                .history_size(STATE_BUFFER)
                .max_publishers(STATE_MAX_PUBLISHERS)
                .max_subscribers(STATE_MAX_SUBSCRIBERS)
                .max_nodes(STATE_MAX_NODES)
                .open_or_create()?;
            Ok(ControllerPublisher {
                hand: controller.hand,
                pose: pose_service.publisher_builder().create()?,
                input: input_service.publisher_builder().create()?,
            })
        })
        .collect::<Result<Vec<_>, Box<dyn Error>>>()?;
    Ok(Publishers { controllers })
}

fn open_shutdown_subscriber(
    node: &Node<ipc::Service>,
) -> Result<ShutdownSubscriber, Box<dyn Error>> {
    let name: ServiceName = CONTROL_EVENTS_SERVICE.try_into()?;
    let service = node
        .service_builder(&name)
        .publish_subscribe::<ControlEvent>()
        .max_publishers(CONTROL_EVENTS_MAX_PUBLISHERS)
        .max_subscribers(CONTROL_EVENTS_MAX_SUBSCRIBERS)
        .max_nodes(CONTROL_EVENTS_MAX_NODES)
        .open_or_create()?;
    Ok(service.subscriber_builder().create()?)
}

fn drain_shutdown(subscriber: &ShutdownSubscriber) -> Result<bool, Box<dyn Error>> {
    while let Some(sample) = subscriber.receive()? {
        if matches!(*sample.payload(), ControlEvent::Shutdown) {
            return Ok(true);
        }
    }
    Ok(false)
}

#[cfg(test)]
mod tests {
    use super::*;
    use rollio_device_xrobot::frame::ControllerFrame;

    #[test]
    fn controller_input_clamps_analogs_and_sets_all_button_bits() {
        let input = controller_input(
            1,
            2,
            XrConnectionState::Connected,
            true,
            ControllerFrame {
                trigger: Some(2.0),
                grip: Some(-1.0),
                joystick_x: Some(2.0),
                joystick_y: Some(-2.0),
                menu: Some(true),
                axis_click: Some(true),
                primary: Some(true),
                secondary: Some(true),
                ..Default::default()
            },
        );
        assert_eq!(input.buttons_bitset, 0b1111);
        assert_eq!(input.trigger, 1.0);
        assert_eq!(input.grip, 0.0);
        assert_eq!(input.joystick_x, 1.0);
        assert_eq!(input.joystick_y, -1.0);
        assert_eq!(input.tracking_valid, 1);
    }

    #[test]
    fn queue_drop_floor_discards_older_queued_events() {
        assert!(!event_is_at_or_below_drop_floor(9, None));
        assert!(event_is_at_or_below_drop_floor(9, Some(9)));
        assert!(event_is_at_or_below_drop_floor(8, Some(9)));
        assert!(!event_is_at_or_below_drop_floor(10, Some(9)));
    }
}
