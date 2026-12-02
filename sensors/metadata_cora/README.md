# metadata-cora

rollio device driver: relays `sensor_msgs/CameraInfo` and `tf2_msgs/TFMessage`
ROS topics from the local `rollio-cora-bridge` (via iceoryx2), decodes the raw
CDR frames standalone (NO DDS participant — uses the generated
`*PubSubType::deserialize` on raw bytes), aggregates them into the latched
recording-metadata snapshot, and publishes the snapshot on
`RECORDING_METADATA_SERVICE` for the episode assembler to inject into every
recorded MCAP.

This replaces the legacy `metadata-writer-cora` singleton (which owned its
own DDS participant). The aggregator JSON wire format is unchanged.

## CLI

* `rollio-device-metadata-cora probe [--json]` — asks the bridge for its
  discovery snapshot and lists one entry per `CameraInfo` / `TFMessage` topic.
  Each entry carries `channel_kind` (`"camera_info"` or `"tf_static"`) so the
  setup UI can group topics by their decode role.
* `rollio-device-metadata-cora validate <id> [--channel-type metadata] [--json]`
  — declarative; accepts only the `metadata` channel_type.
* `rollio-device-metadata-cora query <id> [--json]` — emits the standard
  device-query response with a single `metadata` channel.
* `rollio-device-metadata-cora run --config <PATH>` (or `--config-inline`) —
  per enabled channel: `relay_subscribe(cora_topic)` → worker thread polling
  the relay subscriber → decode via the matching kind → fold into a shared
  `MetadataState`. Main thread re-publishes the latched `RecordingMetadata`
  snapshot every 100 ms whenever the state revision changes.
* `rollio-device-metadata-cora selftest [--camera-info <topic>] [--tf <topic>]
  [--secs 3]` — P5 live acceptance harness. PASS when at least one frame
  decoded and none failed across the provided topic(s).

## Channel extra

Each `[[channels]]` entry must define:

| key            | type   | meaning                                      |
| -------------- | ------ | -------------------------------------------- |
| `cora_topic`   | string | ROS topic name the bridge will relay         |
| `channel_kind` | string | `"camera_info"` or `"tf_static"`             |

See `config.example.toml` for a complete sample.

## Runtime requirements

The binary links the cora SDK (for the generated `CameraInfoPubSubType` /
`TFMessagePubSubType`), so deploy with
`LD_LIBRARY_PATH=/opt/cora/lib:/opt/robot_app/lib` on aarch64 robots.

It does NOT create a DDS participant of its own.
