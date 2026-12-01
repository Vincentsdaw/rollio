# rollio-types

Shared **`serde`** schemas for **configuration** (what `rollio.toml` / wizard materialize into) and **ICE payloads** (what actually rides the shared-memory services). Almost every binary depends on this crate — it is the vocabulary of the system.

---

## Concepts & behaviors

### Why split `rollio-types` and `rollio-bus`?

- **`rollio-types`** answers *what shape is the message?* (`Pose7`, `EpisodeCommand`, `BinaryDeviceConfig`, …).
- **`rollio-bus`** answers *what string names the service?* (`control/events`, `{bus_root}/…`).

Keeping them separate lets drivers in other languages depend on a **mirrored** naming module without pulling the whole Rust type graph.

### Configuration vs runtime messages

| Area | Examples in this crate |
|------|------------------------|
| **Project / device config** | `ProjectConfig`, `BinaryDeviceConfig`, encoder/assembler/teleop slices. |
| **ICE payloads** | `ControlEvent`, `EpisodeCommand`, `JointVector15`, `CameraFrameHeader`, … |

Changes here ripple to **every** producer/consumer — treat field additions as protocol upgrades.

### Helper binary: `rollio-config`

Built from [`src/bin/rollio-config.rs`](src/bin/rollio-config.rs). Dev-focused utilities (dump/validate workflows — see **`--help`** after build). **Not** part of the capture hot path.

---

## iceoryx2

This crate defines **types only**; it never opens iceoryx2 itself. Service strings live in [`rollio-bus`](../rollio-bus/README.md).

---

## Lifecycle

Compiled into dependents. **`rollio-config`** is optional output of the same crate graph.

---

## Built product & dependencies

- **Artifacts:** library + optional **`rollio-config`** binary.
- **APT / system:** Rust toolchain only.

## Configuration

This crate defines **`ProjectConfig`** and all nested types. Canonical annotated
example with every key and default:

[`config/config.example.toml`](../config/config.example.toml)

Top-level shape:

```toml
project_name = "default"         # default
mode = "teleop"                  # default: teleop | intervention

[episode]
format = "lerobot-v2.1"          # default
fps = 30                         # default
chunk_size = 1000                # default

[controller]
shutdown_timeout_ms = 30000      # default
child_poll_interval_ms = 100     # default

[visualizer]
port = 19090                     # default

[[devices]]                      # + [[devices.channels]], [[pairings]]
[ui]                             # trigger_key = "s", abort_key = "x", http_port = 3000
[assembler]                      # staging_dir, missing_eos_timeout_ms, staging_slots
[storage]                        # backend, output_path, queue_size
[monitor]                        # metrics_frequency_hz, thresholds.*
[runtime]                        # advanced_pipeline_logs = false
```

Validation: `rollio-types/tests/config.rs` loads `config.example.toml` verbatim.

## See also

- [`rollio-bus`](../rollio-bus/README.md), [`docs/design/config.md`](../docs/design/config.md).
