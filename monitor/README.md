# rollio-monitor

Future **health / metrics** hub: watch child processes or bus traffic, compare against `ProjectConfig` thresholds, and surface warnings in the UI (described at a high level in [`docs/design/legacy/components.md`](../docs/design/legacy/components.md)).

---

## Concepts & behaviors (today)

The crate is **wired in the workspace** but the **binary is a stub**: it prints its package name and exits. **`rollio`** does **not** spawn it yet.

There is **no CLI surface** beyond that print — treat this README as intent, not shipped behavior.

---

## iceoryx2

**None today.** A future implementation would likely subscribe to metric services (TBD) rather than raw episode data.

---

## Lifecycle

Not started by orchestration.

---

## Built product & dependencies

**Binary:** `rollio-monitor` (stub). `Cargo.toml` already lists `iceoryx2` / `rollio-types` for upcoming work.

## Configuration

Future `[monitor]` section (parsed today; not yet acted on by a running process):

```toml
[monitor]
metrics_frequency_hz = 1.0       # default — poll interval for threshold checks

[monitor.thresholds."camera_top".actual_fps]
explanation = "Top camera FPS dropped below target"
lt = 28.0                        # example — gt, gte, lte, inside, outside, occurred, gap, repeated
```

Threshold keys are grouped by `process_id` then metric name.

## See also

- [`docs/design/frameworks.md`](../docs/design/frameworks.md).
