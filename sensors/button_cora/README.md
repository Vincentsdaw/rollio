# button-cora

rollio cora device driver. Subscribes to a `std_msgs/Bool` button topic relayed
by `rollio-cora-bridge` (no DDS participant of its own), runs a double-click /
edge FSM, and publishes `EpisodeCommand` on `control/episode-command`.

- Single click (release, then `double_click_window_ms` elapses) → `Trigger`.
- Double click (two releases within the window) → `Abort`.

Replaces the standalone `clapper` subproject (design
`docs/design/legacy/2026-06-10-cora-bridge-redesign.md` §4.2). One process = one topic.

## CLI
- `probe --json` — list discovered `Bool` topics from the bridge.
- `query --json <id>` — channel descriptor (episode-trigger role).
- `validate <id> --channel-type button` — declarative validation.
- `run --config-inline <TOML>` — relay-subscribe + drive the FSM.
- `selftest --topic <T> [--secs N]` — live decode acceptance harness.

Bool is a fixed-layout CDR (4-byte encapsulation header + 1 data byte), so decode
is pure Rust — this crate does not link the Cora SDK.
