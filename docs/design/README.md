# Design documentation

This directory holds **architecture and behavior specs** for Rollio — how the
multi-process framework fits together, how episodes flow through the pipeline,
and how we build, version, configure, and test the codebase.

These docs are **normative for new development**. When behavior in code and
design docs disagree, treat the mismatch as a bug (either fix the code or update
the doc in the same change).

## Document map

| Document | What it covers |
| --- | --- |
| [support.md](support.md) | Supported platforms, devices, codecs, formats, storage |
| [cora.md](cora.md) | Cora SDK packaging, bridge + relay architecture, setup step, configuration |
| [concept.md](concept.md) | Conceptual models: device, encoder, assembler, storage |
| [frameworks.md](frameworks.md) | Full architecture diagram, executables, IPC contracts |
| [episode.md](episode.md) | Episode lifecycle, trigger/abort FSM, keep vs discard |
| [develop.md](develop.md) | Build choices, submodules, CI/devcontainer parity, releases |
| [version.md](version.md) | Git-tag version derivation and packaging formats |
| [config.md](config.md) | Project config schema, generation, validation |
| [tests.md](tests.md) | Test layers and how `./build.py test` runs them |
| [websocket-protocol.md](websocket-protocol.md) | HTTP bootstrap + preview/control WebSocket wire format |
| [xrobot-controller-interface.md](xrobot-controller-interface.md) | 已确认的通用 XR 控制器 topic 与 typed 输入契约 |
| [xrobot-teleop-router-decoupling.md](xrobot-teleop-router-decoupling.md) | XRobot、全局遥操协调器与通用 follower 的解耦设计 |

## Historical plans

Sprint plans and implementation roadmaps live under **[legacy/](legacy/)**. They
record *how* features were phased in; for *what* the system does today, prefer
the documents above.

## Related references (not superseded)

- [user-story.md](user-story.md) — operator-facing user stories
