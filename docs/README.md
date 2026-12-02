# Documentation

Rollio documentation lives under **`docs/`**. The repository root
[`README.md`](../README.md) is the operator and contributor entry point;
this file describes how the rest of the tree is organized.

## Layout

| Path | Purpose |
| --- | --- |
| **[design/](design/)** | Normative architecture and behavior specs — platforms, process graph, episodes, config schema, build/release practices, testing. Start at [design/README.md](design/README.md). |
| **[assets/](assets/)** | Images and diagrams for README and setup guides (`assets/setup/`, `assets/demo/`). |
| **[release-notes/](release-notes/)** | Per-release markdown (`vX.Y.Z.md`). The GitLab release job ([`scripts/ci_publish_gitlab_release.py`](../scripts/ci_publish_gitlab_release.py)) uses these as the release description when a tag matches. |
| **[episode-timestamp-misalignment.md](episode-timestamp-misalignment.md)** | Root-cause report for a specific encoder/assembler timing investigation. |

## Design docs (`docs/design/`)

Active, normative documents sit at the top level of [design/](design/):

| Document | Topic |
| --- | --- |
| [support.md](design/support.md) | Supported platforms, devices, codecs, formats, storage |
| [concept.md](design/concept.md) | Device, encoder, assembler, storage models |
| [frameworks.md](design/frameworks.md) | Process architecture, executables, IPC |
| [episode.md](design/episode.md) | Episode lifecycle, trigger/abort, keep vs discard |
| [develop.md](design/develop.md) | Build, packaging, CI, install, start-at-boot service |
| [version.md](design/version.md) | Git-tag versioning and release flow |
| [config.md](design/config.md) | Project config schema and validation |
| [tests.md](design/tests.md) | Test layers and `./build.py test` |
| [websocket-protocol.md](design/websocket-protocol.md) | HTTP bootstrap + preview/control WebSocket wire format |
| [user-story.md](design/user-story.md) | Operator-facing user stories |
| [xrobot-controller-interface.md](design/xrobot-controller-interface.md) | 已确认的通用 XR 控制器 topic 与 typed 输入契约 |
| [xrobot-teleop-router-decoupling.md](design/xrobot-teleop-router-decoupling.md) | XRobot、全局遥操协调器与通用 follower 的解耦设计 |

**[design/legacy/](design/legacy/)** holds superseded sprint plans, one-off
redesign notes, and incident write-ups. Do not treat legacy files as current
spec unless linked explicitly from an active design doc.

## Release notes

Before tagging `vX.Y.Z`, add or update `docs/release-notes/vX.Y.Z.md`. On tag
push, CI uploads package artifacts and creates a GitLab release whose
description is the contents of that file (falling back to a one-line default
if missing).

## Elsewhere in the repo

- **[`AGENTS.md`](../AGENTS.md)** — build/test/lint commands and devcontainer
  caveats for agents and contributors.
- **[`packaging.md`](../packaging.md)** — `.deb` FHS layout and operator install
  detail (complements [design/develop.md](design/develop.md)).
- **Per-crate `README.md` files** — module intros and config examples; link back
  to [design/](design/) where relevant.
