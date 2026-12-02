# Testing

All test entry points go through **`./build.py test`**. The build script fans
out to language-specific runners and skips runtime tests when cross-compiling
to a non-executable arch.

## Quick reference

```bash
./build.py test                    # everything (host arch)
./build.py test --lang rust        # cargo test only
./build.py test --lang cpp         # ctest only
./build.py test --lang ui          # npm test (terminal + web)
./build.py test --lang python      # pytest
./build.py test --arch arm64       # compile-only on amd64 host
```

Lint (separate verb):

```bash
./build.py lint
./build.py lint --lang rust
```

## Rust (`--lang rust`)

- **`cargo test`** for the workspace (shared `target/` directory)
- Notable suites:
  - **`rollio-types/tests/config.rs`** — parses `config/config.example.toml`,
    validation edge cases, schema round-trips
  - **`controller`** — collect/setup integration with pseudo configs
  - Per-crate unit tests alongside sources

Requires Rust **1.88+**. Clippy runs under `./build.py lint`, not `test`.

## C++ (`--lang cpp`)

- **`ctest`** in `cameras/build-<arch>-<type>/` after CMake configure
- Camera driver unit tests (V4L2 mocks, RealSense stubs where applicable)

Configure/build happens as part of `./build.py build --lang cpp`.

## UI (`--lang ui`)

- **`ui/terminal`**: `npm test` (Vitest/Jest-style component tests)
- **`ui/web`**: `npm test` (setup/collect React tests)

Requires `npm ci` during `./build.py build --lang ui`.

## Python (`--lang python`)

- **`pytest`** at repo root (`pyproject.toml` / `uv.lock`)
- Covers packaging helpers, scripts, and Python driver smoke tests

## Integration / smoke without pytest

Hardware-free end-to-end check:

```bash
./build.py build
eval "$(./build.py env)"
rollio collect --config config/config.minimal-demo.toml
# Press s / s / s to record and keep one episode; x double-tap to abort
```

CI runs `./build.py test` on the unified builder image after lint.

## Pre-commit

[`.pre-commit-config.yaml`](../.pre-commit-config.yaml) hooks mirror subsets of
lint (format, basic checks). Full gate is CI `./build.py lint && ./build.py test`.

## Test utilities in-tree

| Crate | Purpose |
| --- | --- |
| `test/test-publisher` | Synthetic iceoryx2 publisher for bus debugging |
| `test/bus-tap` | Subscribe/inspect topics |
| `test/iox2-perf` | IPC performance experiments |

These are not run by default in `./build.py test` unless covered by workspace
`cargo test` membership.

## Adding tests

- **Config/schema changes:** extend `rollio-types/tests/config.rs` and keep
  `config/config.example.toml` valid.
- **New device driver:** add `probe`/`query` JSON golden tests + optional
  pseudo-style integration in controller tests.
- **UI protocol changes:** update `ui/web` tests and
  [`websocket-protocol.md`](websocket-protocol.md).

Prefer tests that exercise **real config parsing and IPC contracts** over
mock-heavy unit tests that duplicate type definitions.
