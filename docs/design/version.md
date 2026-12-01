# Version management

Rollio uses a **single git-derived version** shared by Rust binaries, Debian
packages, and Python wheels — setuptools_scm-style, implemented in both Python
and Rust.

## Source of truth

**Git tags** named `vX.Y.Z` or `X.Y.Z` mark releases. Between tags, `git
describe --tags --long --dirty` produces dev versions.

Precedence (highest wins):

1. `ROLLIO_VERSION` / `DEB_VERSION` environment overrides
2. `CI_COMMIT_TAG` on tagged CI jobs
3. `git describe --tags --long --dirty`
4. Committed `VERSION` file (fallback)
5. `0.0.0` if git is unavailable

Implementation:

- Python: [`buildlib/version.py`](../buildlib/version.py)
- Rust: [`build-info/build.rs`](../build-info/build.rs) (same rules for bare `cargo build`)

Query locally:

```bash
./build.py version                  # all formats
./build.py version --field rollio   # 1.4.2-dev.3+gabc1234
./build.py version --field deb      # 1.4.2~dev3.gabc1234
./build.py version --field pep440   # 1.4.2.dev3+gabc1234
rollio --version                    # rollio field on built binary
```

## Rendered formats

| Context | On tag `1.4.2` | Off-tag (7 commits after tag, sha `abc1234`) |
| --- | --- | --- |
| **rollio** (CLI `--version`, UI) | `1.4.2` | `1.4.2-dev.7+gabc1234` |
| **deb** (Debian policy) | `1.4.2` | `1.4.2~dev7.gabc1234` (`~` sorts below release) |
| **pep440** (Python wheels) | `1.4.2` | `1.4.2.dev7+gabc1234` |

Dirty working trees append `.dirty` to the local suffix.

## Cargo.toml placeholders

`[package] version = "0.0.0"` in workspace crates is a **static placeholder**.
The real version is injected at build time via the `build-info` crate — do not
hand-edit crate versions for releases.

## CI release flow

1. Merge to `main` with conventional commits.
2. Tag `vX.Y.Z` and push.
3. GitLab **release** job runs `./build.py package --release` with
   `CI_COMMIT_TAG` set.
4. Artifacts upload to the project registry; release notes may reference
   [`docs/release-notes/`](../release-notes/).

Dev builds on branches still produce installable debs/wheels with `-dev.N`
suffixes so multiple CI artifacts remain distinguishable.

## Packaging without recompile

`./build.py package` is **pure packaging** — it assumes `./build.py build` was
already run with matching `--release` and `--arch`. Version strings are read at
package time from the same `buildlib/version.py` logic.
