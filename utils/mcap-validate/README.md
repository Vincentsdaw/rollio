# mcap-validate

Rust port of [`../py/validation.py`](../py/README.md) with batch parallelism.
Validates one MCAP file or a tree of `*.mcap` files against a per-station
spec TOML from [`../../configs/`](../../configs/README.md).

## Build

```sh
cargo build --release
# binary: target/release/mcap-validate
```

## Use

```sh
# single file (uses built-in episode quality defaults when --spec is omitted)
mcap-validate path/to/recording.mcap

# copy the full annotated template (metadata, channels, constraints, quality)
mcap-validate --write-spec my-station-spec.toml

# validate against a station spec
mcap-validate path/to/recording.mcap --spec my-station-spec.toml

# show per-check PASS/FAIL lines; add --verbose for failure details
mcap-validate path/to/recording.mcap --verbose

# directory, parallel, JSON-Lines output
mcap-validate path/to/recordings/ \
    --spec my-station-spec.toml \
    --format json --jobs 8

# all three formats at once
mcap-validate path/ --spec spec.toml --format text --format json --format summary
```

The annotated template with every supported option is
[`spec_template.toml`](spec_template.toml).

Exit code is 0 if every file passed, 1 otherwise. `--no-constraints` skips the
sync_group / tf_pair checks. `--fail-fast` stops scheduling new files after the
first failure. `--no-color` disables ANSI colors; `--verbose` prints failure
details and extended quality stats.

## Vendored flatbuffer code

`src/fbs/*_generated.rs` is the verbatim output of `flatc --rust` against the
Foxglove `.fbs` schemas. They are declared at crate root via `#[path]` in
`src/lib.rs` because flatc-generated code refers to its sibling modules as
`crate::Foo_generated::*`. To upgrade schemas, drop fresh files into
`src/fbs/` (and add `#[path]` lines to `lib.rs` if any new generated files
were added).
