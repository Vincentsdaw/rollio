from pathlib import Path

from buildlib import airbot


def test_purge_native_cache_removes_only_airbot_outputs(tmp_path: Path) -> None:
    stale_paths = [
        tmp_path / "release/build/airbot_play_rust-deadbeef",
        tmp_path / "release/.fingerprint/airbot_play_rust-deadbeef",
        tmp_path / "release/deps/libairbot_play_rust-deadbeef.rlib",
        tmp_path / "aarch64-unknown-linux-gnu/release/build/airbot_play_rust-cafebabe",
    ]
    preserved_paths = [
        tmp_path / "release/build/rollio_types-deadbeef",
        tmp_path / "release/deps/librollio_types-deadbeef.rlib",
    ]

    for path in stale_paths + preserved_paths:
        if path.suffix:
            path.parent.mkdir(parents=True, exist_ok=True)
            path.write_bytes(b"cached")
        else:
            path.mkdir(parents=True, exist_ok=True)

    airbot.purge_native_cache(tmp_path)

    assert all(not path.exists() for path in stale_paths)
    assert all(path.exists() for path in preserved_paths)
