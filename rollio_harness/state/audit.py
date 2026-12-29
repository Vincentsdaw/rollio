import json
from collections.abc import Iterable
from hashlib import sha256
from pathlib import Path


def digest(path: Path) -> str:
    h = sha256()
    with path.open("rb") as stream:
        for block in iter(lambda: stream.read(1048576), b""):
            h.update(block)
    return h.hexdigest()


def export_bundle(files: Iterable[Path], dest: Path) -> str:
    dest.mkdir(parents=True, exist_ok=False)
    manifest = {}
    for path in files:
        if (
            not path.is_file()
            or path.is_symlink()
            or path.name in manifest
            or path.name == "manifest.json"
        ):
            raise ValueError("invalid evidence file")
        copy = dest / path.name
        with copy.open("xb") as target, path.open("rb") as stream:
            import shutil

            shutil.copyfileobj(stream, target)
        manifest[path.name] = digest(copy)
        copy.chmod(0o444)
    if not manifest:
        raise ValueError("empty evidence")
    index = dest / "manifest.json"
    index.write_text(json.dumps(manifest, sort_keys=True))
    index.chmod(0o444)
    dest.chmod(0o555)
    return digest(index)


def verify_bundle(dest: Path, expected_sha256: str) -> bool:
    try:
        index = dest / "manifest.json"
        if index.is_symlink() or digest(index) != expected_sha256:
            return False
        files = json.loads(index.read_bytes())
        return (
            bool(files)
            and {f.name for f in dest.iterdir()} == set(files) | {"manifest.json"}
            and all(
                Path(k).name == k and not (dest / k).is_symlink() and digest(dest / k) == v
                for k, v in files.items()
            )
        )
    except (OSError, ValueError, TypeError, AttributeError):
        return False
