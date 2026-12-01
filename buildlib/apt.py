"""Apt helpers shared by `deps` and the arm64 sysroot overlay.

Two responsibilities, both ported from the former shell scripts:

* `ensure_cross_apt` -- the cross-apt preflight (was `scripts/check-cross-apt.sh`):
  register the foreign arch, add a Rollio-owned ubuntu-ports source, warn about
  sources missing an `Architectures:` constraint, and canary-check resolution.
* `download_debs` -- fetch a fixed set of `.deb`s from an isolated deb822 source
  (jammy ports / main) into a directory, used to overlay the external arm64
  rootfs with the `-dev` stack `dr-system` does not ship.

`sudo_prefix()` collapses the `SUDO=()` bash idiom: empty when already root
(CI containers run as root), `["sudo"]` otherwise.
"""

from __future__ import annotations

import os
import re
import subprocess
from pathlib import Path

from . import shell

_APT_SOURCES = Path("/etc/apt/sources.list")
_APT_SOURCES_D = Path("/etc/apt/sources.list.d")

_DEFAULT_PORTS_MIRROR = "https://ports.ubuntu.com/ubuntu-ports"


def sudo_prefix() -> list[str]:
    """`[]` when running as root, else `["sudo"]`."""
    return [] if os.geteuid() == 0 else ["sudo"]


def ports_mirror() -> str:
    return os.environ.get("ROLLIO_UBUNTU_PORTS_MIRROR", _DEFAULT_PORTS_MIRROR)


def main_mirror() -> str:
    return os.environ.get("ROLLIO_UBUNTU_MIRROR", "https://archive.ubuntu.com/ubuntu")


def deb822_source(uri: str, arch: str, *, suites: str, components: str) -> str:
    """Render a deb822 `.sources` stanza constrained to a single arch."""
    return (
        "Types: deb\n"
        f"URIs: {uri}\n"
        f"Suites: {suites}\n"
        f"Components: {components}\n"
        f"Architectures: {arch}\n"
        "Signed-By: /usr/share/keyrings/ubuntu-archive-keyring.gpg\n"
    )


def _foreign_arches() -> list[str]:
    out = shell.capture(["dpkg", "--print-foreign-architectures"])
    return out.split() if out else []


def _detect_codename() -> str:
    data: dict[str, str] = {}
    try:
        for line in Path("/etc/os-release").read_text().splitlines():
            if "=" in line:
                key, val = line.split("=", 1)
                data[key] = val.strip().strip('"').strip("'")
    except OSError:
        pass
    return data.get("VERSION_CODENAME") or data.get("UBUNTU_CODENAME") or ""


def _arch_already_served(target_arch: str) -> bool:
    """True if any apt source already provides `target_arch` (deb822
    `Architectures:` or one-line `deb [arch=...]`)."""
    files: list[Path] = []
    if _APT_SOURCES.is_file():
        files.append(_APT_SOURCES)
    if _APT_SOURCES_D.is_dir():
        files.extend(sorted(_APT_SOURCES_D.iterdir()))
    arch_line = re.compile(
        rf"^[ \t]*Architectures:[ \t]+(.*[ \t])?{re.escape(target_arch)}([ \t]|$)", re.M
    )
    deb_line = re.compile(
        rf"^[ \t]*deb[ \t]+\[[^]]*arch=[^]]*{re.escape(target_arch)}([,\s]|\])", re.M
    )
    for f in files:
        try:
            text = f.read_text()
        except OSError:
            continue
        if arch_line.search(text) or deb_line.search(text):
            return True
    return False


def _warn_missing_arch_constraint(target_arch: str) -> None:
    """Warn (only) about apt sources without an `Architectures:` constraint.

    Without it apt fans every registered arch over every source, producing 404
    noise during `apt-get update` -- cosmetic, not fatal.
    """
    bad: list[str] = []
    if _APT_SOURCES_D.is_dir():
        for f in sorted(_APT_SOURCES_D.glob("*.sources")):
            try:
                text = f.read_text()
            except OSError:
                continue
            if re.search(r"^Types:[ \t]+deb([ \t]|$)", text, re.M) and not re.search(
                r"^Architectures:", text, re.M
            ):
                bad.append(str(f))
    list_files: list[Path] = []
    if _APT_SOURCES_D.is_dir():
        list_files.extend(sorted(_APT_SOURCES_D.glob("*.list")))
    if _APT_SOURCES.is_file():
        list_files.append(_APT_SOURCES)
    for f in list_files:
        try:
            text = f.read_text()
        except OSError:
            continue
        if re.search(r"^[ \t]*deb[ \t]+(\[[^]]*\][ \t]+)?https?://", text, re.M) and not re.search(
            r"^[ \t]*deb[ \t]+\[[^]]*arch=", text, re.M
        ):
            bad.append(str(f))
    if bad:
        shell.warn("apt sources missing 'Architectures:' constraint:")
        for b in bad:
            shell.warn(f"  {b}")
        shell.warn(
            f"these will emit 404 noise during 'apt-get update'; constrain each "
            f"source to the arch its mirror serves (amd64 for the main archive, "
            f"{target_arch} for ubuntu-ports)."
        )


def ensure_cross_apt(target_arch: str, host_arch: str) -> None:
    """Prepare the host apt config to cross-install `target_arch` packages.

    Auto-skips for native builds. arm64 is the only supported cross target.
    Mirrors the old `scripts/check-cross-apt.sh` preflights 1-4.
    """
    if target_arch == host_arch:
        return
    if target_arch != "arm64":
        shell.die(f"unsupported cross TARGET_ARCH={target_arch}; only arm64 setup is implemented")

    codename = _detect_codename()
    if not codename:
        shell.die("failed to detect Ubuntu codename from /etc/os-release")

    ports_source = f"/etc/apt/sources.list.d/rollio-ubuntu-ports-{target_arch}.sources"
    changed = False

    # 1/4: foreign-arch registration.
    if target_arch not in _foreign_arches():
        shell.log(f"Registering {target_arch} as a foreign dpkg architecture...")
        shell.run([*sudo_prefix(), "dpkg", "--add-architecture", target_arch])
        changed = True

    # 2/4: target apt source.
    if not _arch_already_served(target_arch):
        shell.log(f"Writing {ports_source} for Ubuntu {codename} {target_arch} packages...")
        src = deb822_source(
            ports_mirror(),
            target_arch,
            suites=f"{codename} {codename}-updates {codename}-backports {codename}-security",
            components="main restricted universe multiverse",
        )
        # `tee` so the redirect target is created with root privileges; swallow
        # the echoed content via capture.
        shell.run([*sudo_prefix(), "tee", ports_source], input_text=src, capture=True)
        changed = True

    # 3/4: warn-only Architectures: scan.
    _warn_missing_arch_constraint(target_arch)

    # 4/4: canary. Only meaningful when we did not just mutate apt config (the
    # caller's next step is `apt-get update`, so a stale cache is expected then).
    if not changed:
        res = shell.run(
            ["apt-cache", "show", f"libc6:{target_arch}"],
            check=False,
            capture=True,
            quiet=True,
        )
        if res.returncode != 0:
            shell.die(
                f"build.py deps --arch {target_arch}: {target_arch} is registered, but "
                f"libc6:{target_arch} is not resolvable. Run `apt-get update` and verify a "
                f"{target_arch}-serving source (e.g. ubuntu-ports) is configured under "
                "/etc/apt/sources.list.d/ with the right Architectures: line."
            )


def _madison_version(common: list[str], name: str) -> str:
    """Newest version of `name` available in the configured source (madison
    lists newest first), or "" if not found."""
    res = shell.run(
        ["apt-cache", *common, "madison", name],
        capture=True,
        quiet=True,
        check=False,
    )
    for line in (res.stdout or "").splitlines():
        parts = [p.strip() for p in line.split("|")]
        if len(parts) >= 2 and parts[0] == name:
            return parts[1]
    return ""


def download_arch_all(
    sources_text: str,
    packages: list[str],
    dest_dir: str | os.PathLike[str],
    *,
    label: str = "overlay-all",
    default_release: str = "jammy",
    check: bool = True,
) -> bool:
    """Download `Architecture: all` packages, pinned to their newest version in
    `sources_text`.

    `apt-get download <name>` defaults to the package's *installed* version; on a
    non-jammy host that version is absent from the jammy source and the download
    fails. Resolve the source version via `apt-cache madison` and pin it, so no
    versions are hardcoded (future dr-system / jammy point releases keep working).
    """
    dest = Path(dest_dir)
    src_file = dest / f"{label}.sources"
    common = [
        "-o",
        f"Dir::Etc::sourcelist={src_file}",
        "-o",
        "Dir::Etc::sourceparts=-",
        "-o",
        f"APT::Default-Release={default_release}",
    ]
    if not shell.DRY_RUN:
        dest.mkdir(parents=True, exist_ok=True)
        src_file.write_text(sources_text)
    try:
        shell.run([*sudo_prefix(), "apt-get", *common, "update"])
    except subprocess.CalledProcessError:
        if check:
            raise
        return False
    ok = True
    for name in packages:
        ver = "" if shell.DRY_RUN else _madison_version(common, name)
        target = f"{name}={ver}" if ver else name
        res = shell.run(["apt-get", *common, "download", target], cwd=dest, check=False)
        if res.returncode != 0:
            ok = False
    return ok


def download_debs(
    sources_text: str,
    packages: list[str],
    dest_dir: str | os.PathLike[str],
    *,
    label: str = "overlay",
    default_release: str = "jammy",
    check: bool = True,
) -> bool:
    """Download `packages` from an isolated deb822 source into `dest_dir`.

    Writes `sources_text` to `<dest_dir>/<label>.sources`, refreshes only that
    source (sudo; writes apt lists), then `apt-get download` as the current user
    into `dest_dir`. Returns True on success; with `check=False` returns False
    instead of raising so an optional overlay can continue.
    """
    dest = Path(dest_dir)
    src_file = dest / f"{label}.sources"
    common = [
        "-o",
        f"Dir::Etc::sourcelist={src_file}",
        "-o",
        "Dir::Etc::sourceparts=-",
        "-o",
        f"APT::Default-Release={default_release}",
    ]
    if not shell.DRY_RUN:
        dest.mkdir(parents=True, exist_ok=True)
        src_file.write_text(sources_text)
    try:
        shell.run([*sudo_prefix(), "apt-get", *common, "update"])
        shell.run(["apt-get", *common, "download", *packages], cwd=dest)
    except subprocess.CalledProcessError:
        if check:
            raise
        return False
    return True
