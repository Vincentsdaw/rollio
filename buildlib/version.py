"""Single git-derived version source (setuptools_scm-style).

Git tags (`vX.Y.Z` / `X.Y.Z`) are the one source of truth. From the tag and the
commit distance we derive three renderings:

* ``rollio``  -- display/semver, surfaced by every binary's ``--version``
                 (``1.2.0`` on a tag, ``1.2.0-dev.7+g<sha>`` off-tag).
* ``deb``     -- Debian-policy version that sorts a pre-release *below* the
                 release (``1.2.0`` / ``1.2.0~dev7.g<sha>``).
* ``pep440``  -- Python wheel version (``1.2.0`` / ``1.2.0.dev7+g<sha>``).

Precedence: explicit ``ROLLIO_VERSION`` / ``DEB_VERSION`` env > ``CI_COMMIT_TAG``
> ``git describe`` > committed ``VERSION`` file > ``0.0.0`` fallback. The same
rule is reimplemented in Rust in ``build-info/build.rs`` so a bare ``cargo
build`` (no build.py) reports an identical version.
"""

from __future__ import annotations

import os
import re
from dataclasses import dataclass

from . import shell
from .config import REPO_ROOT

_TAG_RE = re.compile(r"^v?(?P<base>[0-9]+\.[0-9]+\.[0-9]+)$")
_DESCRIBE_RE = re.compile(
    r"^v?(?P<base>[0-9]+\.[0-9]+\.[0-9]+)-(?P<dist>[0-9]+)-g(?P<sha>[0-9a-f]+)(?P<dirty>-dirty)?$"
)
_FALLBACK_BASE = "0.0.0"


@dataclass(frozen=True)
class Versions:
    rollio: str
    deb: str
    pep440: str


def _from_release(base: str) -> Versions:
    return Versions(rollio=base, deb=base, pep440=base)


def _from_dev(base: str, dist: int, sha: str, dirty: bool) -> Versions:
    local = f"g{sha}" + (".dirty" if dirty else "")
    return Versions(
        rollio=f"{base}-dev.{dist}+{local}",
        # `~` sorts below the release in Debian version comparison.
        deb=f"{base}~dev{dist}.{local}",
        pep440=f"{base}.dev{dist}+{local}",
    )


def compute() -> Versions:
    # 1. Explicit overrides win (build.sh parity + CI escape hatch).
    rollio_env = os.environ.get("ROLLIO_VERSION")
    deb_env = os.environ.get("DEB_VERSION")
    if rollio_env:
        base = rollio_env
        return Versions(
            rollio=base,
            deb=deb_env or base,
            pep440=_pep440_of(base),
        )

    # 2. CI release tag.
    tag = os.environ.get("CI_COMMIT_TAG", "")
    if tag:
        m = _TAG_RE.match(tag)
        if not m:
            shell.die(f"release tags must be vX.Y.Z or X.Y.Z; got {tag}", code=2)
        v = _from_release(m.group("base"))
        return Versions(rollio=v.rollio, deb=deb_env or v.deb, pep440=v.pep440)

    # 3. git describe.
    described = shell.capture(
        ["git", "describe", "--tags", "--long", "--dirty", "--always"], cwd=REPO_ROOT
    )
    if described:
        m = _DESCRIBE_RE.match(described)
        if m:
            base = m.group("base")
            dist = int(m.group("dist"))
            sha = m.group("sha")
            dirty = bool(m.group("dirty"))
            if dist == 0 and not dirty:
                v = _from_release(base)
            else:
                v = _from_dev(base, dist, sha, dirty)
            return Versions(rollio=v.rollio, deb=deb_env or v.deb, pep440=v.pep440)

    # 4. Committed VERSION file (release-tarball fallback).
    version_file = REPO_ROOT / "VERSION"
    if version_file.is_file():
        base = version_file.read_text(encoding="utf-8").strip()
        if base:
            return Versions(rollio=base, deb=deb_env or base, pep440=_pep440_of(base))

    # 5. Last-ditch fallback.
    return Versions(rollio=_FALLBACK_BASE, deb=deb_env or _FALLBACK_BASE, pep440=_FALLBACK_BASE)


def _pep440_of(value: str) -> str:
    """Best-effort PEP440 rendering of an arbitrary override string: turn a
    `-dev.N+gSHA` suffix into `.devN+gSHA`, otherwise pass through."""
    m = re.match(r"^(?P<base>[0-9]+\.[0-9]+\.[0-9]+)-dev\.(?P<dist>[0-9]+)\+(?P<local>.+)$", value)
    if m:
        return f"{m.group('base')}.dev{m.group('dist')}+{m.group('local')}"
    return value


def field(name: str) -> str:
    v = compute()
    return {
        "rollio": v.rollio,
        "deb": v.deb,
        "pep440": v.pep440,
    }[name]


def export_lines() -> list[str]:
    v = compute()
    return [
        f"ROLLIO_VERSION={v.rollio}",
        f"DEB_VERSION={v.deb}",
        f"ROLLIO_PEP440_VERSION={v.pep440}",
    ]
