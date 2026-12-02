#!/usr/bin/env python3
"""Tests for the GitLab release publisher helpers."""

from __future__ import annotations

import sys
from pathlib import Path

sys.path.insert(0, str(Path(__file__).resolve().parent))

import ci_publish_gitlab_release as release


def test_release_description_prefers_matching_release_note(tmp_path: Path) -> None:
    notes_dir = tmp_path / "docs" / "release-notes"
    notes_dir.mkdir(parents=True)
    release_note = "# Rollio 1.4.1\n\nRelease details.\n"
    (notes_dir / "v1.4.1.md").write_text(release_note, encoding="utf-8")

    assert release.release_description_for_tag("1.4.1", repo_root=tmp_path) == release_note


def test_release_description_falls_back_when_release_note_is_missing(tmp_path: Path) -> None:
    assert (
        release.release_description_for_tag("1.4.2", repo_root=tmp_path)
        == "Rollio package artifacts for 1.4.2."
    )


def test_release_payload_uses_release_note_description(tmp_path: Path) -> None:
    notes_dir = tmp_path / "docs" / "release-notes"
    notes_dir.mkdir(parents=True)
    (notes_dir / "v1.4.1.md").write_text("Release body from markdown.\n", encoding="utf-8")
    links = [{"name": "rollio.deb", "url": "https://example.invalid/rollio.deb"}]

    payload = release.build_release_payload("1.4.1", links, repo_root=tmp_path)

    assert payload == {
        "name": "Rollio 1.4.1",
        "tag_name": "1.4.1",
        "description": "Release body from markdown.\n",
        "assets": {"links": links},
    }
