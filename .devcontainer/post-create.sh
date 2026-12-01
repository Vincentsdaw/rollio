#!/usr/bin/env bash
set -euo pipefail

# Dockerfile bakes HOME=/tmp for CI; devcontainer.json overrides it for shells but
# postCreate may still see /tmp depending on the tooling, so pin it here.
export HOME=/home/user

git submodule update --init --recursive
pre-commit install
pre-commit install --hook-type pre-push

# Host ~/.codex uses absolute symlinks (e.g. current -> /home/you/.codex/.../releases/...).
# Bind-mounting preserves those paths, which break under /home/user in the container.
# Link directly to the release tree instead of going through packages/standalone/current.
codex_bin="$(
  latest="$(
    find "${HOME}/.codex/packages/standalone/releases" \
      -maxdepth 1 \
      -mindepth 1 \
      -type d \
      -printf '%f\n' |
    sort -V |
    tail -n1
  )"

  echo "${HOME}/.codex/packages/standalone/releases/${latest}/bin/codex"
)"
if [[ -n "${codex_bin}" && -x "${codex_bin}" ]]; then
  mkdir -p "${HOME}/.local/bin"
  ln -sf "${codex_bin}" "${HOME}/.local/bin/codex"
  echo "Linked codex -> ${codex_bin}"
else
  echo "warning: codex binary not found under ${HOME}/.codex; skip ~/.local/bin/codex" >&2
fi
