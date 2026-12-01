# Unified Rollio builder image -- used by BOTH GitLab CI and the devcontainer.
#
# One toolchain-only Ubuntu 24.04 image that can:
#   * build native amd64 (targets Ubuntu 24.04), and
#   * cross-build arm64 (the Horizon X5 target).
#
# It deliberately bakes in NO arm64 target OS libraries beyond the cross
# toolchain. The arm64 build links against an EXTERNAL, swappable rootfs
# (jammy/X5) provided at build time via ROLLIO_ARM64_SYSROOT (assembled by
# `build.py sysroot --arch arm64` into .sysroot/aarch64-linux-gnu/). This keeps
# the amd64 deb on 24.04 sonames and the arm64 deb on jammy sonames from a
# single image -- see packaging.md.
#
# Build + tag:
#   build.py ci-image            # or: docker build -t <CI_IMAGE> .
#
# The same image is referenced by .devcontainer/devcontainer.json.

FROM ubuntu:24.04

ARG DEBIAN_FRONTEND=noninteractive
ARG RUST_VERSION=1.91.0
ARG NODE_VERSION=22.14.0

ENV RUSTUP_HOME=/usr/local/rustup \
    CARGO_HOME=/usr/local/cargo \
    HOME=/tmp \
    NPM_CONFIG_CACHE=/tmp/npm-cache \
    PIP_CACHE_DIR=/tmp/pip-cache \
    PATH=/usr/local/cargo/bin:/usr/local/bin:/usr/sbin:/usr/bin:/sbin:/bin

# Host (amd64) build toolchain + the arm64 CROSS toolchain. No :arm64 dev
# libraries: those come from the external arm64 rootfs at build time.
#
RUN set -eux; \
    apt-get update; \
    apt-get install -y --no-install-recommends \
      ca-certificates curl git openssh-client xz-utils sudo \
      build-essential patch dpkg-dev file \
      cmake ninja-build pkg-config nasm \
      clang clang-format lld libclang-dev llvm \
      libstdc++-13-dev \
      libavcodec-dev libavformat-dev libavutil-dev libavfilter-dev \
      libavdevice-dev libswscale-dev \
      liburdfdom-dev \
      libtinyxml2-dev \
      libeigen3-dev \
      libboost-filesystem-dev libboost-serialization-dev \
      libusb-1.0-0-dev libudev-dev \
      crossbuild-essential-arm64 qemu-user-static binfmt-support dpkg-cross \
      python3 python3-venv python3-pip python3-build python3-setuptools python3-wheel git-lfs; \
    rm -rf /var/lib/apt/lists/*

# Rust: pinned toolchain + clippy/rustfmt, nightly rustfmt (for the unstable
# `ignore` directive), and the aarch64 cross target.
RUN set -eux; \
    curl --connect-timeout 20 --max-time 180 --retry 4 --retry-delay 3 \
      -fsSLo /tmp/rustup-init \
      "https://static.rust-lang.org/rustup/dist/x86_64-unknown-linux-gnu/rustup-init"; \
    chmod +x /tmp/rustup-init; \
    HOME=/root /tmp/rustup-init -y --profile minimal \
      --default-toolchain "${RUST_VERSION}" --component clippy --component rustfmt --no-modify-path; \
    rm /tmp/rustup-init; \
    HOME=/root rustup toolchain install nightly --profile minimal --component rustfmt; \
    HOME=/root rustup target add aarch64-unknown-linux-gnu; \
    chmod -R a+rwX "${RUSTUP_HOME}" "${CARGO_HOME}"

# Node.js (terminal UI bundle + native addon build). Installed OFFLINE from the
# vendored tarball under prebuilt/ -- mirror downloads of Node have been flaky
# (403/503). The image is amd64, so the x64 tarball is used; the glob matches
# exactly one file (the arm64 tarball is excluded from the build context by
# .dockerignore). Refresh by dropping a new node-v<ver>-linux-x64.tar.xz there.
COPY prebuilt/node-*-linux-x64.tar.xz /tmp/node.tar.xz
RUN set -eux; \
    tar -xJf /tmp/node.tar.xz -C /usr/local --strip-components=1; \
    rm /tmp/node.tar.xz; \
    node --version; \
    npm --version

# Python tooling: pre-commit + ruff + pytest for lint/tests, uv for wheels.
RUN set -eux; \
    python3 -m pip install --break-system-packages --no-cache-dir pre-commit PyYAML ruff uv pytest; \
    git config --system --add safe.directory '*'

# Devcontainer default user (UID 1000 matches typical Linux host mappings).
# Ubuntu 24.04 base images may already ship uid/gid 1000 as `ubuntu`; rename in place.
RUN set -eux; \
    if id ubuntu >/dev/null 2>&1 && [ "$(id -u ubuntu)" = "1000" ]; then \
      usermod -l user -d /home/user -m ubuntu; \
      groupmod -n user ubuntu; \
    elif ! id user >/dev/null 2>&1; then \
      if getent group 1000 >/dev/null; then \
        useradd -m -u 1000 -g "$(getent group 1000 | cut -d: -f1)" -s /bin/bash user; \
      else \
        groupadd -g 1000 user; \
        useradd -m -u 1000 -g user -s /bin/bash user; \
      fi; \
    fi; \
    usermod -aG sudo user; \
    echo "user ALL=(ALL) NOPASSWD:ALL" > /etc/sudoers.d/user; \
    chmod 0440 /etc/sudoers.d/user

WORKDIR /workspace

CMD ["bash"]
