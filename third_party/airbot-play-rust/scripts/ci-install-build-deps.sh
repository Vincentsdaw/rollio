#!/usr/bin/env bash
set -Eeuo pipefail

apt-get update
apt-get install -y --no-install-recommends \
  build-essential \
  clang \
  cmake \
  dpkg-dev \
  libclang-dev \
  liblzma-dev \
  llvm-dev \
  ninja-build \
  pkg-config \
  patch \
  libeigen3-dev \
  libboost-filesystem-dev \
  libboost-serialization-dev \
  libboost-test-dev \
  libconsole-bridge-dev \
  libtinyxml2-dev \
  liburdfdom-dev \
  liburdfdom-headers-dev
