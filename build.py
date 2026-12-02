#!/usr/bin/env python3
"""Rollio build orchestrator -- the single entrypoint that replaces the
Makefile and build.sh.

    ./build.py build   [--release] [--arch amd64|arm64] [--lang ...] [--jobs N] [--dry-run]
    ./build.py test|lint|fmt   [same scoping]
    ./build.py package [--release] [--arch ...] [--targets core,cora,nero,iceoryx2-python,policy-client]
    ./build.py deps    [--arch ...]
    ./build.py clean | distclean | env | sysroot [--force]
    ./build.py version [--field rollio|deb|pep440|export]
    ./build.py ci-image | setup-can-host | remove-can-host

The Horizon X5 package is just the arm64 target (`build.py build --arch arm64
--release` + `build.py package --arch arm64 --release`) pointed at the jammy/X5
rootfs; there is no separate x5-build.
"""

import sys

from buildlib import main

if __name__ == "__main__":
    raise SystemExit(main(sys.argv[1:]))
