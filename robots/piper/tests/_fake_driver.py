"""Exercise discovery commands in a subprocess without hardware."""

import sys
from pathlib import Path
from types import SimpleNamespace

from _fake_publisher import FakePiper
from rollio_device_piper import probe
from rollio_device_piper.cli import main

if __name__ == "__main__":
    probe.SYS_CLASS_NET = Path(sys.argv[1])
    sys.modules["piper_sdk"] = SimpleNamespace(C_PiperInterface_V3=FakePiper)
    raise SystemExit(main(sys.argv[2:]))
