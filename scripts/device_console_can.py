"""Small, fixed-purpose CAN activation helper, invoked through desktop authorization."""
import json
import re
import subprocess
import sys
from pathlib import Path


def activate(names):
    if len(names) != 2 or len(set(names)) != 2:
        raise ValueError("需要两个不同的 CAN 接口。")
    # Validate both interfaces before changing either; no shell or user-supplied commands.
    for name in names:
        if not re.fullmatch(r"[a-zA-Z0-9_-]{1,15}", name):
            raise ValueError("CAN 接口名称无效。")
        if (Path("/sys/class/net") / name / "type").read_text().strip() != "280":
            raise ValueError(f"{name} 不是 CAN 接口。")
    for name in names:
        row = json.loads(subprocess.check_output(["/usr/sbin/ip", "-json", "-details", "link", "show", name]))[0]
        info = row.get("linkinfo", {}).get("info_data", {})
        if "UP" in row.get("flags", []) and info.get("bittiming", {}).get("bitrate") == 1000000 and info.get("state") == "ERROR-ACTIVE":
            continue
        for suffix in (["down"], ["type", "can", "bitrate", "1000000"], ["up"]):
            subprocess.run(["/usr/sbin/ip", "link", "set", "dev", name, *suffix], check=True, timeout=10)


if __name__ == "__main__":
    try:
        activate(sys.argv[1:])
    except Exception as exc:
        print(str(exc), file=sys.stderr)
        sys.exit(1)
