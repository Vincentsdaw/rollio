"""Loopback-only device onboarding for the local dual-PiPER deployment.

Opening this server never starts a robot. Hardware operations are explicit jobs;
collection additionally requires fresh checks and a physical confirmation.
"""
from __future__ import annotations

import argparse
import errno
import hashlib
import json
import mimetypes
import os
import re
import secrets
import shutil
import signal
import socket
import subprocess
import threading
import time
import webbrowser
from urllib.request import urlopen
from urllib.parse import urlsplit, parse_qs
from collections import deque
from concurrent.futures import ThreadPoolExecutor
from http.server import BaseHTTPRequestHandler, ThreadingHTTPServer
from pathlib import Path

from device_console_episodes import discard_last_episode, last_save_receipt, recover_discard_if_needed

try:
    import tomllib
except ModuleNotFoundError:
    import tomli as tomllib

ROOT = Path(__file__).resolve().parents[1]
PROCESS_LABELS = {"collect": "采集", "vr": "VR 服务", "preview": "相机预览"}
ROLES = ("piper_left", "piper_right", "wrist_left", "wrist_right", "third_person")
LABELS = dict(zip(ROLES, ("左机械臂", "右机械臂", "左腕相机", "右腕相机", "第三视角相机")))


def run(args, timeout=20):
    """No shell interpolation; a hung probe cannot strand the UI."""
    try:
        result = subprocess.run([str(a) for a in args], cwd=ROOT, capture_output=True,
                                text=True, errors="replace", timeout=timeout)
    except subprocess.TimeoutExpired as exc:
        raise ValueError(f"操作超过 {timeout} 秒，请检查设备连接后重试。") from exc
    except FileNotFoundError as exc:
        raise ValueError(f"未找到程序：{args[0]}，请检查运行环境。") from exc
    if result.returncode:
        detail = (result.stderr or result.stdout).strip()[-4000:]
        if Path(str(args[0])).name == "pkexec" and any(
                reason in detail.lower() for reason in ("must be setuid root", "no new privileges", "no_new_privs")):
            raise ValueError("当前接入台的启动环境不允许系统提权，CAN 尚未启用。"
                             "请从系统桌面会话启动接入台后重试，或在系统终端运行 CAN 启用助手；"
                             "这不是机械臂连接故障。原始错误：" + detail)
        raise ValueError(f"{Path(str(args[0])).name} 执行失败：{detail or result.returncode}")
    return result.stdout.strip()


def read_config(path):
    text = path.read_text(encoding="utf-8")
    return text, tomllib.loads(text)


def revision(text):
    return hashlib.sha256(text.encode()).hexdigest()


def atomic_write(path, text):
    path.parent.mkdir(parents=True, exist_ok=True)
    temporary = path.with_name(f".{path.name}.{secrets.token_hex(6)}.tmp")
    try:
        with temporary.open("x", encoding="utf-8") as stream:
            stream.write(text)
            stream.flush()
            os.fsync(stream.fileno())
        os.replace(temporary, path)
    finally:
        temporary.unlink(missing_ok=True)


def update_bindings(text, values):
    """Edit only existing device identity keys; preserve comments and motion settings."""
    if set(values) != set(ROLES) or any(not isinstance(v, str) or not v.strip() for v in values.values()):
        raise ValueError("请为两只机械臂和三路相机分别选择设备。")
    if values["piper_left"] == values["piper_right"]:
        raise ValueError("左右机械臂不能使用同一个 CAN 接口。")
    if values["wrist_left"] == values["wrist_right"]:
        raise ValueError("左右腕相机不能使用同一个序列号。")
    blocks = re.split(r"(?m)(?=^\[\[devices\]\]\s*$)", text)
    found = set()
    for i, block in enumerate(blocks):
        if not block.startswith("[[devices]]"):
            continue
        device = tomllib.loads(block)["devices"][0]
        name = device.get("name")
        if name not in values:
            continue
        if name in found:
            raise ValueError(f"配置包含重复设备：{name}")
        found.add(name)
        # Only edit the top-level portion before any nested TOML section.
        parts = re.split(r"(?m)(?=^\[)", block[len("[[devices]]"):], maxsplit=1)
        for key in (["id", "interface"] if name.startswith("piper_") else ["id"]):
            pattern = rf'(?m)^{key}\s*=\s*"[^"\n]*"([^\n]*)$'
            parts[0], count = re.subn(pattern, lambda m: f'{key} = {json.dumps(values[name])}{m[1]}', parts[0])
            if count != 1:
                raise ValueError(f"{name} 的 {key} 字段缺失或格式不支持，请先检查配置。")
        blocks[i] = "[[devices]]" + "".join(parts)
    if found != set(ROLES):
        raise ValueError("当前配置不包含完整的双臂、三相机设备。")
    updated = "".join(blocks)
    tomllib.loads(updated)
    return updated


def collection_settings(config):
    storage = config.get("storage", {})
    output = storage.get("output_path", "")
    console = config.get("device_console", {})
    tasks = dict(console.get("collection_tasks", {}))
    active = next((name for name, path in tasks.items() if path == output), "")
    if output and not active:
        active = "当前采集"
        index = 2
        while active in tasks:
            active = f"当前采集 {index}"
            index += 1
        tasks[active] = output
    return {"active": active, "tasks": tasks, "prompts": console.get("collection_prompts", {}),
            "editable": storage.get("backend") == "local"}


def update_collection_config(text, config, output, tasks, prompts):
    """Keep the console presets and the collector's destination in one atomic update."""
    storage_header = r"(?m)^[ \t]*\[storage\][ \t]*(?:#[^\n]*)?\n"
    header = re.search(storage_header, text)
    if not header:
        raise ValueError("找不到可编辑的 [storage] 配置段。")
    tail = text[header.end():]
    next_header = re.search(r"(?m)^[ \t]*\[", tail)
    end = next_header.start() if next_header else len(tail)
    block, rest = tail[:end], tail[end:]
    path_line = r"""(?m)^([ \t]*output_path[ \t]*=[ \t]*)(?:"(?:[^"\\\n]|\\.)*"|'[^'\n]*')([ \t]*(?:#[^\n]*)?)$"""
    quoted = json.dumps(output, ensure_ascii=False)
    if "output_path" in config["storage"]:
        block, count = re.subn(path_line, lambda match: f"{match[1]}{quoted}{match[2]}", block)
        if count != 1:
            raise ValueError("保存位置需要使用单行 output_path 配置。")
    else:
        block = f"output_path = {quoted}\n" + block
    updated = text[:header.end()] + block + rest

    console = config.setdefault("device_console", {})
    for key, values in (("collection_tasks", tasks), ("collection_prompts", prompts)):
        if not values and key not in console:
            continue
        table = f"[device_console.{key}]"
        body = "".join(f"{json.dumps(name, ensure_ascii=False)} = {json.dumps(value, ensure_ascii=False)}\n"
                       for name, value in values.items())
        section = rf'(?m)^{re.escape(table)}[ \t]*\n(?:"[^\n]* = "[^\n]*\n)*'
        updated, count = re.subn(section, lambda _: f"{table}\n{body}", updated)
        if not count:
            updated = f"{updated.rstrip()}\n\n{table}\n{body}"
        console[key] = values
    config["storage"]["output_path"] = output
    if tomllib.loads(updated) != config:
        raise ValueError("无法在保留其他配置的情况下保存采集任务。")
    return updated


class Console:
    def __init__(self, config, runner=run):
        self.config = config.resolve()
        self.run = runner
        self.lock = threading.RLock()
        self.job = None
        self.logs = deque(maxlen=180)
        self.inventory = {"can": [], "realsense": [], "video": [], "adb": [], "errors": {}, "scanned_at": None}
        self.verified = {}
        self.processes = {}
        self.process_files = {}
        self.collection_writer_session = None
        self.last_discard = None
        self.vr_serial = None
        self.viewer = None
        self.preview_port = None
        self.log("接入台已启动。请先检测设备，再确认左右位置。")

    def log(self, message):
        with self.lock:
            self.logs.append({"time": time.strftime("%H:%M:%S"), "message": message})

    def devices(self):
        return {d["name"]: d for d in read_config(self.config)[1]["devices"]}

    def can_scan(self):
        rows = json.loads(self.run(["ip", "-json", "-details", "link", "show", "type", "can"]))
        result = []
        for row in rows:
            info = row.get("linkinfo", {}).get("info_data", {})
            path = Path("/sys/class/net") / row["ifname"] / "device"
            result.append({"id": row["ifname"], "index": row["ifindex"],
                           "up": "UP" in row.get("flags", []), "state": info.get("state", "UNKNOWN"),
                           "bitrate": info.get("bittiming", {}).get("bitrate"),
                           "port": str(path.resolve()) if path.exists() else "未知 USB 端口"})
        return result

    def rs_scan(self):
        device = self.devices()["wrist_left"]
        return json.loads(self.run([device["executable"], "probe"], timeout=25))

    def video_scan(self):
        links = list(Path("/dev/v4l/by-id").glob("*"))
        nodes = links or list(Path("/dev").glob("video*"))
        result = []
        for node in sorted(nodes):
            real = node.resolve()
            name_file = Path("/sys/class/video4linux") / real.name / "name"
            result.append({"id": str(node), "name": name_file.read_text().strip() if name_file.exists() else node.name})
        return result

    def adb_scan(self):
        rows = self.run(["adb", "devices", "-l"]).splitlines()
        return [{"id": p[0], "state": p[1], "detail": " ".join(p[2:])}
                for row in rows if len(p := row.split()) >= 2 and p[1] in ("device", "unauthorized", "offline", "no")]

    @staticmethod
    def fingerprint(row):
        return (row["id"], row["index"], row["port"])

    @staticmethod
    def can_ready(row):
        return row["up"] and row["state"] == "ERROR-ACTIVE" and row["bitrate"] == 1000000

    def scan(self):
        operations = {"can": self.can_scan, "realsense": self.rs_scan, "video": self.video_scan, "adb": self.adb_scan}
        inventory = {"errors": {}, "scanned_at": time.strftime("%H:%M:%S")}
        with ThreadPoolExecutor(max_workers=4) as pool:
            futures = {key: pool.submit(fn) for key, fn in operations.items()}
            for key, future in futures.items():
                try:
                    inventory[key] = future.result()
                except Exception as exc:
                    inventory[key] = []
                    inventory["errors"][key] = str(exc)
        with self.lock:
            self.inventory = inventory
            current = {self.fingerprint(row) for row in inventory["can"] if self.can_ready(row)}
            self.verified = {k: v for k, v in self.verified.items() if v["fingerprint"] in current}
        missing = self._scan_missing(inventory)
        if inventory["errors"]:
            self.log("部分设备检测失败，请查看对应提示。")
        elif missing:
            self.log(f"扫描完成，缺少必要设备（{'、'.join(missing)}）。请检查连接后重试。")
        else:
            self.log("扫描完成：已检测到全部必要设备，请按实际安装位置核对。")

    def _scan_missing(self, inventory):
        try:
            devices = self.devices()
        except Exception:
            return []
        missing = []
        can_ids = {row["id"] for row in inventory["can"]}
        for role in ROLES[:2]:
            if devices.get(role, {}).get("interface") not in can_ids:
                missing.append(f"{LABELS[role]} CAN")
        for role, kind in zip(ROLES[2:], ("realsense", "realsense", "video")):
            if devices.get(role, {}).get("id") not in {row["id"] for row in inventory[kind]}:
                missing.append(LABELS[role])
        if not any(row["state"] == "device" for row in inventory["adb"]):
            missing.append("VR 头显")
        return missing

    def assert_idle(self, *, allow_preview=False):
        preview = self.processes.get("preview")
        if not allow_preview and preview and preview.poll() is None:
            raise ValueError("相机预览正在使用设备，请先停止相机预览。")
        owned = self.processes.get("collect")
        if owned and owned.poll() is None:
            raise ValueError("采集正在运行，请先停止采集，再修改连接。")
        # Do not compete with a collector started in another terminal.
        for path in Path("/proc").glob("[0-9]*/cmdline"):
            try:
                args = path.read_bytes().split(b"\0")
            except OSError:
                continue
            if len(args) > 1 and Path(os.fsdecode(args[0])).name == "rollio" and args[1] == b"collect":
                raise ValueError("检测到其他终端启动的采集，请先在原终端停止。")

    def save(self, payload):
        self.assert_idle()
        text, _ = read_config(self.config)
        if payload.get("revision") != revision(text):
            raise ValueError("配置已被其他程序修改，请重新加载页面后再保存。")
        values = payload.get("bindings", {})
        updated = update_bindings(text, values)
        for role, kind in zip(ROLES, ("can", "can", "realsense", "realsense", "video")):
            if values[role] not in {r["id"] for r in self.inventory[kind]}:
                raise ValueError(f"{LABELS[role]} 未在最近的检测结果中，请重新检测并选择。")
        backup = self.config.with_name(self.config.name + f".backup-{time.time_ns()}")
        atomic_write(backup, text)
        atomic_write(self.config, updated)
        self.verified.clear()
        self.log(f"设备对应关系已保存。原配置备份：{backup.name}。请重新查询机械臂报告。")

    def save_collection_task(self, payload):
        self.assert_idle(allow_preview=True)
        text, config = read_config(self.config)
        original_revision = revision(text)
        if payload.get("revision") != original_revision:
            raise ValueError("配置已被其他程序修改，请重新加载页面后再保存。")
        collection = collection_settings(config)
        if not collection["editable"]:
            raise ValueError("仅本地存储可以在接入台设置任务目录。")
        name, output = payload.get("name"), payload.get("output_path")
        for value, limit, label in ((name, 80, "任务名称"), (output, 4096, "保存目录")):
            if (not isinstance(value, str) or not value.strip() or len(value) > limit
                    or any(ord(char) < 32 or ord(char) == 127 for char in value)):
                raise ValueError(f"请输入有效的{label}。")
        name, output = name.strip(), output.strip()
        tasks = collection["tasks"]
        prompts = dict(collection["prompts"])
        prompt = payload.get("prompt")
        if prompt is not None and (not isinstance(prompt, str) or len(prompt.encode()) > 256
                                   or any(ord(char) < 32 or ord(char) == 127 for char in prompt)):
            raise ValueError("任务提示词需为一行文字，UTF-8 长度最多 256 字节。")
        selection = payload.get("selection")
        if not isinstance(selection, str) or (selection and selection not in tasks):
            raise ValueError("所选任务已变化，请重新选择。")
        if name != selection and name in tasks:
            raise ValueError("这个任务名称已存在，请选择已有任务或换一个名字。")
        destination = (ROOT / output).resolve()
        for task_name, path in tasks.items():
            if task_name != selection and destination == (ROOT / path).resolve():
                raise ValueError(f"此目录已用于「{task_name}」，请为新任务选择独立目录。")
        parent = next(path for path in (destination, *destination.parents) if path.exists())
        if not parent.is_dir() or not os.access(parent, os.W_OK | os.X_OK):
            raise ValueError("保存目录或其上级目录不可写，请检查路径和权限。")
        if selection and name != selection:
            del tasks[selection]
            if selection in prompts:
                prompts[name] = prompts.pop(selection)
        if prompt is not None:
            prompts[name] = prompt.strip()
        tasks[name] = output
        updated = update_collection_config(text, config, output, tasks, prompts)
        with self.lock:
            if self.config.read_text(encoding="utf-8") != text:
                raise ValueError("配置已被其他程序修改，请重新加载页面后再保存。")
            atomic_write(self.config, updated)
            # A verified hardware configuration stays valid after this storage-only edit.
            for report in self.verified.values():
                if report.get("config_hash") == original_revision:
                    report["config_hash"] = revision(updated)
            self.log(f"已切换到采集任务「{name}」，保存位置：{output}")

    def activate_can(self, payload):
        self.assert_idle(allow_preview=True)
        if payload.get("confirmed") is not True:
            raise ValueError("请先确认左右臂对应关系。")
        devices = self.devices()
        names = [devices[role]["interface"] for role in ROLES[:2]]
        rows = self.can_scan()
        if len(set(names)) != 2 or not set(names).issubset({r["id"] for r in rows}):
            raise ValueError("配置的两个 CAN 接口未全部接入，请检测设备并保存对应关系。")
        if all(self.can_ready(r) for r in rows if r["id"] in names):
            self.log("两个 CAN 接口已经就绪，无需重复启用。")
        else:
            self.verified.clear()
            self.log("正在启用 CAN；如系统弹出授权窗口，请在窗口中授权。")
            self.run(["pkexec", "/usr/bin/python3", ROOT / "scripts/device_console_can.py", *names], timeout=120)
        self.scan()
        if not all(self.can_ready(r) for r in self.inventory["can"] if r["id"] in names) or not set(names).issubset({r["id"] for r in self.inventory["can"]}):
            raise ValueError("CAN 尚未就绪，请检查供电、CAN 接线和总线错误。")

    def inspect_arms(self, payload):
        self.assert_idle(allow_preview=True)
        if payload.get("confirmed") is not True:
            raise ValueError("请先确认左右臂对应关系。")
        devices = self.devices()
        self.verified.clear()
        rows = {r["id"]: r for r in self.can_scan()}
        if devices["piper_left"]["interface"] == devices["piper_right"]["interface"]:
            raise ValueError("左右机械臂不能使用同一个 CAN 接口。")
        for role in ROLES[:2]:
            device = devices[role]
            interface = device["interface"]
            if interface not in rows or not self.can_ready(rows[interface]):
                raise ValueError(f"{LABELS[role]} 的 CAN 未就绪，请先启用接口。")
            self.log(f"正在查询{LABELS[role]}参数，不发送运动目标……")
            report = json.loads(self.run([device["executable"], "inspect", interface, "--json"], timeout=25))
            if report.get("complete") is not True or report.get("interface") != interface:
                raise ValueError(f"{LABELS[role]}报告不完整，请检查供电和接线。")
            report_path = Path(device["motion"]["limits_report"])
            if not report_path.is_absolute():
                report_path = ROOT / report_path
            # An incomplete query never overwrites a working limits report.
            encoded = json.dumps(report, ensure_ascii=False, indent=2) + "\n"
            if report_path.exists():
                atomic_write(report_path.with_name(report_path.name + ".console-backup"), report_path.read_text())
            atomic_write(report_path, encoded)
            self.verified[role] = {"fingerprint": self.fingerprint(rows[interface]),
                                   "report_hash": revision(encoded), "config_hash": revision(read_config(self.config)[0]), "time": time.time()}
            self.log(f"{LABELS[role]}报告完整，已保存。")
        self.scan()

    @staticmethod
    def port_open(port):
        try:
            with socket.create_connection(("127.0.0.1", port), timeout=0.3):
                return True
        except OSError:
            return False

    def launch(self, key, args, cwd=ROOT, env=None):
        previous = self.processes.get(key)
        if previous and previous.poll() is None:
            raise ValueError("该服务已在运行。")
        if previous:
            self.process_files[key].close()
        directory = ROOT / "rollio-logs/device-console"
        directory.mkdir(parents=True, exist_ok=True)
        log_path = directory / f"{key}-{time.time_ns()}.log"
        stream = log_path.open("w")
        try:
            process = subprocess.Popen([str(a) for a in args], cwd=cwd, env=env,
                                       stdin=subprocess.DEVNULL, stdout=stream, stderr=subprocess.STDOUT,
                                       start_new_session=True)
        except Exception:
            stream.close()
            raise
        with self.lock:
            self.processes[key] = process
            self.process_files[key] = stream
        self.log(f"已启动{PROCESS_LABELS[key]}，日志：{log_path.name}")
        try:
            code = process.wait(timeout=0.8)
        except subprocess.TimeoutExpired:
            return
        detail = self.process_failure(key, log_path)
        raise ValueError(f"{PROCESS_LABELS[key]}启动后退出（退出码 {code}）。{detail}")

    @staticmethod
    def process_failure(key, path):
        with path.open("rb") as stream:
            stream.seek(max(0, path.stat().st_size - 6000))
            tail = stream.read().decode("utf-8", errors="replace")
        if "Device or resource busy" in tail:
            return "相机被占用，请关闭其他预览或相机识别窗口后重试。详情：" + tail.strip()[-1500:]
        if key == "collect" and "was recorded with a different project config" in tail:
            return "已有数据集的配置与本次采集不同。请使用新的输出目录，或恢复该数据集对应的采集配置。"
        if key == "preview" and tail.strip():
            return tail.strip()[-1500:]
        return "请展开运行日志查看原因。"

    def connect_vr(self, payload):
        self.assert_idle(allow_preview=True)
        serial = payload.get("serial")
        devices = self.adb_scan()
        if not isinstance(serial, str) or serial not in {r["id"] for r in devices if r["state"] == "device"}:
            raise ValueError("请选择已授权的头显；若未授权，请在头显中允许 USB 调试。")
        self.run(["adb", "-s", serial, "reverse", "tcp:63901", "tcp:63901"])
        self.vr_serial = serial
        if self.port_open(63901):
            self.log("VR 转发已建立，63901 端口已监听。请在头显中打开遥操作应用。")
            return
        service = ROOT / ".sysroot/xrobot-pc-service/opt/apps/roboticsservice"
        env = os.environ.copy()
        for key, paths in {"LD_LIBRARY_PATH": [service, service / "lib", service / "SDK/x64"],
                           "QT_PLUGIN_PATH": [service / "plugins"], "QT_QML_PATH": [service / "qml"]}.items():
            env[key] = os.pathsep.join([str(p) for p in paths] + ([env[key]] if env.get(key) else []))
        # The vendor shell script backgrounds the process. Launch its binary directly
        # so ownership, exit status and graceful stop stay observable.
        self.launch("vr", [service / "RoboticsServiceProcess"], cwd=service, env=env)
        self.log("请在头显中打开遥操作应用。端口监听不代表手柄数据已验证。")

    def preflight(self):
        self.assert_idle(allow_preview=True)
        self.scan()
        devices = self.devices()
        problems = []
        if self.viewer and self.viewer.poll() is None:
            problems.append("请先关闭相机识别窗口，释放相机")
        current_revision = revision(read_config(self.config)[0])
        rows = {r["id"]: r for r in self.inventory["can"]}
        for role in ROLES[:2]:
            row = rows.get(devices[role]["interface"])
            checked = self.verified.get(role)
            report_path = Path(devices[role]["motion"]["limits_report"])
            if not report_path.is_absolute():
                report_path = ROOT / report_path
            if not row or not self.can_ready(row):
                problems.append(f"{LABELS[role]} CAN 未就绪")
            if not checked or not row or checked["fingerprint"] != self.fingerprint(row) or time.time() - checked["time"] > 900:
                problems.append(f"请重新查询{LABELS[role]}报告（有效期 15 分钟）")
            elif checked.get("config_hash") != current_revision:
                problems.append("配置已变化，请重新核对并查询机械臂报告")
            elif not report_path.exists() or revision(report_path.read_text()) != checked["report_hash"]:
                problems.append(f"{LABELS[role]}报告已变化，请重新查询")
        for role, kind in zip(ROLES[2:], ("realsense", "realsense", "video")):
            if devices[role]["id"] not in {r["id"] for r in self.inventory[kind]}:
                problems.append(f"{LABELS[role]}未检测到")
        if devices["wrist_left"]["id"] == devices["wrist_right"]["id"]:
            problems.append("左右腕相机序列号重复")
        if self.vr_serial not in {r["id"] for r in self.inventory["adb"] if r["state"] == "device"}:
            problems.append("请连接已授权的 VR 头显")
        elif not any(line.split()[-2:] == ["tcp:63901", "tcp:63901"] for line in self.run(["adb", "-s", self.vr_serial, "reverse", "--list"]).splitlines()):
            problems.append("VR 端口转发未建立，请重新连接 VR")
        if not self.port_open(63901):
            problems.append("VR 服务尚未监听，请查看 VR 日志")
        from configure_piper_host import missing_runtime
        problems += [f"缺少运行文件：{p}" for p in missing_runtime(read_config(self.config)[1], ROOT, "debug")]
        if problems:
            raise ValueError("；".join(problems))
        recover_discard_if_needed(self.undo_dataset(read_config(self.config)[1]))
        try:
            self.run([ROOT / "target/debug/rollio", "collect", "--check-resume", "--config", self.config], timeout=30)
        except ValueError as exc:
            if "was recorded with a different project config" in str(exc):
                raise ValueError("所选目录中的数据集配置与本次采集不同，请在「采集任务」中换一个保存目录。") from exc
            raise
        self.log("接入检查通过。相机取流、手柄实时数据和实际运动仍需在采集界面确认。")

    def assert_cameras_available(self):
        """Never take cameras from an unowned preview or leftover driver."""
        names = {"rollio-camera-preview", "rollio-device-realsense", "rollio-device-v4l2", "realsense-viewer"}
        for path in Path("/proc").glob("[0-9]*/cmdline"):
            try:
                args = path.read_bytes().split(b"\0")
            except OSError:
                continue
            if args and Path(os.fsdecode(args[0])).name in names:
                raise ValueError(f"相机可能被已有进程占用（{Path(os.fsdecode(args[0])).name}，PID {path.parent.name}）。"
                                 "请先在原窗口停止预览或关闭相机识别窗口，再重试；不会自动终止其他进程。")

    def start_preview(self):
        self.assert_idle()
        self.assert_cameras_available()
        if self.viewer and self.viewer.poll() is None:
            raise ValueError("请先关闭 RealSense Viewer，释放相机。")
        self.scan()
        devices = self.devices()
        for role, kind in zip(ROLES[2:], ("realsense", "realsense", "video")):
            if devices[role]["id"] not in {row["id"] for row in self.inventory[kind]}:
                raise ValueError(f"{LABELS[role]}未检测到，请检查连接与已保存配置。")
        if devices["wrist_left"]["id"] == devices["wrist_right"]["id"]:
            raise ValueError("左右腕相机不能使用同一序列号。")
        binary = ROOT / "target/debug/rollio-camera-preview"
        if not binary.is_file():
            raise ValueError("相机预览程序尚未构建。")
        with socket.socket() as listener:
            listener.bind(("127.0.0.1", 0))
            self.preview_port = listener.getsockname()[1]
        log_dir = ROOT / "rollio-logs/device-console" / f"camera-preview-{time.time_ns()}"
        self.launch("preview", [binary, "--config", self.config, "--port", str(self.preview_port), "--log-dir", log_dir])
        self.log("已启动独立相机预览，不启动机械臂或数据录制。")

    def monitor_config(self, standalone):
        config = read_config(self.config)[1]
        port = config.get("ui", {}).get("http_port", 3000)
        if not isinstance(port, int) or not 1 <= port <= 65535:
            raise ValueError("采集界面端口无效。")
        preview = f"ws://127.0.0.1:{self.preview_port}" if standalone and self.preview_port else f"ws://127.0.0.1:{port}/ws/preview"
        return {"appMode": "collect", "controlWebsocketUrl": f"ws://127.0.0.1:{port}/ws/control",
                "previewWebsocketUrl": preview, "episodeKeyBindings": {"triggerKey": "s", "abortKey": "x"}}

    def start_collect(self, payload):
        if payload.get("confirmed") is not True:
            raise ValueError("请确认左右设备、机械臂周围空间及急停可用，再启动采集。")
        self.assert_idle(allow_preview=True)
        preview = self.processes.get("preview")
        if preview and preview.poll() is None:
            self.log("正在释放独立相机预览；正式采集将复用采集程序的预览流。")
            self.stop("preview")
        self.assert_cameras_available()
        self.preflight()
        text, config = read_config(self.config)
        if payload.get("revision") is not None and payload["revision"] != revision(text):
            raise ValueError("采集任务配置已变化，请重新核对后启动。")
        collection = collection_settings(config)
        prompt = collection["prompts"].get(collection["active"])
        args = [ROOT / "target/debug/rollio", "collect", "--config", self.config]
        if prompt is not None:
            args.extend(["--episode-prompt", prompt])
        writer_session = secrets.token_hex(16)
        self.launch("collect", args, env={**os.environ, "ROLLIO_DATASET_WRITER_SESSION": writer_session})
        self.collection_writer_session = writer_session
        self.last_discard = None

    @staticmethod
    def undo_dataset(config):
        storage = config.get("storage", {})
        if (storage.get("backend") == "local" and storage.get("output_path")
                and config.get("episode", {}).get("format") == "lerobot-v2.1"):
            return (ROOT / storage["output_path"]).resolve()
        return None

    def eligible_save(self, config, log):
        output = self.undo_dataset(config)
        receipt = last_save_receipt(log)
        if output is None or not receipt or (ROOT / receipt["output"]).resolve() != output:
            return None
        if self.last_discard and self.last_discard["receipt_id"] == receipt["id"]:
            return None
        return receipt

    def discard_recent_episode(self, payload):
        text, config = read_config(self.config)
        if payload.get("revision") != revision(text):
            raise ValueError("配置已变化，请刷新后核对最新保存回执。")
        process = self.processes.get("collect")
        if process is None:
            raise ValueError("本接入台会话没有可撤销的保存回执。")
        path = Path(self.process_files["collect"].name)
        with path.open("rb") as handle:
            handle.seek(max(0, path.stat().st_size - 65536))
            receipt = self.eligible_save(config, handle.read().decode("utf-8", errors="replace"))
        if not receipt or payload.get("receipt_id") != receipt["id"]:
            raise ValueError("最新保存回执已变化，或该集已撤销。")
        running = process.poll() is None
        if not running:
            self.assert_idle(allow_preview=True)
        if running and not self.collection_writer_session:
            raise ValueError("请停止当前采集服务后撤销该集。")
        self.last_discard = discard_last_episode(self.undo_dataset(config), receipt,
                                                 self.collection_writer_session if running else None)
        self.log(f"已撤销第 {self.last_discard['episode']} 集，本数据集剩余 {self.last_discard['remaining']} 集。"
                 f"恢复副本：{self.last_discard['backup']}")

    def stop(self, key):
        process = self.processes.get(key)
        if not process or process.poll() is not None:
            raise ValueError("接入台没有正在运行的该服务。")
        if key == "vr":
            self.assert_idle(allow_preview=True)
        self.log("正在正常停止服务，请等待退出；机械臂是否静止需现场确认。")
        process.send_signal(signal.SIGINT)
        try:
            process.wait(timeout=45)
        except subprocess.TimeoutExpired as exc:
            raise ValueError("服务尚未退出。请查看日志并确认现场状态；没有强制终止进程。") from exc
        self.log(f"{PROCESS_LABELS[key]}已退出。")

    def submit(self, action, payload):
        actions = {"scan": lambda: self.scan(), "save": lambda: self.save(payload),
                   "save_collection_task": lambda: self.save_collection_task(payload),
                   "discard_recent_episode": lambda: self.discard_recent_episode(payload),
                   "activate_can": lambda: self.activate_can(payload), "inspect": lambda: self.inspect_arms(payload),
                   "connect_vr": lambda: self.connect_vr(payload), "preflight": self.preflight,
                   "start_collect": lambda: self.start_collect(payload), "stop_collect": lambda: self.stop("collect"),
                   "stop_vr": lambda: self.stop("vr"), "viewer": self.open_viewer,
                   "start_preview": self.start_preview, "stop_preview": lambda: self.stop("preview")}
        if not isinstance(action, str) or action not in actions:
            raise ValueError("未知操作。")
        with self.lock:
            if self.job and self.job["status"] == "running":
                raise ValueError("上一项操作仍在进行，请等待完成。")
            self.job = {"action": action, "status": "running", "error": None}
        def work():
            try:
                if action in ("activate_can", "inspect", "start_collect", "connect_vr", "preflight", "start_preview"):
                    if payload.get("revision") != revision(read_config(self.config)[0]):
                        raise ValueError("配置已变化，请刷新页面并重新核对对应关系。")
                actions[action]()
            except Exception as exc:
                self.log(str(exc))
                with self.lock:
                    self.job.update(status="failed", error=str(exc))
            else:
                with self.lock:
                    self.job["status"] = "done"
        threading.Thread(target=work, daemon=True).start()

    def open_viewer(self):
        self.assert_idle()
        self.assert_cameras_available()
        if self.viewer and self.viewer.poll() is None:
            raise ValueError("RealSense Viewer 已打开，请切换到该窗口。")
        executable = shutil.which("realsense-viewer")
        if not executable:
            raise ValueError("本机未安装 RealSense Viewer。")
        # Use the system viewer's own library search path, not the collector sysroot.
        env = os.environ.copy()
        env.pop("LD_LIBRARY_PATH", None)
        self.viewer = subprocess.Popen([executable], env=env, stdout=subprocess.DEVNULL, stderr=subprocess.DEVNULL)
        self.log("已打开 RealSense Viewer。根据画面识别左右腕相机；完成后关闭窗口再采集。")

    @staticmethod
    def episode_guide(config):
        groups = config.get("control_groups", [])
        if len(groups) != 1:
            return None
        group = groups[0]
        episode = group.get("episode_controller", {})
        mode = group.get("mode_controller", {})
        buttons = {"left_controller": ("左 X", "左 Y"), "right_controller": ("右 A", "右 B")}
        if episode.get("device") != "xrobot" or episode.get("channel_type") not in buttons:
            return None
        trigger, abort = buttons[episode["channel_type"]]
        mode_button = buttons.get(mode.get("channel_type"), (None,))[0] if mode.get("device") == "xrobot" else None
        return {"trigger": trigger, "abort": abort, "mode": mode_button,
                "hold_ms": group.get("button_chord_ms", 150)}

    def report_current(self, role, devices, config_hash):
        checked = self.verified.get(role)
        if not checked or time.time() - checked["time"] >= 900:
            return False
        device = devices[role]
        row = next((r for r in self.inventory["can"] if r["id"] == device["interface"]), None)
        if not row or not self.can_ready(row) or checked.get("fingerprint") != self.fingerprint(row):
            return False
        if checked.get("config_hash") != config_hash:
            return False
        path = Path(device["motion"]["limits_report"])
        if not path.is_absolute():
            path = ROOT / path
        try:
            return checked.get("report_hash") == revision(path.read_text())
        except OSError:
            return False

    def snapshot(self):
        text, config = read_config(self.config)
        devices = {d["name"]: d for d in config["devices"]}
        processes = {}
        with self.lock:
            owned = [(key, process, Path(self.process_files[key].name)) for key, process in self.processes.items()]
        for key, process, path in owned:
            with path.open("rb") as stream:
                stream.seek(max(0, path.stat().st_size - (65536 if key == "collect" else 12000)))
                tail = stream.read().decode("utf-8", errors="replace")
            code = process.poll()
            processes[key] = {"running": code is None, "exit_code": code, "log": str(path), "tail": tail[-12000:],
                              "error": self.process_failure(key, path) if code not in (None, 0) else None}
            if key == "collect":
                processes[key]["last_save"] = self.eligible_save(config, tail)
        with self.lock:
            return {"product": "rollio-device-console", "config": str(self.config), "revision": revision(text),
                    "bindings": {role: devices[role]["id"] for role in ROLES},
                    "episode_guide": self.episode_guide(config),
                    "control_routes": [{"controller": pair["leader_channel_type"],
                                        "device": pair["follower_device"],
                                        "interface": devices[pair["follower_device"]].get("interface", "")}
                                       for pair in config.get("pairings", [])
                                       if pair.get("leader_device") == "xrobot" and pair.get("follower_channel_type") == "arm"
                                       and pair.get("follower_device") in devices],
                    "inventory": self.inventory, "job": self.job, "logs": list(self.logs),
                    "verified": {role: self.report_current(role, devices, revision(text)) for role in ROLES[:2]},
                    "processes": processes, "vr_port": self.port_open(63901),
                    "vr_serial": self.vr_serial, "preview_port": self.preview_port, "output": config.get("storage", {}).get("output_path", ""),
                    "collection": collection_settings(config),
                    "last_discard": self.last_discard if self.last_discard
                    and Path(self.last_discard["backup"]).parents[1] == self.undo_dataset(config) else None,
                    "collect_url": f"http://127.0.0.1:{config.get('ui', {}).get('http_port', 3000)}"}


class Handler(BaseHTTPRequestHandler):
    def log_message(self, *_):
        pass

    def respond(self, code, value, content_type="application/json; charset=utf-8"):
        data = json.dumps(value, ensure_ascii=False).encode() if isinstance(value, (dict, list)) else value
        self.send_response(code)
        self.send_header("Content-Type", content_type)
        self.send_header("Content-Length", str(len(data)))
        self.send_header("Cache-Control", "no-store")
        self.send_header("X-Content-Type-Options", "nosniff")
        if urlsplit(self.path).path == "/monitor":
            policy = "default-src 'self'; script-src 'self'; style-src 'self' 'unsafe-inline'; img-src 'self' blob: data:; connect-src 'self' ws://127.0.0.1:*; frame-ancestors 'self'; base-uri 'none'"
        else:
            policy = "default-src 'self'; script-src 'self'; style-src 'self'; img-src 'self' data:; frame-src 'self'; frame-ancestors 'none'; base-uri 'none'"
        self.send_header("Content-Security-Policy", policy)
        self.end_headers()
        self.wfile.write(data)

    def trusted(self):
        return self.headers.get("Host") in self.server.allowed_hosts

    def do_GET(self):
        if not self.trusted():
            return self.respond(403, {"error": "仅允许通过本机地址访问。"})
        try:
            parsed = urlsplit(self.path)
            if parsed.path == "/api/monitor-config":
                return self.respond(200, self.server.console.monitor_config(parse_qs(parsed.query).get("source") == ["standalone"]))
            if parsed.path == "/monitor" or parsed.path.startswith("/assets/"):
                root = (ROOT / "ui/web/dist").resolve()
                path = (root / ("index.html" if parsed.path == "/monitor" else parsed.path.lstrip("/"))).resolve()
                if not path.is_relative_to(root) or not path.is_file():
                    return self.respond(404, {"error": "预览界面尚未构建或资源不存在。"})
                return self.respond(200, path.read_bytes(), mimetypes.guess_type(path.name)[0] or "application/octet-stream")
            if self.path == "/api/state":
                state = self.server.console.snapshot()
                state["token"] = self.server.token
                return self.respond(200, state)
            assets = {"/": ("index.html", "text/html; charset=utf-8"),
                      "/app.js": ("app.js", "text/javascript; charset=utf-8"),
                      "/style.css": ("style.css", "text/css; charset=utf-8")}
            if self.path not in assets:
                return self.respond(404, {"error": "页面不存在。"})
            name, mime = assets[self.path]
            return self.respond(200, (ROOT / "ui/device-console" / name).read_bytes(), mime)
        except Exception as exc:
            return self.respond(500, {"error": str(exc)})

    def do_POST(self):
        origin = self.headers.get("Origin")
        if (not self.trusted() or self.headers.get("X-Console-Token") != self.server.token
                or (origin and origin not in {f"http://{h}" for h in self.server.allowed_hosts})):
            return self.respond(403, {"error": "请求未通过本机校验，请刷新页面。"})
        if self.path != "/api/action":
            return self.respond(404, {"error": "未知接口。"})
        try:
            length = int(self.headers.get("Content-Length", "0"))
            if not 0 < length <= 16384:
                raise ValueError("请求大小无效。")
            payload = json.loads(self.rfile.read(length))
            if not isinstance(payload, dict):
                raise ValueError("请求格式无效。")
            self.server.console.submit(payload.get("action"), payload)
            self.respond(202, {"accepted": True})
        except (ValueError, TypeError) as exc:
            self.respond(400, {"error": str(exc)})


def make_server(console, port):
    server = ThreadingHTTPServer(("127.0.0.1", port), Handler)
    server.daemon_threads = True
    server.console = console
    server.token = secrets.token_urlsafe(32)
    server.allowed_hosts = {f"127.0.0.1:{server.server_port}", f"localhost:{server.server_port}"}
    return server


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--port", type=int, default=8766)
    parser.add_argument("--config", type=Path, default=ROOT / "config/local/xrobot-piper-dual.toml")
    parser.add_argument("--open", action="store_true")
    args = parser.parse_args()
    console = Console(args.config)
    console.snapshot()  # Fail clearly before opening the browser if config is invalid.
    try:
        server = make_server(console, args.port)
    except OSError as exc:
        if args.open and exc.errno == errno.EADDRINUSE:
            try:
                url = f"http://127.0.0.1:{args.port}"
                with urlopen(url + "/api/state", timeout=2) as response:
                    existing = json.load(response)
                if existing.get("product") == "rollio-device-console" and existing.get("config") == str(args.config.resolve()):
                    webbrowser.open(url)
                    return
            except (OSError, ValueError):
                pass
        parser.exit(1, f"接入台无法启动：{exc}。请检查端口是否被占用。\n")
    url = f"http://127.0.0.1:{server.server_port}"
    print(f"Rollio 设备接入台：{url}", flush=True)
    if args.open:
        webbrowser.open(url)
    def terminate(_signum, _frame):
        raise KeyboardInterrupt
    signal.signal(signal.SIGTERM, terminate)
    try:
        server.serve_forever()
    except KeyboardInterrupt:
        for key in ("collect", "preview", "vr"):
            process = console.processes.get(key)
            if process and process.poll() is None:
                try:
                    console.stop(key)
                except ValueError as exc:
                    print(exc, flush=True)
    finally:
        server.server_close()


if __name__ == "__main__":
    main()
