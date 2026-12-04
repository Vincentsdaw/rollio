#!/usr/bin/env python3
"""Install the verified local NTP sources while robot collection is stopped.

Default: print the proposed configuration and any running robot processes.
--apply: requires root, backs up the existing drop-in and restarts timesyncd.
This script never controls a robot, changes proxy settings or disables NTP.
"""
from __future__ import annotations

import argparse
import os
import subprocess
import sys
import tempfile
import time
from pathlib import Path

DROP_IN = Path('/etc/systemd/timesyncd.conf.d/80-rollio-stable-ntp.conf')
CONFIG = '''# Rollio host clock: verified on 2026-12-03 with NTP queries, without setting time.
# ntp1.aliyun.com -> 8.149.241.96; ntp2.aliyun.com -> 203.107.6.88.
# Numeric addresses avoid the local proxy's fake-IP DNS routing.
# Recheck these addresses if the network or time service changes.
[Time]
NTP=
NTP=8.149.241.96 203.107.6.88
FallbackNTP=
FallbackNTP=8.149.241.96 203.107.6.88
PollIntervalMinSec=32
PollIntervalMaxSec=128
'''


def robot_processes(proc_root=Path('/proc')):
    found = []
    for entry in proc_root.iterdir():
        if not entry.name.isdecimal():
            continue
        try:
            argv = [v.decode(errors='replace') for v in (entry / 'cmdline').read_bytes().split(b'\0') if v]
        except (FileNotFoundError, ProcessLookupError):
            continue
        except PermissionError as exc:
            raise RuntimeError(f'Cannot verify process {entry.name}; leave collection stopped and run as root.') from exc
        if not argv:
            continue
        names = {Path(arg).name for arg in argv[:4]}
        collection = Path(argv[0]).name == 'rollio' and 'collect' in argv
        piper = 'rollio-device-piper' in names or any(
            arg == 'rollio_device_piper' or arg.startswith('rollio_device_piper.')
            for arg in argv[:4]
        )
        if collection or piper:
            found.append({'pid': int(entry.name), 'command': ' '.join(argv[:5])})
    return found


def ensure_stopped(scan=robot_processes):
    running = scan()
    if running:
        detail = '\n'.join(f"  PID {p['pid']}: {p['command']}" for p in running)
        raise RuntimeError('Collection/PiPER processes are still running. Stop collection first:\n' + detail)


def write_atomic(path, content, mode=0o644):
    with tempfile.NamedTemporaryFile(dir=path.parent, prefix='.rollio-ntp-', delete=False) as stream:
        temporary = Path(stream.name)
        try:
            stream.write(content)
            stream.flush()
            os.fsync(stream.fileno())
            os.chmod(temporary, mode)
        except BaseException:
            temporary.unlink(missing_ok=True)
            raise
    try:
        os.replace(temporary, path)
    finally:
        temporary.unlink(missing_ok=True)


def apply_configuration(path=DROP_IN, *, scan=robot_processes, run=subprocess.run):
    if os.geteuid() != 0:
        raise RuntimeError('Root is required. Run this script with sudo from your terminal.')
    ensure_stopped(scan)
    # The destination is a fixed systemd drop-in, never an arbitrary root command.
    if path.parent.is_symlink() or path.is_symlink():
        raise RuntimeError(f'Refusing a symlink at {path} or its parent.')
    if path.exists() and not path.is_file():
        raise RuntimeError(f'Not a regular file: {path}')
    previous = path.read_bytes() if path.exists() else None
    previous_mode = path.stat().st_mode & 0o777 if path.exists() else 0o644
    desired = CONFIG.encode()
    if previous == desired:
        return {'changed': False, 'path': str(path), 'backup': None}
    path.parent.mkdir(parents=True, exist_ok=True, mode=0o755)
    backup = None
    if previous is not None:
        backup = path.with_name(f'{path.name}.backup-{time.time_ns()}')
        with backup.open('xb') as stream:
            stream.write(previous)
        os.chmod(backup, previous_mode)
    write_atomic(path, desired)
    restart_attempted = False
    try:
        # Check again immediately before a service restart that may step the clock.
        ensure_stopped(scan)
        restart_attempted = True
        run(['systemctl', 'restart', 'systemd-timesyncd.service'], check=True, timeout=30)
    except Exception as exc:
        if previous is None:
            path.unlink()
        else:
            write_atomic(path, previous, previous_mode)
        try:
            if restart_attempted:
                ensure_stopped(scan)
                run(['systemctl', 'restart', 'systemd-timesyncd.service'], check=True, timeout=30)
        except Exception as restore_exc:
            raise RuntimeError(f'Configuration restored, but service recovery failed: {restore_exc}') from exc
        raise RuntimeError(f'New configuration failed; previous configuration restored: {exc}') from exc
    return {'changed': True, 'path': str(path), 'backup': str(backup) if backup else None}


def main(argv=None):
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--apply', action='store_true', help='install the drop-in and restart time sync (root required)')
    args = parser.parse_args(argv)
    print(f'Target: {DROP_IN}\n\n{CONFIG}', flush=True)
    if not args.apply:
        ensure_stopped()
        print('Preview only. No settings changed. Keep collection stopped for application and verification.')
        return 0
    result = apply_configuration()
    print('Installed.' if result['changed'] else 'Already installed; no restart performed.')
    if result['backup']:
        print(f"Previous drop-in backup: {result['backup']}")
    print('Keep collection stopped until the new server and clock stability have been verified.')
    subprocess.run(['timedatectl', 'timesync-status'], check=False, timeout=10)
    return 0


if __name__ == '__main__':
    try:
        raise SystemExit(main())
    except (RuntimeError, OSError, subprocess.SubprocessError) as exc:
        print(f'ERROR: {exc}', file=sys.stderr)
        raise SystemExit(1) from None
