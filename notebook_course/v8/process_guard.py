"""Run one worker until completion, or stop it when its Python owner disappears.

This file is mounted by itself into the worker. It needs no Docker socket,
course files, Python packages or privileged user.
"""
import argparse
import os
from pathlib import Path
import signal
import subprocess
import sys
import time


def run(lease, command, timeout):
    lease = Path(lease)
    stopped = False

    def stop(*_):
        nonlocal stopped
        stopped = True

    signal.signal(signal.SIGTERM, stop)
    signal.signal(signal.SIGINT, stop)
    if lease.read_text().strip() != "running":
        return 125
    stamp = lease.stat().st_mtime_ns
    last_change = time.monotonic()
    # Inherit the pipes directly: the controller's stdin/stdout protocol is unchanged.
    child = subprocess.Popen(command, start_new_session=True)
    try:
        while child.poll() is None:
            try:
                current = lease.stat().st_mtime_ns
                if current != stamp:
                    stamp, last_change = current, time.monotonic()
                alive = lease.read_text().strip() == "running"
            except OSError:
                alive = False
            if stopped or not alive or time.monotonic() - last_change > timeout:
                print("MRPC worker stopped: owner exited or heartbeat expired", file=sys.stderr, flush=True)
                return 125
            time.sleep(.25)
        return child.returncode if child.returncode >= 0 else 128 - child.returncode
    finally:
        try:
            os.killpg(child.pid, signal.SIGTERM)
        except ProcessLookupError:
            pass
        try:
            child.wait(timeout=3)
        except subprocess.TimeoutExpired:
            os.killpg(child.pid, signal.SIGKILL)
            child.wait(timeout=3)


if __name__ == "__main__":
    parser = argparse.ArgumentParser()
    parser.add_argument("--lease", required=True)
    parser.add_argument("--timeout", type=float, default=30)
    parser.add_argument("command", nargs=argparse.REMAINDER)
    args = parser.parse_args()
    command = args.command[1:] if args.command[:1] == ["--"] else args.command
    if not command or args.timeout <= 0:
        parser.error("a command and positive timeout are required")
    raise SystemExit(run(args.lease, command, args.timeout))
