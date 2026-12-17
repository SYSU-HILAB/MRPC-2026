"""Compile small student modules and broker them outside the trusted ROS process.

Run this module on the Docker host or through the course launcher's host-path
mapping. The worker receives a read-only executable, lifecycle guard and heartbeat
file plus stdin/stdout: no ROS network, Docker socket, course directory,
truth logs, or grade directory is mounted into it.
"""
import argparse
import csv
import hashlib
import json
import math
import os
from pathlib import Path
import select
import signal
import shutil
import socket
import struct
import subprocess
import threading
import time
import uuid

from . import lifecycle
from .lifecycle import host_path

ROOT = Path(__file__).resolve().parents[2]
CPP = Path(__file__).resolve().parent / "cpp"
IMAGE = "osrf/ros:noetic-desktop-full"


def _xauthority_cookie(source, display_number):
    """Export only this local display's cookie, using Xauthority FamilyWild.

    Docker has a different hostname. Copying an Ubuntu FamilyLocal record
    unchanged therefore fails even when the file is mounted successfully.
    """
    payload = Path(source).read_bytes()
    if len(payload) > 1024 * 1024:
        raise ValueError("Xauthority 文件过大")
    position, records = 0, []
    while position < len(payload):
        if position + 2 > len(payload):
            raise ValueError("无效的 Xauthority 文件")
        position += 2  # existing address family
        fields = []
        for _ in range(4):
            if position + 2 > len(payload):
                raise ValueError("无效的 Xauthority 文件")
            length = struct.unpack_from(">H", payload, position)[0]
            position += 2
            if position + length > len(payload):
                raise ValueError("无效的 Xauthority 文件")
            fields.append(payload[position:position + length])
            position += length
        address, number, name, cookie = fields
        # GNOME/Xwayland uses an empty display number as a wildcard (libXau).
        # Narrow it to the selected display when exporting to a container.
        if number in (b"", display_number.encode()) and name == b"MIT-MAGIC-COOKIE-1":
            records.append(struct.pack(">H", 65535) + b"".join(
                struct.pack(">H", len(value)) + value
                for value in (b"", display_number.encode(), name, cookie)))
    if not records:
        raise RuntimeError("Xauthority 中没有 DISPLAY=:" + display_number
                           + " 对应的登录凭据；请在当前桌面的普通用户终端中检查 DISPLAY 与 XAUTHORITY。")
    output = b"".join(records)
    directory = Path("/tmp") / ("mrpc-v8-x11-" + str(os.getuid()))
    directory.mkdir(mode=0o700, exist_ok=True)
    directory.chmod(0o700)
    target = directory / (hashlib.sha256(output).hexdigest()[:20] + ".xauth")
    if not target.exists():
        descriptor = os.open(str(target), os.O_WRONLY | os.O_CREAT | os.O_EXCL, 0o600)
        with os.fdopen(descriptor, "wb") as stream:
            stream.write(output)
    return target


def gui_docker_args():
    """Local X11 on Ubuntu/Xwayland or WSLg; used by frontend and ROS workers."""
    display = os.environ.get("DISPLAY", "")
    try:
        number = display.rsplit(":", 1)[1].split(".", 1)[0]
        if not number.isdigit():
            raise ValueError()
    except (IndexError, ValueError):
        raise RuntimeError("未检测到本机 DISPLAY；无桌面时可使用 gui=False")
    host_socket = os.environ.get("MRPC_HOST_X11_SOCKET_DIR", "/tmp/.X11-unix")
    candidates = (Path(host_socket), Path("/tmp/.X11-unix"))
    if not any((directory / ("X" + number)).is_socket() for directory in candidates):
        raise RuntimeError("找不到 DISPLAY 的本机 X11 socket；请在桌面终端或支持 WSLg 的 WSL 中启动")
    args = ["--mount", "type=bind,src=" + host_socket + ",dst=/tmp/.X11-unix,readonly",
            "-e", "DISPLAY=:" + number, "-e", "LIBGL_ALWAYS_SOFTWARE=1",
            "-e", "QT_X11_NO_MITSHM=1", "-e", "MRPC_HOST_X11_SOCKET_DIR=" + host_socket]
    inherited = os.environ.get("MRPC_HOST_XAUTHORITY")
    authority = Path(os.environ["XAUTHORITY"]) if os.environ.get("XAUTHORITY") else Path.home() / ".Xauthority"
    if inherited and authority.is_file():
        host_authority = inherited
    elif authority.is_file():
        host_authority = str(_xauthority_cookie(authority, number))
    elif Path("/mnt/wslg").is_dir() or os.environ.get("MRPC_X11_AUTH_MODE") == "none":
        args += ["-e", "MRPC_X11_AUTH_MODE=none"]
        return args
    else:
        raise RuntimeError("Ubuntu 图形会话需要可读 XAUTHORITY；请从当前桌面终端启动，或使用 gui=False")
    args += ["--mount", "type=bind,src=" + host_authority + ",dst=/mrpc-xauthority,readonly",
             "-e", "XAUTHORITY=/mrpc-xauthority", "-e", "MRPC_HOST_XAUTHORITY=" + host_authority]
    return args


def sha256(path):
    result = hashlib.sha256()
    with Path(path).open("rb") as stream:
        for chunk in iter(lambda: stream.read(1024 * 1024), b""):
            result.update(chunk)
    return result.hexdigest()


def write_json(path, value):
    path = Path(path)
    path.parent.mkdir(parents=True, exist_ok=True)
    temporary = path.with_suffix(path.suffix + ".tmp")
    temporary.write_text(json.dumps(value, ensure_ascii=False, indent=2, allow_nan=False) + "\n")
    temporary.replace(path)


def docker_limits(name, image, memory="384m", cpus="1", user="65534:65534", *, owner_data=None):
    return ["docker", "run", "--rm", "--name", name, "--label", "mrpc.v8.worker=true",
            "--network", "none", "--read-only", "--cap-drop", "ALL",
            "--security-opt", "no-new-privileges", "--pids-limit", "32",
            "--memory", memory, "--memory-swap", memory, "--cpus", cpus,
            "--user", user, "--ulimit", "cpu=120:120",
            "--tmpfs", "/tmp:rw,noexec,nosuid,size=16m,mode=1777"] + lifecycle.worker_options(owner_data)


def compile_module(source, output, kind="controller", image=IMAGE,
                   dynamics_library=None, timeout=90, *, owner_data=None):
    """Compile only a student header plus the supplied worker, with cache binding.

    source is the one student header, output a teacher-owned directory. A model
    module links the precompiled ORIGINAL quadrotor_dynamics static library.
    """
    if kind not in ("controller", "model", "outer"):
        raise ValueError("kind must be controller, outer or model")
    source, output = Path(source).resolve(), Path(output).resolve()
    if not source.is_file() or source.stat().st_size > 512 * 1024:
        raise ValueError("student module must be a regular file <=512 KiB")
    image_id = subprocess.check_output(["docker", "image", "inspect", image,
                                       "--format", "{{.Id}}"], text=True).strip()
    library = Path(dynamics_library).resolve() if dynamics_library else None
    if kind == "model" and (library is None or not library.is_file()):
        raise ValueError("model worker needs the precompiled original dynamics library")
    inputs = {"kind": kind, "source": sha256(source), "image": image_id,
              "flags": "g++ -std=c++14 -O2 -Wall -Wextra -fmax-errors=8 -I/usr/include/eigen3",
              "framework": {p.name: sha256(p) for p in
                            [CPP / "course_api.h", CPP / (kind + "_worker.cpp")]}}
    if library:
        inputs["dynamics_library"] = sha256(library)
        inputs["dynamics_header"] = sha256(ROOT / "src/quadrotor_dynamics/include/dynamics/Quadrotor.h")
    key = hashlib.sha256(json.dumps(inputs, sort_keys=True).encode()).hexdigest()
    output.mkdir(parents=True, exist_ok=True)
    manifest_path = output / "build.json"
    executable = output / "worker"
    if manifest_path.exists() and executable.is_file():
        previous = json.loads(manifest_path.read_text())
        if previous.get("key") == key and previous.get("binary_sha256") == sha256(executable):
            return dict(previous, cached=True, executable=str(executable))
    snapshot = output / "source"
    snapshot.mkdir(exist_ok=True)
    filename = "dynamics.h" if kind == "model" else "controller.h"
    shutil.copyfile(source, snapshot / filename)
    name = "mrpc-v8-build-" + uuid.uuid4().hex[:12]
    command = docker_limits(name, image, "1g", "2", str(os.getuid()) + ":" + str(os.getgid()), owner_data=owner_data)
    command += ["--mount", f"type=bind,src={host_path(snapshot)},dst=/student,readonly",
                "--mount", f"type=bind,src={host_path(CPP)},dst=/framework,readonly",
                "--mount", f"type=bind,src={host_path(output)},dst=/out"]
    if library:
        command += ["--mount", f"type=bind,src={host_path(library)},dst=/library/libquadrotor_dynamics.a,readonly",
                    "--mount", f"type=bind,src={host_path(ROOT / 'src/quadrotor_dynamics/include')},dst=/dynamics,readonly"]
    command += [image, *lifecycle.guarded(["g++"]), "-std=c++14", "-O2", "-Wall", "-Wextra",
                "-fmax-errors=8", "-I/usr/include/eigen3", "-I/student", "-I/framework"]
    if library:
        command += ["-I/dynamics"]
    command += ["/framework/" + kind + "_worker.cpp"]
    if library:
        command += ["/library/libquadrotor_dynamics.a"]
    command += ["-o", "/out/worker"]
    started = time.monotonic()
    with (output / "compile.log").open("w") as log:
        try:
            result = subprocess.run(command, stdout=log, stderr=subprocess.STDOUT, timeout=timeout)
        finally:
            subprocess.run(["docker", "rm", "-f", name], stdout=subprocess.DEVNULL, stderr=subprocess.DEVNULL)
    if result.returncode:
        raise RuntimeError("模块编译失败，见 " + str(output / "compile.log"))
    executable.chmod(0o755)
    report = dict(key=key, inputs=inputs, binary_sha256=sha256(executable),
                  executable=str(executable), wall_s=time.monotonic() - started, cached=False)
    write_json(manifest_path, report)
    return report


class PipeReader:
    def __init__(self, stream):
        self.fd = stream.fileno()
        self.buffer = b""

    def line(self, timeout, limit=4096):
        deadline = time.monotonic() + timeout
        while b"\n" not in self.buffer:
            left = deadline - time.monotonic()
            if left <= 0 or not select.select([self.fd], [], [], max(0, left))[0]:
                raise TimeoutError("student module response timeout")
            part = os.read(self.fd, 4096)
            if not part:
                raise RuntimeError("student module exited before replying")
            self.buffer += part
            if len(self.buffer) > limit:
                raise ValueError("student module output exceeds protocol limit")
        line, self.buffer = self.buffer.split(b"\n", 1)
        return line.decode("ascii", errors="strict")


def run_model(executable, output, scenario="hover", duration=2.0,
              probe_input=None, image=IMAGE, timeout=20, *, owner_data=None):
    """Run the original dynamics library plus student RHS in an isolated worker.

    The returned model samples are mathematical assignment outputs, not the
    trusted vehicle truth used by later controller scoring. Teacher probes must
    compare them against independently evaluated expected derivatives/results.
    """
    if scenario not in ("hover", "pulse", "probe"):
        raise ValueError("unsupported model scenario")
    executable, output = Path(executable).resolve(), Path(output).resolve()
    output.mkdir(parents=True, exist_ok=True)
    payload = (probe_input or "").encode("ascii")
    if len(payload) > 65536:
        raise ValueError("model probe input too large")
    name = "mrpc-v8-model-" + uuid.uuid4().hex[:12]
    invocation = docker_limits(name, image, owner_data=owner_data)
    invocation += ["-i", "--mount", f"type=bind,src={host_path(executable)},dst=/worker,readonly",
                   image, *lifecycle.guarded(["/worker", "--scenario", scenario, "--duration", str(duration)])]
    started = time.monotonic()
    process = subprocess.Popen(invocation, stdin=subprocess.PIPE, stdout=subprocess.PIPE,
                               stderr=subprocess.PIPE, bufsize=0)
    stdout, stderr = bytearray(), bytearray()
    readers = {process.stdout.fileno(): stdout, process.stderr.fileno(): stderr}
    pending = memoryview(payload)
    input_fd = process.stdin.fileno()
    os.set_blocking(input_fd, False)
    error = None
    try:
        while readers:
            left = timeout - (time.monotonic() - started)
            if left <= 0:
                raise TimeoutError("model worker timeout")
            if not pending and not process.stdin.closed:
                process.stdin.close()
            ready, writable, _ = select.select(list(readers), [input_fd] if pending else [], [], min(.2,left))
            if writable:
                sent = os.write(input_fd, pending[:4096])
                pending = pending[sent:]
            for fd in ready:
                part = os.read(fd, 4096)
                if part:
                    readers[fd].extend(part)
                    if len(readers[fd]) > 1024 * 1024:
                        raise ValueError("model worker output exceeds 1 MiB")
                else:
                    readers.pop(fd)
        process.wait(timeout=5)
        if process.returncode:
            raise RuntimeError("model worker failed: " + stderr.decode(errors="replace")[:2000])
    except Exception as exc:
        error = str(exc)
    finally:
        subprocess.run(["docker", "rm", "-f", name], stdout=subprocess.DEVNULL, stderr=subprocess.DEVNULL)
        if process.poll() is None:
            process.kill()
        process.wait(timeout=5)
    result_path = output / ("probe.txt" if scenario=="probe" else "state.csv")
    result_path.write_bytes(stdout)
    (output / "stderr.log").write_bytes(stderr)
    record = dict(schema="mrpc-v8-model-runtime-1", model_source="student_callback_original_library",
                  scenario=scenario, duration_s=duration, binary_sha256=sha256(executable),
                  status="failed" if error else "passed", reason=error,
                  output=str(result_path), wall_s=time.monotonic()-started)
    write_json(output / "runtime.json", record)
    if error:
        raise RuntimeError(error)
    return record


class ControllerBroker:
    """One controller instance per run; disposable worker has no shared writes."""
    def __init__(self, executable, socket_path, parameters, output, image=IMAGE,
                 response_timeout=0.1, *, owner_data=None, excitation=None):
        self.executable = Path(executable).resolve()
        self.socket_path = Path(socket_path)
        self.output = Path(output)
        self.image = image
        self.owner_data = owner_data
        if excitation is not None:
            raise ValueError("The complete-controller interface does not inject an outer-loop excitation")
        self.trace = None
        self.binary_sha256 = sha256(self.executable)
        self.response_timeout = response_timeout
        value = json.loads(Path(parameters).read_text()) if isinstance(parameters, (str, Path)) else parameters
        from .contract import validate_parameters
        validate_parameters(value)
        flat = [x for key in ("kp", "kd", "kR", "kOmega") for x in value[key]]
        self.parameters = value
        self.gain_text = " ".join(format(v, ".17g") for v in flat)
        self.name = "mrpc-v8-control-" + uuid.uuid4().hex[:12]
        self.process = None
        self.server = None
        self.thread = None
        self.stop_event = threading.Event()
        self.elapsed = []
        self.error = None
        self.stderr_bytes = bytearray()
        self.socket_bound = False
        self.closed_report = None

    def start(self):
        if self.process is not None or self.closed_report is not None:
            raise RuntimeError("a controller broker can only be started once")
        if len(str(self.socket_path).encode()) >= 104:
            raise ValueError("Unix socket path must be shorter than 104 bytes")
        self.output.mkdir(parents=True, exist_ok=True)
        self.trace = (self.output / "control.csv").open("w", newline="")
        self.trace_writer = csv.writer(self.trace)
        self.trace_writer.writerow(["t", "dt", "x", "y", "z", "vx", "vy", "vz",
            "qx", "qy", "qz", "qw", "wx", "wy", "wz",
            "rx", "ry", "rz", "rvx", "rvy", "rvz", "rax", "ray", "raz",
            "yaw_ref", "yaw_rate_ref", "mass", "gravity", "Jx", "Jy", "Jz",
            "fx", "fy", "fz", "qdx", "qdy", "qdz", "qdw", "mx", "my", "mz"])
        self.socket_path.parent.mkdir(parents=True, exist_ok=True)
        if self.socket_path.exists():
            raise FileExistsError("controller socket already exists: " + str(self.socket_path))
        invocation = docker_limits(self.name, self.image, owner_data=self.owner_data)
        invocation += ["-i", "--mount", f"type=bind,src={host_path(self.executable)},dst=/worker,readonly",
                       self.image, *lifecycle.guarded(["/worker"])]
        self.process = subprocess.Popen(invocation, stdin=subprocess.PIPE, stdout=subprocess.PIPE,
                                        stderr=subprocess.PIPE, bufsize=0)
        self.reader = PipeReader(self.process.stdout)

        def drain_stderr():
            while True:
                part = self.process.stderr.read(4096)
                if not part:
                    break
                remaining = 1024 * 1024 - len(self.stderr_bytes)
                if remaining > 0:
                    self.stderr_bytes.extend(part[:remaining])
        threading.Thread(target=drain_stderr, daemon=True).start()
        try:
            if self.reader.line(20) != "READY 2":
                raise ValueError("invalid controller startup handshake")
            self.server = socket.socket(socket.AF_UNIX, socket.SOCK_STREAM)
            self.server.bind(str(self.socket_path))
            self.socket_bound = True
            self.socket_path.chmod(0o600)
            self.server.listen(1)
            self.server.settimeout(0.25)
            self.thread = threading.Thread(target=self._serve, daemon=True)
            self.thread.start()
            write_json(self.output / "session.json", dict(container=self.name,
                       socket=str(self.socket_path), broker_pid=os.getpid(),
                       executable_sha256=self.binary_sha256))
            return self
        except Exception as error:
            self.error = str(error)
            self.close()
            raise

    def _serve(self):
        connection = None
        try:
            while not self.stop_event.is_set():
                try:
                    connection, _ = self.server.accept()
                    break
                except socket.timeout:
                    continue
            if connection is None:
                return
            connection.settimeout(0.25)
            data = b""
            sequence = 0
            while not self.stop_event.is_set():
                try:
                    part = connection.recv(4096)
                except socket.timeout:
                    continue
                if not part:
                    break
                data += part
                if len(data) > 8192:
                    raise ValueError("controller request exceeds protocol limit")
                while b"\n" in data:
                    raw, data = data.split(b"\n", 1)
                    fields = raw.decode("ascii").split()
                    # U seq time dt p3 v3 q4 omega3 reference_p3/v3/a3
                    if len(fields) != 33 or fields[0] != "U2" or int(fields[1]) != sequence + 1:
                        raise ValueError("invalid controller request shape/sequence")
                    values = [float(v) for v in fields[2:]]
                    if not all(math.isfinite(v) for v in values):
                        raise ValueError("nonfinite controller request")
                    sequence += 1
                    start = time.monotonic()
                    self.process.stdin.write(raw + b" " + self.gain_text.encode() + b"\n")
                    self.process.stdin.flush()
                    response = self.reader.line(self.response_timeout, 512)
                    elapsed = (time.monotonic() - start) * 1000
                    answer = response.split()
                    if len(answer) != 12 or answer[0] != "C2" or int(answer[1]) != sequence:
                        raise ValueError("invalid controller response shape/sequence")
                    if not all(math.isfinite(float(v)) for v in answer[2:]):
                        raise ValueError("nonfinite controller command")
                    command = [float(v) for v in answer[2:]]
                    if abs(math.sqrt(sum(v*v for v in command[3:7]))-1)>1e-6:
                        raise ValueError("controller desired quaternion must have unit norm")
                    self.trace_writer.writerow(values + command)
                    self.elapsed.append(elapsed)
                    connection.sendall((response + "\n").encode())
        except Exception as error:
            if not self.stop_event.is_set():
                self.error = str(error)
        finally:
            if connection:
                connection.close()

    def close(self):
        if self.closed_report is not None:
            return self.closed_report
        self.stop_event.set()
        if self.thread:
            self.thread.join(timeout=1)
        if self.server:
            self.server.close()
        if self.process:
            subprocess.run(["docker", "rm", "-f", self.name], stdout=subprocess.DEVNULL,
                           stderr=subprocess.DEVNULL)
            try:
                self.process.wait(timeout=5)
            except subprocess.TimeoutExpired:
                self.process.kill()
                self.process.wait(timeout=5)
        if self.socket_bound and self.socket_path.exists():
            self.socket_path.unlink()
        if self.trace is not None:
            self.trace.close()
        self.output.mkdir(parents=True, exist_ok=True)
        (self.output / "worker-stderr.log").write_bytes(self.stderr_bytes)
        if sha256(self.executable) != self.binary_sha256:
            self.error = "controller executable changed during run"
        report = dict(schema="mrpc-v8-controller-runtime-1", binary_sha256=self.binary_sha256,
                      parameters=self.parameters, requests=len(self.elapsed),
                      response_wall_max_ms=max(self.elapsed) if self.elapsed else None,
                      response_wall_mean_ms=sum(self.elapsed) / len(self.elapsed) if self.elapsed else None,
                      response_deadline_ms=self.response_timeout * 1000,
                      error=self.error, status="failed" if self.error else "closed",
                      isolation=dict(network="none", root_readonly=True, uid=65534,
                                     mounts=["worker executable: read-only", "process guard: read-only",
                                             "owner heartbeat: read-only"], trusted_ros_access=False))
        write_json(self.output / "runtime.json", report)
        self.closed_report = report
        return report

    def __enter__(self):
        return self.start()

    def __exit__(self, *_):
        self.close()


def main():
    p = argparse.ArgumentParser()
    commands = p.add_subparsers(dest="command", required=True)
    build = commands.add_parser("build")
    build.add_argument("--source", type=Path, required=True)
    build.add_argument("--output", type=Path, required=True)
    build.add_argument("--kind", choices=("controller", "model"), default="controller")
    build.add_argument("--dynamics-library", type=Path)
    build.add_argument("--image", default=IMAGE)
    broker = commands.add_parser("broker")
    broker.add_argument("--executable", type=Path, required=True)
    broker.add_argument("--socket", type=Path, required=True)
    broker.add_argument("--parameters", type=Path, required=True)
    broker.add_argument("--output", type=Path, required=True)
    broker.add_argument("--image", default=IMAGE)
    a = p.parse_args()
    if a.command == "build":
        print(json.dumps(compile_module(a.source, a.output, a.kind, a.image, a.dynamics_library),
                         ensure_ascii=False, indent=2))
    else:
        def stop_signal(*_):
            raise KeyboardInterrupt()
        signal.signal(signal.SIGTERM, stop_signal)
        with ControllerBroker(a.executable, a.socket, a.parameters, a.output, a.image) as runner:
            print("READY", a.socket, flush=True)
            try:
                while runner.thread.is_alive():
                    time.sleep(0.2)
            except KeyboardInterrupt:
                pass


if __name__ == "__main__":
    main()
