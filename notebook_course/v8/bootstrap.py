"""Install pinned Notebook tools inside the existing ROS Docker image."""
import argparse
import fcntl
import hashlib
import json
import os
from pathlib import Path
import subprocess
import sys
import time
import uuid
from urllib.request import urlopen

from . import lifecycle

ROOT = Path(__file__).resolve().parents[2]
PIP_NAME = "pip-24.3.1-py3-none-any.whl"
PIP_URL = "https://files.pythonhosted.org/packages/ef/7d/500c9ad20238fcfcb4cb9243eede163594d7020ce87bd9610c9e02771876/" + PIP_NAME
PIP_SHA256 = "3790624780082365f47549d032f3770eeb2b1e8bd1f7b2e02dace1afa361b4ed"


def inside(tools, requirements):
    tools.mkdir(parents=True, exist_ok=True)
    wheel = tools / "downloads" / PIP_NAME
    wheel.parent.mkdir(exist_ok=True)
    if not wheel.exists() or hashlib.sha256(wheel.read_bytes()).hexdigest() != PIP_SHA256:
        with urlopen(PIP_URL, timeout=60) as response:
            payload = response.read()
        if hashlib.sha256(payload).hexdigest() != PIP_SHA256:
            raise RuntimeError("pip bootstrap wheel SHA256 不匹配")
        wheel.write_bytes(payload)
    python = tools / "venv/bin/python"
    if not python.exists():
        subprocess.run([sys.executable, "-m", "venv", "--system-site-packages", "--without-pip", str(tools / "venv")], check=True)
    environment = os.environ.copy()
    environment.update(PYTHONPATH=str(wheel), PIP_DISABLE_PIP_VERSION_CHECK="1", PIP_CACHE_DIR=str(tools / "pip-cache"))
    subprocess.run([str(python), "-m", "pip", "install", "--no-index", str(wheel)], env=environment, check=True)
    environment.pop("PYTHONPATH", None)
    subprocess.run([str(python), "-m", "pip", "install", "--only-binary=:all:", "--index-url", "https://pypi.org/simple",
                    "--retries", "3", "--timeout", "40", "-r", str(requirements)], env=environment, check=True)
    report = subprocess.check_output([str(python), "-c",
        "import json,sys,notebook,nbformat,nbclient,numpy,matplotlib; "
        "print(json.dumps(dict(python=sys.version.split()[0],notebook=notebook.__version__,"
        "nbformat=nbformat.__version__,nbclient=nbclient.__version__,numpy=numpy.__version__,matplotlib=matplotlib.__version__)))"], text=True)
    result = json.loads(report)
    result.update(schema="mrpc-v8.1-tools-1", requirements_sha256=hashlib.sha256(requirements.read_bytes()).hexdigest(),
                  pip_wheel_sha256=PIP_SHA256, image_id=os.environ["MRPC_BOOTSTRAP_IMAGE_ID"])
    (tools / "ready.json").write_text(json.dumps(result, indent=2) + "\n")


def install(root, tools, image):
    tools = Path(tools).resolve()
    tools.mkdir(parents=True, exist_ok=True)
    requirements = Path(root) / "notebook_course/requirements-lock.txt"
    image_id = subprocess.check_output(["docker", "image", "inspect", image, "--format", "{{.Id}}"], text=True).strip()
    expected = hashlib.sha256(requirements.read_bytes()).hexdigest()
    key = hashlib.sha256(str(tools).encode()).hexdigest()[:16]
    with (Path("/tmp") / ("mrpc-v8.1-bootstrap-" + str(os.getuid()) + "-" + key + ".lock")).open("w") as lock:
        fcntl.flock(lock, fcntl.LOCK_EX)
        ready = tools / "ready.json"
        if ready.is_file():
            previous = json.loads(ready.read_text())
            if previous.get("requirements_sha256") == expected and previous.get("image_id") == image_id and (tools / "venv/bin/python").exists():
                return dict(previous, cached=True)
        identifiers = subprocess.check_output(["docker", "ps", "-q"], text=True).split()
        if identifiers:
            containers = json.loads(subprocess.check_output(["docker", "inspect", *identifiers], text=True))
            for container in containers:
                if any(mount.get("Source") == str(tools) and mount.get("Destination") == "/mrpc-tools"
                       for mount in container.get("Mounts", [])):
                    raise RuntimeError("工具目录仍被运行中的 Notebook 使用；请选择新的 --tools-dir，或先停止对应作业服务。")
        name = "mrpc-v8-bootstrap-" + uuid.uuid4().hex[:12]
        command = ["docker", "run", "--rm", "--name", name, "--label", "mrpc.v8.bootstrap=true",
                   "--user", str(os.getuid()) + ":" + str(os.getgid()), "--cap-drop", "ALL",
                   "--security-opt", "no-new-privileges", "--memory", "2g", "--cpus", "2",
                   "--mount", "type=bind,src=" + str(Path(root).resolve()) + ",dst=/home/ros1_ws,readonly",
                   "--mount", "type=bind,src=" + str(tools) + ",dst=/mrpc-tools",
                   "-e", "HOME=/tmp", "-e", "PYTHONDONTWRITEBYTECODE=1",
                   "-e", "MRPC_BOOTSTRAP_IMAGE_ID=" + image_id, "--workdir", "/home/ros1_ws"]
        command += lifecycle.worker_options(tools)
        command += [image, *lifecycle.guarded([
            "bash", "-c", "source /opt/ros/noetic/setup.bash\nexec python3 -m notebook_course.v8.bootstrap --inside --tools-dir /mrpc-tools"])]
        started = time.monotonic()
        print("正在容器内安装固定版本 Notebook 工具；日志：" + str(tools / "bootstrap.log"), flush=True)
        with (tools / "bootstrap.log").open("w") as log:
            try:
                result = subprocess.run(command, stdout=log, stderr=subprocess.STDOUT, timeout=1200)
            finally:
                subprocess.run(["docker", "rm", "-f", name], stdout=subprocess.DEVNULL, stderr=subprocess.DEVNULL)
        if result.returncode:
            raise RuntimeError("Notebook 工具安装失败，详见 " + str(tools / "bootstrap.log"))
        report = json.loads(ready.read_text())
        report.update(wall_s=time.monotonic() - started, cached=False)
        return report


if __name__ == "__main__":
    parser = argparse.ArgumentParser()
    parser.add_argument("--inside", action="store_true")
    parser.add_argument("--tools-dir", type=Path, required=True)
    parser.add_argument("--root", type=Path, default=ROOT)
    parser.add_argument("--image", default="osrf/ros:noetic-desktop-full")
    args = parser.parse_args()
    if args.inside:
        inside(args.tools_dir, ROOT / "notebook_course/requirements-lock.txt")
    else:
        from .deployment import check_docker_access
        check_docker_access()
        print(json.dumps(install(args.root, args.tools_dir, args.image), ensure_ascii=False))
