"""Host-side deployment helpers; no host ROS or Python packages are required."""
import hashlib
import json
import os
from pathlib import Path
import re
import shlex
import shutil
import stat
import subprocess


def require_regular_user():
    """Keep the host files, desktop session and Notebook under the same UID."""
    if os.getuid() == 0 or os.geteuid() == 0:
        raise RuntimeError(
            "请使用桌面登录用户启动作业，不要给整个启动/准备脚本加 sudo。\n"
            "sudo 会切换用户目录、图形凭据和文件所有者，Jupyter 也会拒绝默认的 root 启动。\n"
            "先在普通用户终端按 README 配置 Docker 用户组，重新登录桌面后确认 docker info 成功，再启动作业。")


def check_docker_access():
    """Check before creating Git history, caches or service containers."""
    require_regular_user()
    try:
        result = subprocess.run(["docker", "info", "--format", "{{.ServerVersion}}"],
                                text=True, capture_output=True, timeout=30)
    except FileNotFoundError as error:
        raise RuntimeError("终端缺少 Docker CLI，请先按 README 安装并启动 Docker。") from error
    except subprocess.TimeoutExpired as error:
        raise RuntimeError("连接 Docker 超时；请先在当前普通用户终端检查 docker info。") from error
    if result.returncode == 0:
        return result.stdout.strip()
    detail = (result.stderr or result.stdout).strip()
    if any(word in detail.lower() for word in ("permission denied", "access is denied", "operation not permitted")):
        raise RuntimeError(
            "当前用户没有 Docker 访问权限；请勿改为 sudo bash 启动作业。\n"
            "原生 Ubuntu 的普通用户终端中执行：\n"
            "  sudo groupadd -f docker\n"
            '  sudo usermod -aG docker "$USER"\n'
            "然后注销并重新登录桌面（只新开终端不够），运行 docker info 确认权限已生效。\n"
            "Docker 组具有管理容器及主机的权限，应由本机管理员授权。\n"
            "Docker 原始信息：" + detail)
    raise RuntimeError(
        "当前用户无法连接 Docker；请先确认 Docker 服务正在运行，并检查 docker context ls 与 docker info。\n"
        "Docker 原始信息：" + detail)


def data_locations(identifier, data=None, tools=None):
    external = os.environ.get("MRPC_EXTERNAL_ROOT")
    if external:
        default_data = Path(external) / "notebook-v8-workspaces" / identifier
        default_tools = Path(external) / "notebook-tools"
    else:
        default_data = Path(os.environ.get("XDG_DATA_HOME") or Path.home() / ".local/share") / "mrpc2026/workspaces" / identifier
        default_tools = Path(os.environ.get("XDG_CACHE_HOME") or Path.home() / ".cache") / "mrpc2026/notebook-tools"
    data = data or os.environ.get("MRPC_V8_DATA_DIR") or default_data
    tools = tools or os.environ.get("MRPC_NOTEBOOK_TOOLS_DIR") or default_tools
    return Path(data).expanduser().resolve(), Path(tools).expanduser().resolve()


def local_docker_socket():
    endpoint = os.environ.get("DOCKER_HOST")
    if not endpoint:
        endpoint = subprocess.check_output(
            ["docker", "context", "inspect", "--format", "{{.Endpoints.docker.Host}}"], text=True).strip()
    if not endpoint.startswith("unix://"):
        raise RuntimeError("本地作业需要 Unix socket Docker context；远程 Docker 的文件挂载路径不适用。")
    path = Path(endpoint[7:]).resolve()
    if not path.exists() or not stat.S_ISSOCK(path.stat().st_mode):
        raise RuntimeError("Docker socket 不存在：" + str(path))
    return path


def prepare_cli(tools, executable=None):
    """Bundle a Linux Docker CLI and, when needed, its matching ELF loader/libs.

    Ubuntu's dynamically linked CLI may need a newer glibc than the ROS image.
    Its own loader runs only this client; image system libraries stay untouched.
    The bundle contains no Docker context, credentials, daemon or plugins.
    """
    executable = Path(executable or shutil.which("docker") or "").resolve()
    if not executable.is_file() or executable.read_bytes()[:4] != b"\x7fELF":
        raise RuntimeError("需要 Linux Docker CLI；WSL 请先启用 Docker Desktop 的发行版集成。")
    result = subprocess.run(["ldd", str(executable)], text=True, capture_output=True)
    output = result.stdout + result.stderr
    libraries = []
    loader = None
    if "not found" in output:
        raise RuntimeError("宿主 Docker CLI 缺少共享库：" + output.strip())
    for line in output.splitlines():
        match = re.search(r"(?:=>\s*)?(/[^\s]+)", line)
        if match:
            original = Path(match.group(1))
            if original.is_file():
                libraries.append((original.name, original.resolve()))
                if original.name.startswith(("ld-linux", "ld-musl", "ld-")):
                    loader = original.name
    if result.returncode and not any(text in output for text in ("not a dynamic executable", "statically linked")):
        raise RuntimeError("无法检查 Docker CLI 依赖：" + output.strip())
    if libraries and not loader:
        raise RuntimeError("未识别动态 Docker CLI 的 ELF loader：" + output.strip())
    digest = hashlib.sha256(executable.read_bytes())
    for filename, library in sorted(libraries):
        digest.update(filename.encode())
        digest.update(library.read_bytes())
    key = digest.hexdigest()[:20]
    directory = Path(tools) / "docker-cli" / key
    directory.mkdir(parents=True, exist_ok=True)
    binary = directory / "docker"
    if not binary.exists():
        shutil.copyfile(executable, binary)
        binary.chmod(0o755)
    container_base = "/mrpc-tools/docker-cli/" + key
    if libraries:
        (directory / "lib").mkdir(exist_ok=True)
        for filename, library in libraries:
            target = directory / "lib" / filename
            if not target.exists():
                shutil.copyfile(library, target)
                target.chmod(0o755)
        invocation = [container_base + "/lib/" + loader, "--library-path", container_base + "/lib",
                      container_base + "/docker"]
    else:
        invocation = [container_base + "/docker"]
    wrapper = directory / "run-docker"
    wrapper.write_text("#!/bin/sh\nexec " + shlex.join(invocation) + ' "$@"\n', encoding="utf-8")
    wrapper.chmod(0o755)
    record = dict(schema="mrpc-v8.1-docker-cli-1", source=str(executable), key=key,
                  linkage="dynamic" if loader else "static", loader=loader,
                  libraries=[name for name, _ in libraries])
    (directory / "bundle.json").write_text(json.dumps(record, indent=2) + "\n")
    return wrapper, record
