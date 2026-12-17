#!/usr/bin/env python3
"""Local v8 Notebook entry. This container orchestrates sibling Docker workers.

The Docker socket belongs only to the local, trusted Notebook frontend. Formal
grading must not expose this frontend to students on the teacher's machine.
"""
import argparse
import fcntl
import hashlib
import json
import os
from pathlib import Path
import secrets
import shlex
import shutil
import socket
import subprocess
import sys
import time
from urllib.parse import quote
from urllib.request import Request, urlopen

ROOT = Path(__file__).resolve().parents[2]
sys.path.insert(0, str(ROOT))
from notebook_course.v8 import deployment, runtime, lifecycle
IMAGE = "osrf/ros:noetic-desktop-full"
ENTRY = "notebook_course/v8/notebooks/01_ROS工程与无人机建模.ipynb"
LABEL = "mrpc.v8.notebook"


def command(args, *, check=True, timeout=30):
    result = subprocess.run([str(x) for x in args], text=True, capture_output=True, timeout=timeout)
    if check and result.returncode:
        raise RuntimeError(result.stderr.strip() or result.stdout.strip() or "命令执行失败")
    return result


def initialize_course_history(root):
    """Give a new distributed folder a clean local baseline, without Git remotes."""
    manifest=root/'release.json'
    if (root/'.git').exists() or not manifest.is_file():return
    record=json.loads(manifest.read_text())
    if record.get('schema')!='mrpc-v8-release-1':return
    if not shutil.which('git'):
        raise RuntimeError('终端缺少 Git，无法建立本作业的本地修改记录。')
    command(['git','-C',root,'init'])
    command(['git','-C',root,'symbolic-ref','HEAD','refs/heads/course-work'])
    command(['git','-C',root,'add','--','.'])
    command(['git','-C',root,'-c','user.name=MRPC2026 Course','-c','user.email=course@mrpc.invalid',
             '-c','commit.gpgsign=false','-c','core.hooksPath=/dev/null','commit','-m',
             '[other]Record the distributed course baseline'])
    print('已建立本地 course-work 分支，便于用 git diff 查看自己的修改；没有配置远端。')


def inspect(name):
    result = command(["docker", "inspect", name], check=False)
    return json.loads(result.stdout)[0] if result.returncode == 0 else None


def owned(item, root, data):
    labels = item["Config"].get("Labels") or {}
    return (labels.get(LABEL) == "true" and labels.get("mrpc.v8.root") == str(root)
            and labels.get("mrpc.v8.data") == str(data))


def workers(root, data):
    identifiers = command(["docker", "ps", "-aq", "--filter", "label=" + lifecycle.WORKER_LABEL + "=true",
                           "--filter", "label=mrpc.v8.root=" + str(root),
                           "--filter", "label=mrpc.v8.data=" + str(data)]).stdout.split()
    result = []
    for identifier in identifiers:
        item = inspect(identifier)  # A --rm worker may have finished since docker ps.
        if item and lifecycle.owned_worker(item, root, data):
            result.append(item)
    return result


def stop_workers(root, data):
    removed = []
    for item in workers(root, data):
        result = command(["docker", "rm", "-f", item["Id"]], check=False)
        if result.returncode and inspect(item["Id"]):
            raise RuntimeError("实验容器清理失败：" + item["Name"] + "\n" + result.stderr)
        removed.append(item["Name"].lstrip("/"))
    return removed


def discard_failed_root_service(item, root, name):
    """Recover an exited sudo-created frontend without adopting /root paths."""
    if not item:
        return None
    labels = item["Config"].get("Labels") or {}
    user = item["Config"].get("User", "").split(":", 1)[0]
    if (labels.get(LABEL) != "true" or labels.get("mrpc.v8.root") != str(root)
            or user not in ("", "0", "root")):
        return item
    if item["State"]["Running"]:
        raise RuntimeError("本目录的旧 Notebook 正以 root 运行；先保存作业，再用 docker stop "
                           + name + " 停止它，然后以普通用户重新启动。")
    command(["docker", "rm", name])
    print("已清理本目录此前以 root 创建的停止容器；Notebook和挂载的数据文件保留，改用当前用户的目录。")
    return None


def connection(item):
    environment = dict(v.split("=", 1) for v in item["Config"]["Env"] if "=" in v)
    ports = item["NetworkSettings"].get("Ports") or item.get("HostConfig", {}).get("PortBindings") or {}
    bindings = ports.get("8888/tcp") or []
    local = [b for b in bindings if b["HostIp"] == "127.0.0.1"]
    if len(local) != 1:
        raise RuntimeError("本目录的 v8 容器没有唯一的本地 Notebook 端口")
    port = int(local[0]["HostPort"])
    token = environment["JUPYTER_TOKEN"]
    base = "http://127.0.0.1:" + str(port)
    url = base + "/notebooks/" + quote(ENTRY, safe="/") + "?token=" + quote(token, safe="")
    return port, token, base, url


def ready(item):
    try:
        port, token, base, url = connection(item)
        request = Request(base + "/api/status", headers={"Authorization": "token " + token})
        with urlopen(request, timeout=2) as response:
            result = json.load(response)
            return response.status == 200 and "started" in result
    except (OSError, ValueError, KeyError):
        return False


def available_port(preferred):
    # Docker Desktop can publish on Windows without a WSL listener. Exclude
    # Docker's published ports before checking whether WSL/Linux can bind them.
    identifiers = command(["docker", "ps", "-q"]).stdout.split()
    occupied = set()
    if identifiers:
        for item in json.loads(command(["docker", "inspect", *identifiers]).stdout):
            for bindings in (item["NetworkSettings"].get("Ports") or {}).values():
                occupied.update(int(b["HostPort"]) for b in bindings or [])
    for port in range(preferred, min(preferred + 100, 65536)):
        if port in occupied:
            continue
        with socket.socket() as test:
            try:
                test.bind(("0.0.0.0", port))
                return port
            except OSError:
                continue
    raise RuntimeError("所选端口附近没有可用端口，请用 --port 指定其他起始端口")


def show(item, root, data, reused=False):
    port, _, _, url = connection(item)
    print(("复用本目录正在运行的 v8 Notebook。" if reused else "v8 Notebook 已就绪。"))
    print("总入口：" + url)
    print("第1章文件：" + str(root / ENTRY))
    print("构建与实验数据：" + str(data))
    print("服务容器：" + item["Name"].lstrip("/"))
    stop = ["bash", str(root / "start_course.sh"), "stop"]
    print("关闭终端后仍可使用；保存作业后停止网页与本目录实验：" + shlex.join(stop))
    record = dict(schema="mrpc-v8-notebook-service-1", container=item["Name"].lstrip("/"),
                  root=str(root), data=str(data), port=port, entry=str(root / ENTRY),
                  url=url, docker_socket_scope="local_trusted_notebook_only")
    (data / "server" / "service.json").write_text(json.dumps(record, ensure_ascii=False, indent=2) + "\n")


def notebook_templates(runtime_dir):
    """Extend the pinned Notebook 7 page in this container's temporary directory."""
    source = next(Path("/mrpc-tools/venv/lib").glob("python*/site-packages/notebook/templates"))
    target = Path(runtime_dir) / "templates"
    shutil.copytree(source, target, dirs_exist_ok=True)
    page = target / "notebooks.html"
    script = Path(__file__).with_name("cell_links.js").read_text(encoding="utf-8")
    page.write_text(page.read_text(encoding="utf-8").replace(
        "</body>", "<script>\n" + script + "\n</script>\n</body>"), encoding="utf-8")
    return target


def serve():
    """Inside-container startup: one foreground Jupyter process, no regeneration."""
    deployment.require_regular_user()
    env = os.environ.copy()
    env.update(PATH="/mrpc-tools/venv/bin:" + env["PATH"],
               JUPYTER_CONFIG_DIR="/mrpc-data/jupyter-config",
               JUPYTER_DATA_DIR="/mrpc-data/jupyter-data",
               JUPYTER_RUNTIME_DIR="/tmp/mrpc-v8-jupyter-" + str(os.getuid()),
               IPYTHONDIR="/mrpc-data/ipython", MPLCONFIGDIR="/mrpc-data/matplotlib")
    os.umask(0o077)
    for key in ("HOME", "JUPYTER_CONFIG_DIR", "JUPYTER_DATA_DIR", "JUPYTER_RUNTIME_DIR", "IPYTHONDIR", "MPLCONFIGDIR"):
        Path(env[key]).mkdir(parents=True, exist_ok=True)
    # Check that sibling-container orchestration works before declaring service ready.
    command(["docker", "info", "--format", "{{.ServerVersion}}"])
    executable = "/mrpc-tools/venv/bin/python"
    args = [executable, "-m", "notebook", "--no-browser", "--ServerApp.ip=0.0.0.0",
            "--ServerApp.port=8888", "--ServerApp.port_retries=0",
            "--JupyterNotebookApp.templates_dir=" + str(notebook_templates(env["JUPYTER_RUNTIME_DIR"])),
            "--JupyterNotebookApp.expose_app_in_browser=True",
            "--ServerApp.root_dir=/home/ros1_ws", "--ServerApp.default_url=/notebooks/" + ENTRY,
            "--ContentsManager.files_handler_class=notebook_course.v8.utf8_files.Utf8FileHandler"]
    os.execve(executable, args, env)


def main(argv=None):
    parser = argparse.ArgumentParser(description="启动、查询或停止本目录的 MRPC2026 v8 Notebook")
    parser.add_argument("action", nargs="?", choices=("start", "restart", "setup", "status", "stop", "serve"), default="start")
    parser.add_argument("--root", type=Path, default=ROOT)
    parser.add_argument("--data-dir", type=Path)
    parser.add_argument("--tools-dir", type=Path)
    parser.add_argument("--port", type=int, default=int(os.environ.get("MRPC_UI_PORT", "18890")))
    parser.add_argument("--image", default=IMAGE)
    parser.add_argument("--bootstrap", action="store_true", help="在 Docker 中安装固定版本 Notebook 工具")
    parser.add_argument("--headless", action="store_true", help="不传入桌面连接；仍可运行无图形评测")
    args = parser.parse_args(argv)
    if args.action == "serve":
        serve()
        return 0
    if not 1024 <= args.port <= 65535:
        parser.error("--port 必须在 1024–65535 之间")
    deployment.check_docker_access()
    root = args.root.resolve()
    identifier = hashlib.sha256(str(root).encode()).hexdigest()[:12]
    data, tools = deployment.data_locations(identifier, args.data_dir, args.tools_dir)
    name = "mrpc-v8-notebook-" + identifier
    config_directory = Path(os.environ.get("XDG_CONFIG_HOME", str(Path.home() / ".config"))) / "mrpc2026/launchers"
    config_file = config_directory / (identifier + ".json")
    saved = json.loads(config_file.read_text()) if config_file.is_file() else {}
    implicit_data = not args.data_dir and not os.environ.get("MRPC_V8_DATA_DIR") and not os.environ.get("MRPC_EXTERNAL_ROOT")
    implicit_tools = not args.tools_dir and not os.environ.get("MRPC_NOTEBOOK_TOOLS_DIR") and not os.environ.get("MRPC_EXTERNAL_ROOT")
    if saved.get("root") == str(root):
        if implicit_data and saved.get("data"):
            data = Path(saved["data"])
        if implicit_tools and saved.get("tools"):
            tools = Path(saved["tools"])
    # A launcher update must not silently switch a live course to a new data
    # directory merely because its default storage policy changed.
    current = inspect(name)
    if current:
        labels = current["Config"].get("Labels") or {}
        user = current["Config"].get("User", "").split(":", 1)[0]
        if (labels.get(LABEL) == "true" and labels.get("mrpc.v8.root") == str(root)
                and user not in ("", "0", "root")):
            if implicit_data:
                data = Path(labels["mrpc.v8.data"])
            if implicit_tools:
                mounted_tools = [mount["Source"] for mount in current.get("Mounts", [])
                                 if mount.get("Destination") == "/mrpc-tools"]
                if len(mounted_tools) == 1:
                    tools = Path(mounted_tools[0])
    data.mkdir(parents=True, exist_ok=True)
    (data / "server").mkdir(exist_ok=True)
    # Keep locks and IPC mounts under the same user-owned directory as the
    # launcher settings. A stale Docker bind source in /tmp may belong to root.
    lock_dir = config_directory / "runtime"
    lock_dir.mkdir(mode=0o700, parents=True, exist_ok=True)
    with (lock_dir / (identifier + ".lock")).open("w") as lock:
        fcntl.flock(lock, fcntl.LOCK_EX)
        current = discard_failed_root_service(inspect(name), root, name)
        config_directory.mkdir(parents=True, exist_ok=True)
        config_file.write_text(json.dumps(dict(root=str(root), data=str(data), tools=str(tools)), indent=2) + "\n")
        config_file.chmod(0o600)
        if args.action == "setup":
            if not args.bootstrap:
                raise RuntimeError("首次安装请运行 setup --bootstrap；工具只安装在 Docker 挂载目录中。")
            from notebook_course.v8.bootstrap import install
            report = install(root, tools, args.image)
            cli, info = deployment.prepare_cli(tools)
            print("Notebook 工具已就绪：" + str(tools))
            print("Docker CLI 类型：" + info["linkage"])
            print(json.dumps(report, ensure_ascii=False))
            return 0
        if current and not owned(current, root, data):
            raise RuntimeError("同名容器不属于本目录及数据目录，未改动它：" + name)
        if args.action == "stop":
            if current:
                command(["docker", "rm", "-f", name])
            removed = stop_workers(root, data)
            print("本目录的 Notebook 已停止，已清理 %d 个实验容器；源文件与实验数据保留。" % len(removed))
            return 0
        restart_connection = connection(current) if current and args.action == "restart" else None
        if current and current["State"]["Running"] and args.action != "restart":
            if ready(current):
                show(current, root, data, reused=True)
                return 0
            raise RuntimeError("本目录的 v8 容器仍在运行但页面未就绪；请查看 docker logs " + name
                               + "。确认无需保留会话后可用 stop 重启。")
        if args.action == "status":
            print("本目录的 v8 Notebook 尚未启动。")
            return 1
        if not (root / ENTRY).is_file():
            raise RuntimeError("缺少第1章 Notebook：" + str(root / ENTRY))
        initialize_course_history(root)
        if args.bootstrap:
            from notebook_course.v8.bootstrap import install
            install(root, tools, args.image)
        if not (tools / "venv/bin/python").exists():
            raise RuntimeError("缺少工具环境 " + str(tools / "venv") + "；先执行 setup --bootstrap，并使用相同 --tools-dir。")
        cli, cli_info = deployment.prepare_cli(tools)
        docker_socket = deployment.local_docker_socket()
        for relative in ("notebook_course/v8/student", "notebook_course/v8/notebooks"):
            folder = root / relative
            if not os.access(folder, os.W_OK) or any(not os.access(p, os.W_OK) for p in folder.iterdir() if p.is_file()):
                raise RuntimeError("当前用户不能编辑作业文件，请修正该目录所有者：" + str(folder))
        command(["docker", "image", "inspect", args.image, "--format", "{{.Id}}"])
        if current:
            command(["docker", "rm", "-f", name])  # matching owner labels verified above
        stop_workers(root, data)
        ipc = lock_dir / (identifier + "-ipc")
        ipc.mkdir(exist_ok=True)
        (data / "home").mkdir(exist_ok=True)
        preferred = restart_connection[0] if restart_connection else args.port
        requested_port = preferred
        for attempt in range(10):
            port = available_port(preferred)
            token = restart_connection[1] if restart_connection else secrets.token_urlsafe(32)
            invocation = ["docker", "run", "--rm", "-d", "--name", name,
                          "--label", LABEL + "=true", "--label", "mrpc.v8.root=" + str(root),
                          "--label", "mrpc.v8.data=" + str(data),
                          "--user", str(os.getuid()) + ":" + str(os.getgid()),
                          "--group-add", str(docker_socket.stat().st_gid),
                          "--read-only", "--cap-drop", "ALL", "--security-opt", "no-new-privileges",
                          "--tmpfs", "/tmp:rw,nosuid,size=512m", "--pids-limit", "256",
                          "--memory", "3g", "--cpus", "4", "--publish", "127.0.0.1:" + str(port) + ":8888",
                          "--mount", f"type=bind,src={root},dst=/home/ros1_ws",
                          "--mount", f"type=bind,src={data},dst=/mrpc-data",
                          "--mount", f"type=bind,src={tools},dst=/mrpc-tools,readonly",
                          "--mount", f"type=bind,src={ipc},dst=/ipc",
                          "--mount", f"type=bind,src={cli},dst=/usr/local/bin/docker,readonly",
                          "--mount", "type=bind,src=" + str(docker_socket) + ",dst=/var/run/docker.sock",
                          "--workdir", "/home/ros1_ws"]
            environment = dict(HOME="/mrpc-data/home", USER=os.environ.get("USER", "student"),
                               LANG="C.UTF-8", LC_ALL="C.UTF-8", PYTHONDONTWRITEBYTECODE="1",
                               MRPC_V8_DATA="/mrpc-data", MRPC_HOST_ROOT=str(root),
                               MRPC_HOST_DATA=str(data), MRPC_HOST_IPC=str(ipc),
                               JUPYTER_TOKEN=token, DOCKER_HOST="unix:///var/run/docker.sock",
                               DISABLE_ROS1_EOL_WARNINGS="1")
            if not args.headless:
                try:
                    invocation += runtime.gui_docker_args()
                except (RuntimeError, ValueError, OSError) as error:
                    print("RViz 图形连接未启用（Notebook 仍会继续启动）：" + str(error), flush=True)
                    print("如需 RViz，请从普通用户的图形桌面终端启动；处理方法见 notebook_course/v8/DEPLOYMENT.md。", flush=True)
            for key, value in environment.items():
                invocation += ["-e", key + "=" + value]
            invocation += [args.image, "bash", "-c",
                           "exec > >(tee /mrpc-data/server/startup.log) 2>&1\n"
                           "source /opt/ros/noetic/setup.bash\nexec python3 -m notebook_course.v8.launch serve"]
            created = command(invocation, check=False, timeout=60)
            if created.returncode == 0:
                break
            failed = inspect(name)
            if failed and owned(failed, root, data) and failed["State"]["Status"] == "created":
                command(["docker", "rm", name])
            bind_error = any(word in created.stderr.lower() for word in
                             ("port is already allocated", "ports are not available", "address already in use"))
            if not bind_error or port >= 65535:
                raise RuntimeError(created.stderr.strip())
            preferred = port + 1
        else:
            raise RuntimeError("多次端口绑定失败，请使用 --port 指定其他起始端口")
        if port != requested_port:
            print("端口 %d 已占用或不可绑定，本次使用 %d。" % (requested_port, port))
        for _ in range(60):
            current = inspect(name)
            if not current or not current["State"]["Running"]:
                break
            if ready(current):
                show(current, root, data)
                return 0
            time.sleep(.5)
        log_file = data / "server/startup.log"
        if log_file.is_file():
            details = log_file.read_text(errors="replace")
        else:
            logs = command(["docker", "logs", "--tail", "100", name], check=False)
            details = logs.stdout + logs.stderr
            log_file.write_text(details)
        tail = "\n".join(details.splitlines()[-20:])
        raise RuntimeError("Notebook 启动未成功，日志：" + str(data / "server/startup.log")
                           + ("\n容器日志末尾：\n" + tail if tail else "\n容器没有输出启动日志。"))


if __name__ == "__main__":
    try:
        raise SystemExit(main())
    except (OSError, ValueError, RuntimeError, subprocess.SubprocessError) as error:
        print("v8 启动失败：" + str(error), file=sys.stderr)
        raise SystemExit(1)
