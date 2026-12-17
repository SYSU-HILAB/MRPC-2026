"""Course ownership and parent-process heartbeats for temporary containers."""
import atexit
import os
from pathlib import Path
import threading
import uuid

ROOT = Path(__file__).resolve().parents[2]
WORKER_LABEL = "mrpc.v8.managed-worker"
LEASE_TIMEOUT = 30


def host_path(path):
    """Translate the launcher's bind mounts to Docker host paths."""
    path = Path(path).resolve()
    for inside, outside in ((ROOT, os.environ.get("MRPC_HOST_ROOT")),
                            (Path("/mrpc-data"), os.environ.get("MRPC_HOST_DATA")),
                            (Path("/ipc"), os.environ.get("MRPC_HOST_IPC"))):
        if outside:
            try:
                return str(Path(outside) / path.relative_to(inside))
            except ValueError:
                pass
    return str(path)


class ProcessLease:
    """A readonly bind of this inode lets a worker detect a dead Python owner."""
    def __init__(self):
        directory = (Path("/ipc") if os.environ.get("MRPC_HOST_IPC")
                     else Path("/tmp") / ("mrpc-v8-leases-" + str(os.getuid())))
        directory.mkdir(parents=True, exist_ok=True)
        self.path = directory / ("lease-" + uuid.uuid4().hex)
        self.path.write_text("running\n")
        self.path.chmod(0o644)  # Only this file is mounted, with readonly access.
        self.pid = os.getpid()
        self.closed = threading.Event()
        self.thread = threading.Thread(target=self._refresh, daemon=True)
        self.thread.start()
        atexit.register(self.close)

    def _refresh(self):
        while not self.closed.wait(1):
            try:
                os.utime(self.path, None)
            except OSError:
                return  # The worker will time out if the lease becomes unavailable.

    def close(self):
        if os.getpid() != self.pid or self.closed.is_set():
            return
        self.closed.set()
        self.thread.join(timeout=2)
        try:
            self.path.write_text("stopped\n")
            self.path.unlink()  # Existing bind mounts retain the stopped inode.
        except OSError:
            pass


_lease = None
_lock = threading.Lock()


def process_lease():
    global _lease
    with _lock:
        if _lease is None or _lease.pid != os.getpid() or _lease.closed.is_set():
            _lease = ProcessLease()
        return _lease


def worker_options(data=None):
    if data is None:
        data = os.environ.get("MRPC_V8_DATA", ROOT)
    lease = process_lease()
    return ["--label", WORKER_LABEL + "=true",
            "--label", "mrpc.v8.root=" + host_path(ROOT),
            "--label", "mrpc.v8.data=" + host_path(data),
            "--mount", "type=bind,src=" + host_path(lease.path) + ",dst=/mrpc-lease,readonly",
            "--mount", "type=bind,src=" + host_path(Path(__file__).with_name("process_guard.py"))
            + ",dst=/mrpc-process-guard.py,readonly"]


def guarded(command):
    return ["python3", "/mrpc-process-guard.py", "--lease", "/mrpc-lease",
            "--timeout", str(LEASE_TIMEOUT), "--", *command]


def owned_worker(item, root, data):
    labels = item.get("Config", {}).get("Labels") or {}
    return (labels.get(WORKER_LABEL) == "true"
            and labels.get("mrpc.v8.root") == str(root)
            and labels.get("mrpc.v8.data") == str(data))
