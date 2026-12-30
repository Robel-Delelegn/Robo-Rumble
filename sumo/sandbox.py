"""Isolation for models and sparring controllers.

  box.py    what they can do: read Python, a few packages and their own folder. Nothing can be
            written, no network, no programs, no access to other processes. Before a model file
            is read, opening files is switched off altogether.
  systemd   how much they can use: memory, processes, processor time, total time.

Needs no admin rights and nothing to install: it uses Landlock and seccomp of the Linux kernel.
If it cannot be set up, nothing runs: there is no unisolated fallback for models.
"""
import json
import os
import platform
import shutil
import socket
import subprocess
import sys
import sysconfig
import tempfile
import threading
from functools import lru_cache
from pathlib import Path

import numpy

from .box import READ_DIR, READ_FILE

HERE = Path(__file__).resolve().parent
LIMITS = dict(memory_mb=1024, processes=32, cpu_percent=100, lifetime_s=1200)
PACKAGES = ("numpy", "numpy.libs", "onnxruntime", "onnx", "google", "ml_dtypes", "typing_extensions.py")
PYTHON = os.path.realpath(sys._base_executable)
LIBRARIES = ("/usr/lib", "/usr/lib64", "/lib", "/lib64", "/etc/ld.so.cache", sysconfig.get_path("stdlib"),
             sysconfig.get_path("platstdlib"), os.path.join(sys.base_prefix, "lib"))
# ONNX Runtime wants to know the processor type and core list.
INFO = ("/proc/cpuinfo", "/sys/devices/system/cpu/possible", "/sys/devices/system/cpu/present",
        "/dev/null", "/dev/urandom")


class SandboxError(Exception):
    """Isolation is not available, so models must not run."""


def scope():
    return ["systemd-run", "--user", "--scope", "--quiet", "--collect",
            "-p", f"MemoryMax={LIMITS['memory_mb']}M", "-p", "MemorySwapMax=0",
            "-p", f"TasksMax={LIMITS['processes']}", "-p", f"CPUQuota={LIMITS['cpu_percent']}%",
            "-p", "OOMPolicy=kill", "-p", f"RuntimeMaxSec={LIMITS['lifetime_s']}", "--"]


def command(entry_folder, worker):
    """The full command line that runs a worker on one entry folder, isolated."""
    site = Path(numpy.__file__).resolve().parent.parent
    kit = HERE / "kit.py"
    files = [*INFO, *LIBRARIES, *(site / p for p in PACKAGES), worker, kit, entry_folder]
    rules = [(str(site), READ_DIR)]         # the names of installed packages, not their content
    for p in dict.fromkeys(os.path.realpath(f) for f in files if os.path.exists(f)):
        rules.append((p, READ_FILE | READ_DIR if os.path.isdir(p) else READ_FILE))
    config = dict(rules=rules, worker=str(worker), arguments=[str(kit), str(entry_folder), str(site)])
    return [*scope(), "/usr/bin/env", "-i", "PATH=/usr/bin", "HOME=/", "LANG=C.UTF-8", "OMP_NUM_THREADS=1",
            "OPENBLAS_NUM_THREADS=1", PYTHON, "-I", "-S", "-u", "-B", str(HERE / "box.py"), json.dumps(config)]


def _environment():
    keep = {k: os.environ[k] for k in ("XDG_RUNTIME_DIR", "DBUS_SESSION_BUS_ADDRESS") if k in os.environ}
    keep.setdefault("XDG_RUNTIME_DIR", f"/run/user/{os.getuid()}")
    return {"PATH": "/usr/bin:/bin", **keep}


def launch(entry_folder, worker=HERE / "worker.py", **popen):
    """Start an isolated worker. The caller owns the process and its pipes."""
    return subprocess.Popen(command(entry_folder, worker), cwd="/", env=_environment(), start_new_session=True,
                            **popen)


PROBE = r"""
import ctypes, os, socket, sys
secret, port, platform_pid = sys.argv[2] + "/../secret", int(open(sys.argv[2] + "/port").read()), os.getppid()
sys.path.append(sys.argv[3])
import numpy
import box
bad = []
def must_fail(what, call):
    try: call()
    except OSError: return
    bad.append(what + " is possible")
def files(when):
    must_fail("reading other files" + when, lambda: open(secret).read())
    must_fail("listing folders" + when, lambda: os.listdir("/"))
    must_fail("reading /etc" + when, lambda: open("/etc/passwd").read())
    must_fail("looking at processes" + when, lambda: open(f"/proc/{platform_pid}/cmdline").read())
    for place in (sys.argv[2], "/tmp", "/dev/shm", os.path.dirname(secret)):
        must_fail("writing" + when, lambda: open(place + "/x", "w"))
files("")
must_fail("changing files", lambda: os.chmod(secret, 0o600))
must_fail("the network", lambda: socket.create_connection(("127.0.0.1", port), 1))
must_fail("signalling processes", lambda: os.kill(platform_pid, 0))
must_fail("starting programs", lambda: os.execv("/usr/bin/true", ["true"]))
if ctypes.CDLL(None).unshare(0x10000000) == 0: bad.append("making namespaces is possible")
open(sys.argv[2] + "/port").read()
box.close_files()
files(" at the end")
must_fail("reading its own folder at the end", lambda: open(sys.argv[2] + "/port"))
must_fail("looking up files at the end", lambda: os.stat("/"))
print("PROBE " + ("; ".join(dict.fromkeys(bad)) or "ok"))
"""


def check():
    """Raise SandboxError unless isolation really works right now on this computer."""
    if platform.system() != "Linux" or platform.machine() != "x86_64":
        raise SandboxError("isolation is only supported on 64-bit x86 Linux")
    if not shutil.which("systemd-run"):
        raise SandboxError("systemd-run is missing; isolation needs a Linux with systemd")
    with tempfile.TemporaryDirectory(prefix="sumo_probe_") as tmp, socket.create_server(("127.0.0.1", 0)) as server:
        probe, entry = Path(tmp) / "probe.py", Path(tmp) / "entry"
        probe.write_text(PROBE)
        (Path(tmp) / "secret").write_text("secret")
        entry.mkdir()
        (entry / "port").write_text(str(server.getsockname()[1]))
        limits = []
        second = threading.Thread(target=lambda: limits.append(_limits_work()))
        second.start()
        proc = launch(entry, probe, stdin=subprocess.DEVNULL, stdout=subprocess.PIPE, stderr=subprocess.STDOUT)
        try:
            out = proc.communicate(timeout=30)[0].decode(errors="replace").strip()
        except subprocess.TimeoutExpired:
            proc.kill()
            proc.wait()
            raise SandboxError("the isolation test did not finish") from None
        second.join()
    if out != "PROBE ok" or proc.returncode:
        hint = " (Linux 5.13 or newer is needed)" if "444" in out else ""
        raise SandboxError(f"the isolation test failed{hint}: {out[-400:] or 'no output'}")
    if limits != [""]:
        raise SandboxError(*limits or ["the limits could not be tested"])


@lru_cache(maxsize=1)
def _limits_work():
    """systemd ignores limits it cannot enforce, so look at the real values once."""
    show = ("p=/sys/fs/cgroup$(cut -d: -f3 /proc/self/cgroup); "
            "cat $p/memory.max $p/memory.swap.max $p/pids.max $p/cpu.max")
    out = subprocess.run([*scope(), "sh", "-c", show], capture_output=True, text=True, timeout=30, env=_environment())
    want = [str(LIMITS["memory_mb"] << 20), "0", str(LIMITS["processes"]), f"{LIMITS['cpu_percent']}000 100000"]
    if out.stdout.split("\n")[:4] != want:
        return f"memory, process or processor limits are not enforced: {out.stdout} {out.stderr}"
    return ""
