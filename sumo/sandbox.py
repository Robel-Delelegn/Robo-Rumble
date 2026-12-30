"""Isolation for controllers: bubblewrap (what they can see) + systemd (how much they can use).

Inside there is no network, no process list, no home folder and no other entry. Visible, read-only:
Python, system libraries, numpy, ONNX Runtime, the kit and the controller's own files. Only /tmp is writable.
Needs no admin rights. If it cannot be set up, nothing runs: there is no unisolated fallback.
"""
import os
import platform
import shutil
import struct
import subprocess
import sys
import tempfile
from functools import lru_cache
from pathlib import Path

import numpy

HERE = Path(__file__).resolve().parent
LIMITS = dict(memory_mb=1024, processes=32, cpu_percent=100, tmp_mb=16, lifetime_s=1200)
PACKAGES = ("numpy", "numpy.libs", "onnxruntime", "onnx", "google", "ml_dtypes", "typing_extensions.py")
LIBS = "/usr/lib/x86_64-linux-gnu"
PYTHON = f"/usr/bin/python3.{sys.version_info.minor}"
STDLIB = f"/usr/lib/python3.{sys.version_info.minor}"

# Refused system calls (x86-64). The namespaces already block most of what these reach;
# this keeps rarely used and historically buggy parts of the kernel out of reach as well.
DENIED = dict(
    socket=41, ptrace=101, syslog=103, pivot_root=155, chroot=161, acct=163, mount=165, umount2=166,
    swapon=167, swapoff=168, reboot=169, init_module=175, delete_module=176, quotactl=179,
    add_key=248, request_key=249, keyctl=250, unshare=272, vmsplice=278, perf_event_open=298,
    name_to_handle_at=303, open_by_handle_at=304, setns=308, process_vm_readv=310,
    process_vm_writev=311, kcmp=312, finit_module=313, kexec_load=246, kexec_file_load=320, bpf=321,
    userfaultfd=323, io_uring_setup=425, io_uring_enter=426, io_uring_register=427, open_tree=428,
    move_mount=429, fsopen=430, fsconfig=431, fsmount=432, fspick=433, pidfd_getfd=438,
    mount_setattr=442)


class SandboxError(Exception):
    """Isolation is not available, so uploaded code must not run."""


def _seccomp():
    """A classic BPF program: wrong architecture -> kill, denied call -> EPERM, else allow."""
    def op(code, k, yes=0, no=0):
        return struct.pack("<HBBI", code, yes, no, k)
    load, jeq, jge, ret = 0x20, 0x15, 0x35, 0x06
    calls = sorted(DENIED.values())
    prog = [op(load, 4), op(jeq, 0xC000003E, 1, 0), op(ret, 0x80000000),
            op(load, 0), op(jge, 0x40000000, 0, 1), op(ret, 0x80000000)]
    for i, nr in enumerate(calls):
        prog.append(op(jeq, nr, len(calls) - i, 0))
    return b"".join(prog + [op(ret, 0x7FFF0000), op(ret, 0x00050000 | 1)])


def command(entry_folder, seccomp_fd, worker=HERE / "worker.py", limits=True):
    """The full command line that runs a worker on one entry folder, isolated."""
    site = Path(numpy.__file__).resolve().parent.parent
    scope = ["systemd-run", "--user", "--scope", "--quiet", "--collect",
             "-p", f"MemoryMax={LIMITS['memory_mb']}M", "-p", "MemorySwapMax=0",
             "-p", f"TasksMax={LIMITS['processes']}", "-p", f"CPUQuota={LIMITS['cpu_percent']}%",
             "-p", "OOMPolicy=kill", "-p", f"RuntimeMaxSec={LIMITS['lifetime_s']}", "--"]
    box = ["bwrap", "--unshare-all", "--unshare-user", "--disable-userns", "--die-with-parent",
           "--new-session", "--cap-drop", "ALL", "--hostname", "sumo", "--clearenv"]
    for key, value in dict(PATH="/usr/bin", HOME="/tmp", LANG="C.UTF-8", OMP_NUM_THREADS="1",
                           OPENBLAS_NUM_THREADS="1").items():
        box += ["--setenv", key, value]
    box += ["--ro-bind", PYTHON, PYTHON, "--ro-bind", STDLIB, STDLIB, "--ro-bind", LIBS, LIBS,
            "--symlink", "usr/lib", "/lib", "--ro-bind", "/usr/lib64", "/usr/lib64",
            "--symlink", "usr/lib64", "/lib64"]
    for package in PACKAGES:
        if (site / package).exists():
            box += ["--ro-bind", str(site / package), f"/packages/{package}"]
    # ONNX Runtime wants to know the processor type and core list; nothing else of /proc or /sys.
    for info in ("/proc/cpuinfo", "/sys/devices/system/cpu/possible", "/sys/devices/system/cpu/present"):
        box += ["--ro-bind", info, info]
    for dev in ("null", "zero", "urandom"):
        box += ["--dev-bind", f"/dev/{dev}", f"/dev/{dev}"]
    box += ["--ro-bind", str(worker), "/platform/worker.py",
            "--ro-bind", str(HERE / "kit.py"), "/platform/kit.py",
            "--ro-bind", str(entry_folder), "/entry",
            "--size", str(LIMITS["tmp_mb"] << 20), "--tmpfs", "/tmp", "--remount-ro", "/",
            "--chdir", "/entry", "--seccomp", str(seccomp_fd), "--",
            PYTHON, "-I", "-S", "-u", "-B", "/platform/worker.py", "/platform/kit.py", "/entry", "/packages"]
    return (scope if limits else []) + box


def launch(entry_folder, worker=HERE / "worker.py", **popen):
    """Start an isolated worker. The caller owns the process and its pipes."""
    read, write = os.pipe()
    os.write(write, _seccomp())
    os.close(write)
    keep = {k: os.environ[k] for k in ("XDG_RUNTIME_DIR", "DBUS_SESSION_BUS_ADDRESS") if k in os.environ}
    keep.setdefault("XDG_RUNTIME_DIR", f"/run/user/{os.getuid()}")
    try:
        return subprocess.Popen(command(entry_folder, read, worker), pass_fds=(read,), cwd="/",
                                env={"PATH": "/usr/bin:/bin", **keep}, start_new_session=True, **popen)
    finally:
        os.close(read)


PROBE = r"""
import os, socket, sys, ctypes
sys.path.append(sys.argv[3])
import numpy
bad = []
allowed = {"usr", "lib", "lib64", "packages", "platform", "entry", "tmp", "dev", "proc", "sys"}
if set(os.listdir("/")) - allowed: bad.append("unexpected files are visible")
if os.listdir("/proc") != ["cpuinfo"]: bad.append("processes are visible")
try:
    socket.socket(); bad.append("sockets are possible")
except OSError: pass
for place in ("/", "/entry", "/usr/lib", "/platform", "/packages/numpy", "/dev"):
    try:
        open(os.path.join(place, "x"), "w"); bad.append(place + " is writable")
    except OSError: pass
if ctypes.CDLL(None).unshare(0x10000000) == 0: bad.append("new namespaces are possible")
open("/tmp/x", "w").write("x")
print("PROBE " + ("; ".join(bad) or "ok"))
"""


def check():
    """Raise SandboxError unless isolation really works right now on this computer."""
    if platform.system() != "Linux" or platform.machine() != "x86_64":
        raise SandboxError("isolation is only supported on 64-bit x86 Linux")
    if not shutil.which("bwrap"):
        raise SandboxError("bubblewrap is missing. Install it with: sudo apt install bubblewrap")
    if not shutil.which("systemd-run"):
        raise SandboxError("systemd-run is missing")
    with tempfile.TemporaryDirectory(prefix="sumo_probe_") as tmp:
        probe = Path(tmp) / "probe.py"
        probe.write_text(PROBE)
        (Path(tmp) / "entry").mkdir()
        proc = launch(Path(tmp) / "entry", probe, stdin=subprocess.DEVNULL,
                      stdout=subprocess.PIPE, stderr=subprocess.STDOUT)
        try:
            out = proc.communicate(timeout=30)[0].decode(errors="replace").strip()
        except subprocess.TimeoutExpired:
            proc.kill()
            proc.wait()
            raise SandboxError("the isolation test did not finish") from None
        cgroup = _limits_work()
    if not out.endswith("PROBE ok") or proc.returncode:
        raise SandboxError(f"the isolation test failed: {out[-400:] or 'no output'}")
    if cgroup:
        raise SandboxError(cgroup)


@lru_cache(maxsize=1)
def _limits_work():
    """systemd ignores limits it cannot enforce, so look at the real values once."""
    show = ("p=/sys/fs/cgroup$(cut -d: -f3 /proc/self/cgroup); "
            "cat $p/memory.max $p/memory.swap.max $p/pids.max $p/cpu.max")
    scope = command("/", 0)[:command("/", 0).index("--") + 1]
    out = subprocess.run([*scope, "sh", "-c", show], capture_output=True, text=True, timeout=30)
    want = [str(LIMITS["memory_mb"] << 20), "0", str(LIMITS["processes"]), f"{LIMITS['cpu_percent']}000 100000"]
    if out.stdout.split("\n")[:4] != want:
        return f"memory, process or CPU limits are not enforced: {out.stdout} {out.stderr}"
    return ""
