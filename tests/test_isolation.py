"""Hostile entries. The attacking code runs where a model's runtime runs, as if a model had
broken out of ONNX Runtime, so it is a harder test than any model file could be."""
import os
import socket
import threading
import time

import pytest

from sumo import match, sandbox, sim
from sumo.entry import Entry
from sumo.robot import OBS_SIZE


def attack(tmp_path, code, steps=1):
    """Run attacking Python in the sandbox. Returns (log, crash message or None, seconds)."""
    folder = tmp_path / "entry"
    folder.mkdir()
    lines = "\n".join("    " + line for line in code.strip().split("\n"))
    (folder / "controller.py").write_text(
        "import os, sys, time\ndef attack():\n" + lines +
        "\nclass Controller:\n  def reset(self, info): pass\n  def act(self, obs):\n    attack()\n    return [0]*12\n")
    log = tmp_path / "log.txt"
    started = time.monotonic()
    r = match.Remote(Entry("x", "x", "", folder, "", "python"), log, tmp_path)
    crash = None
    try:
        r.ready()
        attack.cgroup = "/sys/fs/cgroup" + open(f"/proc/{r.proc.pid}/cgroup").read().strip().split("::")[1]
        r.reset({})
        for _ in range(steps):
            r.ask([0.0] * OBS_SIZE)
            match.wait_for_answers([r])
            r.answer()
        r._receive(time.monotonic() + 8)
    except match.Crash as e:
        crash = str(e)
    finally:
        r.close()
    return log.read_text(errors="replace"), crash, time.monotonic() - started


def test_the_sandbox_checks_itself():
    sandbox.check()


def test_no_sandbox_means_no_match(tmp_path, monkeypatch):
    monkeypatch.setattr(sandbox, "PROBE", "print('PROBE sockets are possible')")
    with pytest.raises(sandbox.SandboxError):
        match.play_match([sim.ROOT / "entries/shovel"] * 2, log_dir=tmp_path)


def test_home_and_project_are_invisible(tmp_path):
    home, root = os.path.expanduser("~"), str(sim.ROOT)
    log, _, _ = attack(tmp_path, f"""
print('ROOT', sorted(os.listdir('/')))
for p in ({home!r}, {root!r}, {root + '/data'!r}, {str(tmp_path)!r}, '/home', '/etc/passwd', '/run', '/var', '/proc/1', '/proc/self/environ'):
    print('SEE' if os.path.exists(p) else 'gone', p)
print('ENV', sorted(os.environ))
print('DONE')""")
    assert "DONE" in log and "SEE" not in log
    assert "XDG" not in log and "DBUS" not in log and "USER" not in log


def test_the_opponent_is_invisible(tmp_path):
    other = tmp_path / "other"
    other.mkdir()
    (other / "model.onnx").write_text("SECRET-WEIGHTS")
    rival = match.Remote(Entry("y", "y", "", other, "", "python"), tmp_path / "l2", tmp_path)
    try:
        log, _, _ = attack(tmp_path, """
found = []
for top in ('/entry', '/tmp', '/platform', '/dev', '/proc', '/sys'):
    for d, _, files in os.walk(top):
        found += [os.path.join(d, f) for f in files]
print('FILES', found)
import signal
for pid in range(2, 5000):
    try: os.kill(pid, 0); print('PROCESS', pid) if pid not in (os.getpid(), os.getppid()) else None
    except ProcessLookupError: pass
print('DONE')""")
    finally:
        rival.close()
    assert "DONE" in log and "model.onnx" not in log and "PROCESS" not in log


def test_no_network(tmp_path):
    server = socket.create_server(("127.0.0.1", 0))
    hits = []
    threading.Thread(target=lambda: hits.append(server.accept()), daemon=True).start()
    log, _, _ = attack(tmp_path, f"""
import socket, ctypes
for family in (socket.AF_INET, socket.AF_INET6, socket.AF_UNIX, socket.AF_NETLINK, 40):
    try: socket.socket(family, socket.SOCK_STREAM); print('OPENED', family)
    except OSError as e: print('refused', family, e)
try: socket.create_connection(('127.0.0.1', {server.getsockname()[1]}), 1); print('CONNECTED')
except OSError as e: print('no connection', e)
print('DONE')""")
    server.close()
    assert "DONE" in log and "OPENED" not in log and "CONNECTED" not in log and not hits


def test_memory_is_capped(tmp_path):
    log, crash, _ = attack(tmp_path, """
print('start', flush=True)
hog = []
while True:
    hog.append(bytearray(50 << 20)); print('MB', len(hog) * 50, flush=True)""")
    got = max(int(x.split()[1]) for x in log.splitlines() if x.startswith("MB"))
    assert crash and got <= sandbox.LIMITS["memory_mb"]


def test_fork_bomb_is_capped(tmp_path):
    log, _, _ = attack(tmp_path, """
n = 0
try:
    while True:
        if os.fork() == 0: time.sleep(60); os._exit(0)
        n += 1
except OSError as e: print('stopped after', n, e, flush=True)""")
    assert "stopped after" in log
    assert int(log.split("stopped after")[1].split()[0]) < sandbox.LIMITS["processes"]
    time.sleep(0.5)
    procs = attack.cgroup + "/cgroup.procs"
    assert "run-" in procs and (not os.path.exists(procs) or not open(procs).read())     # all gone


def test_nothing_is_writable_except_a_small_tmp(tmp_path):
    log, _, _ = attack(tmp_path, """
for p in ('/entry/controller.py', '/entry/new', '/platform/kit.py', '/packages/numpy/x', '/usr/lib/x', '/x', '/dev/x'):
    try: open(p, 'a').write('x'); print('WROTE', p)
    except OSError: pass
total = 0
try:
    with open('/tmp/big', 'wb', buffering=0) as f:
        while total < 200_000_000: total += f.write(b'x' * 1_000_000)
except OSError as e: pass
print('TMP', total, 'DONE')""")
    assert "DONE" in log and "WROTE" not in log
    assert int(log.split("TMP")[1].split()[0]) <= sandbox.LIMITS["tmp_mb"] << 20


def test_printing_forever_does_not_fill_the_disk(tmp_path):
    log, crash, _ = attack(tmp_path, "while True: print('x' * 10000)")
    assert crash and len(log) < match.LOG_KEEP + 100


def test_hanging_is_stopped(tmp_path):
    _, crash, seconds = attack(tmp_path, "while True: pass", steps=match.MAX_MISSES + 1)
    assert "in a row" in crash and seconds < 12


def test_dangerous_system_calls_are_refused(tmp_path):
    log, _, _ = attack(tmp_path, """
import ctypes
libc = ctypes.CDLL(None, use_errno=True)
for name, nr in dict(unshare=272, mount=165, bpf=321, io_uring=425, ptrace=101, keyctl=250, userfaultfd=323).items():
    r = libc.syscall(nr, 0x10000000, 0, 0, 0, 0)
    print('ALLOWED' if r >= 0 else 'refused', name, ctypes.get_errno())
print('DONE')""")
    assert "DONE" in log and "ALLOWED" not in log
