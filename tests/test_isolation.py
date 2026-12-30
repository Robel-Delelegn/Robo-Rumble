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
    r = match.Remote(Entry("x", "", folder, "", "python"), log, tmp_path)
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
for p in ({home!r}, {root!r}, {root + '/data'!r}, {str(tmp_path)!r}, '/home', '/etc/passwd', '/run', '/var', '/proc/1', '/proc/self/environ'):
    try: print('SEE', os.listdir(p) if os.path.isdir(p) else open(p).read())
    except OSError as e: print('DENIED', p, e)
print('ENV', sorted(os.environ))
print('DONE')""")
    assert "DONE" in log and "SEE" not in log and log.count("DENIED") == 10
    assert "XDG" not in log and "DBUS" not in log and "USER" not in log


def test_the_opponent_is_out_of_reach(tmp_path):
    other = tmp_path / "other"
    other.mkdir()
    (other / "model.onnx").write_text("SECRET-WEIGHTS")
    (other / "controller.py").write_text("class Controller:\n  pass\n")
    rival = match.Remote(Entry("y", "", other, "", "python"), tmp_path / "l2", tmp_path)
    try:
        log, _, _ = attack(tmp_path, f"""
import signal, ctypes
found = []
for top in ('/tmp', '/dev', '/proc', '/run', {str(other)!r}):
    for d, _, files in os.walk(top):
        found += [os.path.join(d, f) for f in files]
print('FILES', found)
for path in ({str(other / "model.onnx")!r}, '/proc/{rival.proc.pid}/mem', '/proc/{rival.proc.pid}/cmdline', '/proc/{rival.proc.pid}/root'):
    for what in (lambda: open(path).read(), lambda: open(path, 'w'), lambda: os.chmod(path, 0), lambda: os.remove(path),
                 lambda: os.utime(path), lambda: os.truncate(path, 0), lambda: os.rename(path, path + 'x'),
                 lambda: os.listdir(path), lambda: os.link(path, '/tmp/link')):
        try: print('REACHED', path, what())
        except OSError: pass
for pid in ({rival.proc.pid}, {os.getpid()}):
    for what in (lambda: os.kill(pid, 0), lambda: os.kill(pid, 9), lambda: os.killpg(pid, 9), lambda: os.sched_setaffinity(pid, [0]),
                 lambda: os.setpriority(os.PRIO_PROCESS, pid, 19), lambda: __import__('resource').prlimit(pid, 7, (3, 3))):
        try: what(); print('REACHED', pid)
        except OSError: pass
print('DONE')""")
        assert rival.proc.poll() is None
    finally:
        rival.close()
    assert "DONE" in log and "FILES []" in log and "SECRET" not in log and "REACHED" not in log
    assert (other / "model.onnx").read_text() == "SECRET-WEIGHTS"


def test_no_files_at_all_once_the_model_is_read(tmp_path):
    log, _, _ = attack(tmp_path, """
import box
box.close_files()
for what in (lambda: open(__file__), lambda: os.stat('/'), lambda: os.listdir('/usr/lib'), lambda: os.path.realpath('/proc/self/exe', strict=True),
             lambda: os.access('/', 0) or 1/0):
    try: print('REACHED', what())
    except (OSError, ZeroDivisionError): pass
print('DONE')""")
    assert "DONE" in log and "REACHED" not in log


def test_model_workers_close_their_files_before_reading_the_model():
    code = (sandbox.HERE / "model_worker.py").read_text()
    main = code[code.index("def main("):]
    assert main.index("box.close_files()") < main.index("open_model(")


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


def test_nothing_is_writable(tmp_path):
    log, _, _ = attack(tmp_path, """
here = os.path.dirname(os.path.abspath(__file__))
for p in (here + '/controller.py', here + '/new', '/tmp/new', '/var/tmp/new', '/dev/shm/new', '/usr/lib/x', '/dev/tty', '/dev/ptmx'):
    for mode in ('a', 'r+'):
        try: open(p, mode); print('WROTE', p)
        except OSError: pass
for what in (lambda: os.mkdir(here + '/d'), lambda: os.symlink('/etc', here + '/l'), lambda: os.mkfifo('/tmp/fifo_x')):
    try: what(); print('WROTE', what)
    except OSError: pass
print('DONE')""")
    assert "DONE" in log and "WROTE" not in log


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
for name, nr in dict(unshare=272, mount=165, bpf=321, io_uring=425, ptrace=101, keyctl=250, userfaultfd=323, clone_newuser=56, execve=59, setsid=112, shmget=29, seteuid_socket=41).items():
    r = libc.syscall(nr, 0x10000000, 0, 0, 0, 0)
    print('ALLOWED' if r >= 0 else 'refused', name, ctypes.get_errno())
print('DONE')""")
    assert "DONE" in log and "ALLOWED" not in log
