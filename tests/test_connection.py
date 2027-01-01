"""Every program drives its own robot and no other."""
import multiprocessing as mp
import os
import subprocess
import sys
import textwrap
import time

import numpy as np
import pytest

from helpers import EXAMPLES, make, node, quiet
from engine import match, ros
from sumo import sim
from sumo.robot import HOLD
from sumo.sensors import Sensors

STARTER = EXAMPLES / "starter"
# Sends back what only its own robot's sensors can tell (the heading starts at random), and a mark of its own.
ECHO = "c.motor_cmd[0].tau = m.imu_state.rpy[2].item() / 10\nc.motor_cmd[3].tau = {mark}"


@pytest.fixture(autouse=True)
def short(monkeypatch):
    monkeypatch.setattr(sim, "MAX_STEPS", 60)
    monkeypatch.setattr(match, "START_LIMIT", 8.0)
    monkeypatch.setattr(match, "HALF_LIMIT", 2.0)


def echo(folder, mark):
    return make(folder, node(ECHO.format(mark=mark)), name=f"Mark {mark}")


def assert_nothing_crossed(replay, marks):
    """Every command of every round came from the right program, which had read the right robot."""
    for r, actions in zip(replay.meta["rounds"], replay.actions):
        assert not r["forfeit"] and r["misses"] == [0, 0]
        arena, senses = sim.Arena(), []
        arena.reset(r["seed"], r["start_index"])
        for side in (0, 1):
            senses.append(Sensors(arena, ros.TOPICS["/lowstate"]))
            senses[side].reset(r["seed"], side)
        for commands in actions:
            headings = [s.read()["imu_rpy"][2] for s in senses]
            for k in (0, 1):
                side = r["sides"][k]
                assert commands[side, 0, 2] == pytest.approx(headings[side] / 10, abs=1e-6)
                assert commands[side, 3, 2] == pytest.approx(marks[k])
            arena.step(list(commands))
    assert len({tuple(r["sides"]) for r in replay.meta["rounds"]}) == 2          # the sides were swapped


def background(code, **env):
    """Another ROS 2 program on this computer that has nothing to do with the match."""
    return subprocess.Popen([sys.executable, "-c", textwrap.dedent(code)], env=dict(os.environ, **env))


SHOUT = """
    import time, rclpy
    from unitree_go.msg import LowCmd
    time.sleep({wait})
    rclpy.init(domain_id={domain})
    node = rclpy.create_node("shouting")
    p = node.create_publisher(LowCmd, "/lowcmd", 10)
    m = LowCmd()
    m.motor_cmd[3].mode, m.motor_cmd[3].tau = 1, 9.0
    while True:
        p.publish(m)
        time.sleep(0.002)
"""


def wait_for(domain):
    for _ in range(200):
        if ros.strangers(domain, [os.getpid()]):
            return
        time.sleep(0.05)
    raise AssertionError("the other program did not start")


@pytest.mark.parametrize("marks", [(1.5, -2.5), (-2.5, 1.5)], ids=["one order", "other order"])
def test_commands_never_cross(tmp_path, marks):
    entries = [echo(tmp_path / f"e{k}", m) for k, m in enumerate(marks)]
    assert_nothing_crossed(match.play_match(entries, 5, tmp_path / "log", say=quiet), marks)


def test_identical_entries(tmp_path):
    same = echo(tmp_path / "e", 0.5)
    replay = match.play_match([same, same], 6, tmp_path / "log", say=quiet)
    assert_nothing_crossed(replay, (0.5, 0.5))
    assert [e["name"] for e in replay.meta["entries"]] == ["Mark 0.5 (A)", "Mark 0.5 (B)"]


def _one_match(folder, marks, domains):
    sim.MAX_STEPS, ros.DOMAINS = 60, domains
    entries = [echo(folder / f"e{k}", m) for k, m in enumerate(marks)]
    match.play_match(entries, 7, folder / "log", say=quiet).save(folder / "m.sumo")


def test_two_matches_at_once_while_other_ros_programs_run(tmp_path):
    """Others shout motor commands in the usual ROS domain 0 and in the first domain that matches use."""
    others = [background(SHOUT.format(domain=d, wait=0)) for d in (0, ros.DOMAINS[0])]
    try:
        wait_for(ros.DOMAINS[0])
        context = mp.get_context("spawn")
        all_marks = {tmp_path / "x": (1.0, 2.0), tmp_path / "y": (3.0, 4.0)}
        jobs = []
        for folder, marks in all_marks.items():
            folder.mkdir()
            jobs.append(context.Process(target=_one_match, args=(folder, marks, ros.DOMAINS)))
            jobs[-1].start()
        for job in jobs:
            job.join(90)
            assert job.exitcode == 0
        for folder, marks in all_marks.items():
            assert_nothing_crossed(match.Replay.load(folder / "m.sumo"), marks)
    finally:
        for p in others:
            p.kill(), p.wait()


def test_a_domain_with_a_stranger_is_skipped_and_named():
    free = ros.Domains()
    first = free.pair[1]
    free.close()
    other = background(SHOUT.format(domain=first, wait=0))
    try:
        wait_for(first)
        domains = ros.Domains()
        assert first not in domains.pair
        assert any(f"ROS domain {first}" in x and str(other.pid) in x for x in domains.skipped)
        domains.close()
    finally:
        other.kill(), other.wait()


def test_a_stranger_who_joins_during_the_match_stops_it(tmp_path, monkeypatch):
    monkeypatch.setattr(sim, "MAX_STEPS", 6000)
    others = []

    def before():
        domain = next(iter(ros.domains_of([os.getpid()])))
        others.append(background(SHOUT.format(domain=domain, wait=0)))
    try:
        with pytest.raises(match.Disturbed, match="another program joined"):
            match.play_match([STARTER, STARTER], 1, tmp_path, say=quiet, before=before)
    finally:
        for p in others:
            p.kill(), p.wait()


OWN_DOMAIN = "import os\nos.environ['ROS_DOMAIN_ID'] = {domain}\n" + node()
FIRST = "import os\nd = str(int(os.environ['ROS_DOMAIN_ID']) {change})\n"
STATE = 'node.create_subscription(LowState, "/lowstate", on_state, 10)'
SENDER = 'publisher = node.create_publisher(LowCmd, "/lowcmd", 10)'
WRONG = {
    "its own domain": (OWN_DOMAIN.format(domain="'5'"), "chose ROS domain 5 by itself"),
    "the other robot's domain": (FIRST.format(change="^ 1") + OWN_DOMAIN.format(domain="d"), "by itself, so it cannot reach its robot"),
    "two publishers": (node(extra='second = node.create_publisher(LowCmd, "/lowcmd", 10)'), "2 publishers for /lowcmd"),
    "no /lowstate": (node().replace(STATE, ""), "does not subscribe to /lowstate"),
    "no /lowcmd": (node().replace(SENDER, ""), "does not publish /lowcmd"),
    "another message": (node().replace(SENDER, 'publisher = node.create_publisher(Imu, "/lowcmd", 10)'), "Use unitree_go/msg/LowCmd"),
    "another quality": (node().replace(SENDER, 'from rclpy.qos import qos_profile_sensor_data\n'
                                       'publisher = node.create_publisher(LowCmd, "/lowcmd", qos_profile_sensor_data)'), "default quality of service"),
    "never answers": (node().replace("    publisher.publish(c)", ""), "sent no valid /lowcmd back"),
    "not a number": (node("c.motor_cmd[3].q = float('nan')"), "sent no valid /lowcmd back"),
    "a NumPy number": ("import numpy as np\n" + node("c.motor_cmd[3].q = np.float32(1)"), "must be of type 'float'"),
    "a mistake": ("raise RuntimeError('my mistake')", "my mistake"),
    "ends at once": ("import sys; sys.exit()", "without printing"),
    "never connects": ("import time\ntime.sleep(60)", "does not publish /lowcmd"),
}


@pytest.mark.parametrize("position", [0, 1], ids=["as robot 1", "as robot 2"])
@pytest.mark.parametrize("case", WRONG)
def test_a_match_does_not_start_and_says_who_and_why(tmp_path, case, position):
    code, words = WRONG[case]
    entries = [STARTER, STARTER]
    entries[position] = make(tmp_path / "bad", code, name="Bad one")
    lines = []
    with pytest.raises(match.NotConnected, match="NOT connected") as e:
        match.play_match(entries, 0, tmp_path / "log", say=quiet, connected=lambda k, line, ok: lines.append((k, line, ok)))
    reason = dict(e.value.reasons)[position]
    assert reason.startswith(f"Robot {position + 1} (") and "Bad one by Player A: NOT connected" in reason and words in reason
    assert [k for k, _, _ in lines] == [0, 1] and not lines[position][2]
    if case != "the other robot's domain":
        assert lines[1 - position][2] and lines[1 - position][1].endswith("Starter by Example: connected")


def test_nothing_is_left_running_even_if_it_detaches_itself(tmp_path):
    hide = ("import subprocess, sys\n"
            "subprocess.Popen([sys.executable, '-c', 'import time; time.sleep(300)  # hidden helper'], start_new_session=True)\n")
    match.inspect(make(tmp_path / "e", hide + node()))
    time.sleep(0.2)
    left = subprocess.run(["pgrep", "-af", "hidden helper"], capture_output=True, text=True).stdout
    assert "time.sleep(300)" not in left


def test_held_command_before_the_first_one():
    assert np.all(HOLD[:, 3] == 60) and np.all(HOLD[:, 4] == 5)
