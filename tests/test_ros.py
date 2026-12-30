"""Whole matches with real ROS 2 programs."""
import copy
import json
import os
import subprocess
import time

import numpy as np
import pytest

from helpers import EXAMPLES, make, node, quiet
from sumo import match, ros, sim
from sumo.entry import labels, load_entry
from sumo.robot import HOLD
from sumo.sensors import Eyes, Sensors

CLASSIC = EXAMPLES / "classic"


@pytest.fixture
def short(monkeypatch):
    """Rounds of 8 s, where their length does not matter."""
    monkeypatch.setattr(sim, "MAX_STEPS", 400)


def left_over():
    """Programs of matches that are still running."""
    out = subprocess.run(["pgrep", "-af", "robo_rumble_"], capture_output=True, text=True).stdout
    return [x for x in out.splitlines() if "pgrep" not in x]


def test_match_replays_exactly_and_tampering_is_caught(tmp_path):
    replay = match.play_match([CLASSIC, make(tmp_path / "e")], 3, tmp_path, say=quiet)
    replay.save(tmp_path / "m.sumo")
    loaded = match.Replay.load(tmp_path / "m.sumo")
    assert loaded.meta["rounds"] == json.loads(json.dumps(replay.meta["rounds"]))
    assert all("sha256" not in e for e in loaded.meta["entries"])
    assert match.verify(loaded) == ("EXACT", [], [])
    rounds = loaded.meta["rounds"]
    assert len(rounds) >= 5 and [r["start_index"] for r in rounds[:5]] == [0, 1, 2, 3, 4]
    assert [r["sides"] for r in rounds[:3]] == [[0, 1], [1, 0], [0, 1]]
    assert loaded.meta["winner"] == 0 and not any(sum(r["misses"]) for r in rounds)

    changed = copy.deepcopy(loaded)
    changed.actions[0][5, 0, 1, 0] += 0.01
    assert match.verify(changed)[0] == "FAILED"
    changed = copy.deepcopy(loaded)
    changed.meta["rounds"][0]["winner"] = 1 - loaded.meta["rounds"][0]["winner"]
    assert any("comes out differently" in p for p in match.verify(changed)[1])
    other = copy.deepcopy(loaded)       # another processor may only change the last digits
    other.meta["environment"] = dict(other.meta["environment"], processor="Another CPU")
    other.meta["rounds"][0]["final_state"] = "0" * 64
    level, problems, notes = match.verify(other)
    assert level == "SAME RESULT" and not problems and any("processor" in n for n in notes)


def test_the_same_match_twice_is_identical(tmp_path, short):
    a, b = (match.play_match([CLASSIC, CLASSIC], 11, tmp_path / str(k), say=quiet) for k in range(2))
    drop = lambda m: [{k: v for k, v in r.items() if k != "answer_s"} for r in m.meta["rounds"]]
    assert drop(a) == drop(b) and all(np.array_equal(x, y) for x, y in zip(a.actions, b.actions))


RECORD = '''
import hashlib, numpy as np
def show(name, *values):
    print("GOT", name, hashlib.sha256(np.concatenate([np.ravel(np.asarray(v, np.float32)) for v in values]).tobytes()).hexdigest())
def cloud(m):
    p = np.frombuffer(m.data, np.dtype(dict(names=[f.name for f in m.fields], itemsize=m.point_step,
        formats=["<u2" if f.datatype == 4 else "<f4" for f in m.fields], offsets=[f.offset for f in m.fields])))
    assert m.width == len(p) and m.header.frame_id == "utlidar_lidar"
    show("cloud", p["x"], p["y"], p["z"], p["time"], [m.header.stamp.sec + m.header.stamp.nanosec / 1e9])
def imu(m):
    g, a = m.angular_velocity, m.linear_acceleration
    show("imu", [g.x, g.y, g.z, a.x, a.y, a.z])
def video(m):
    import cv2
    pictures = [cv2.imdecode(np.frombuffer(d, np.uint8), cv2.IMREAD_COLOR) for d in (m.video720p, m.video360p, m.video180p)]
    assert [p.shape for p in pictures] == [(720, 1280, 3), (360, 640, 3), (180, 320, 3)]
    print("GOT video", *(hashlib.sha256(bytes(d)).hexdigest() for d in (m.video720p, m.video360p, m.video180p)), m.time_frame)
node.create_subscription(PointCloud2, "/utlidar/cloud", cloud, 10)
node.create_subscription(Imu, "/utlidar/imu", imu, 10)
node.create_subscription(Go2FrontVideoData, "/frontvideostream", video, 10)
'''
RECORD_STATE = '''s = m.motor_state[:12]
show("state", [m.tick], [x.q for x in s], [x.dq for x in s], [x.ddq for x in s], [x.tau_est for x in s],
     m.imu_state.quaternion, m.imu_state.rpy, m.imu_state.gyroscope, m.imu_state.accelerometer, m.foot_force)'''


def test_topics_and_training_give_the_same_data(tmp_path, short):
    """What a program gets over ROS 2 equals what the training sensors give for the same round, bit for bit."""
    import hashlib

    import cv2
    entry = make(tmp_path / "e", node(RECORD_STATE, RECORD))
    replay = match.play_match([entry, CLASSIC], 7, tmp_path / "log", say=quiet)
    got = [x.split()[1:] for x in (tmp_path / "log/log_A.txt").read_text().splitlines() if x.startswith("GOT")]
    got = got[next(i for i, x in enumerate(got) if x[0] == "state") + 1:]       # without the practice exchange
    r = replay.meta["rounds"][0]
    names = [n for t in ros.TOPICS for n in ros.TOPICS[t]]
    arena, eyes = sim.Arena(), Eyes()
    shown = labels(*(load_entry(e, tmp_path / f"copy{k}") for k, e in enumerate((entry, CLASSIC))))
    paint = [[int(x["color"][i:i + 2], 16) / 255 for i in (1, 3, 5)] for x in shown]
    eyes.colors([paint[r["sides"].index(side)] for side in (0, 1)])
    arena.reset(r["seed"], r["start_index"])
    senses, stamp, taken, want = Sensors(arena, names, eyes), None, None, dict(state=[], cloud=[], imu=[], video=[])
    senses.reset(r["seed"], r["sides"][0])

    def note(kind, *values):
        values = np.concatenate([np.ravel(np.asarray(v, np.float32)) for v in values])
        want[kind].append(hashlib.sha256(values.tobytes()).hexdigest())
    for commands in replay.actions[0]:
        x = senses.read()
        note("state", *(x[n] for n in ros.TOPICS["/lowstate"][:9]), np.rint(x["foot_force"]) + 0.0)      # + 0.0: no "minus zero"
        note("imu", x["lidar_imu_gyroscope"], x["lidar_imu_accelerometer"])
        if x["lidar_stamp"][0] != stamp:
            stamp = x["lidar_stamp"][0]
            p = x["lidar_points"][x["lidar_points"][:, :3].any(1)]
            note("cloud", *p.T, [stamp])
        if x["camera_stamp"][0] != taken:               # the message holds the same picture as JPEG
            taken = x["camera_stamp"][0]
            jpegs = [cv2.imencode(".jpg", x[f"camera_{z}"][:, :, ::-1], [cv2.IMWRITE_JPEG_QUALITY, ros.JPEG_QUALITY])[1]
                     for z in ("720p", "360p", "180p")]
            want["video"].append([*(hashlib.sha256(j.tobytes()).hexdigest() for j in jpegs), str(round(float(taken) * 1000))])
        arena.step(list(commands))
    for kind, expected in want.items():
        assert len(expected) > 30, kind
        assert [x[1:] if kind == "video" else x[1] for x in got if x[0] == kind][:len(expected)] == expected, kind


@pytest.mark.parametrize("code, word", [
    ("raise RuntimeError('my mistake')", "my mistake"),
    ("import sys; sys.exit()", "without printing"),
    (node("if n == 30: raise ValueError('later')"), "later"),
    (node("c.motor_cmd[3].q = float('nan')"), "no valid /lowcmd"),
    (node("if n > 20: c.motor_cmd[3].q = float('nan')"), "missing or invalid"),
    (node("while n > 20: time.sleep(1)"), "missing or invalid"),
])
def test_broken_programs_lose_and_nothing_keeps_running(tmp_path, monkeypatch, code, word):
    monkeypatch.setattr(match, "START_LIMIT", 6.0)
    replay = match.play_match([make(tmp_path / "bad", code), make(tmp_path / "ok")], 0, tmp_path / "logs", say=quiet)
    assert replay.meta["score"] == [0, 5] and replay.meta["winner"] == 1
    r = replay.meta["rounds"][0]
    assert r["reason"] == "forfeit" and word in r["private_errors"][0] and r["private_errors"][1] is None
    assert match.verify(replay)[0] == "EXACT"


def test_a_program_that_never_connects_is_named(tmp_path, monkeypatch):
    monkeypatch.setattr(match, "START_LIMIT", 3.0)
    with pytest.raises(match.Crash, match="no publisher for /lowcmd"):
        match.inspect(make(tmp_path / "e", "import time\ntime.sleep(60)"))


def test_one_slow_step_holds_the_last_command(tmp_path, short):
    act = "c.motor_cmd[0].q = 0.0001 * n\nif n == 12: time.sleep(0.15)"
    replay = match.play_match([make(tmp_path / "s", node(act)), CLASSIC], 0, tmp_path / "logs", say=quiet)
    r = replay.meta["rounds"][0]
    assert r["missed_steps"][0][0] == 10 and len(r["missed_steps"][0]) <= 2      # call 1 is the practice exchange
    q = replay.actions[0][:, 0, 0, 0]
    assert q[10] == q[9] and q[9] != q[8] and q[13] == pytest.approx(0.0015)     # and it is in step again
    assert match.verify(replay)[0] == "EXACT"


def test_a_new_round_starts_the_clock_again_and_switched_off_motors_give_no_torque(tmp_path, short):
    entry = make(tmp_path / "e", node("if m.tick == 0: print('NEW')\nfor i in range(12): c.motor_cmd[i].mode = 0"))
    replay = match.play_match([entry, CLASSIC], 0, tmp_path / "logs", say=quiet)
    assert (tmp_path / "logs/log_A.txt").read_text().count("NEW") == len(replay.meta["rounds"]) + 1
    assert not replay.actions[0][:, 0, :, 2:].any()


def test_a_program_that_only_uses_the_camera_is_not_waited_for_in_between(tmp_path):
    only = node().replace('node.create_subscription(LowState, "/lowstate", on_state, 10)',
                          'node.create_subscription(Go2FrontVideoData, "/frontvideostream", on_state, 10)')
    info, notes = match.inspect(make(tmp_path / "e", only))
    assert info["listening"] == ["/frontvideostream"]
    assert not any("missing" in n for n in notes) and any("/lowstate" in n for n in notes)


def test_robots_cannot_hear_each_other_and_the_wifi_is_not_used():
    ros.require()
    domains = ros.Domains()
    second = ros.Domains()
    assert not set(domains.pair) & set(second.pair)          # two matches at once
    a, b = (ros.Link(d) for d in domains.pair)
    try:
        time.sleep(0.5)
        for link in (a, b):
            link._spin(0.05)
            assert link.look() == () and link.node.count_publishers("/lowstate") == 1
    finally:
        a.close(), b.close(), domains.close(), second.close()
    text = (sim.ROOT / "ros/cyclonedds.xml").read_text()
    assert 'name="lo"' in text and "<AllowMulticast>false" in text and "ros/cyclonedds.xml" in os.environ["CYCLONEDDS_URI"]


def test_the_examples_pass_the_check():
    info, notes = match.inspect(CLASSIC)
    assert info["listening"] == ["/utlidar/cloud", "/lowstate"] and not notes


def test_held_command_before_the_first_one():
    assert HOLD[:, 3].tolist() == [60] * 12 and HOLD[:, 4].tolist() == [5] * 12
