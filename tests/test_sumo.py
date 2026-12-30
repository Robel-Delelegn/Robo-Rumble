import copy
import json
import math
import stat
import zipfile

import numpy as np
import pytest

from sumo import kit, match, sim
from sumo.entry import EntryError, load_entry
from sumo.env import SumoEnv
from sumo.robot import JOINT_HIGH, JOINT_LOW, OBS_LAYOUT, OBS_SIZE, ROBOT, STAND

ENTRIES = sim.ROOT / "entries"
GOOD = "import sumokit\nclass Controller:\n def reset(self, info): self.g = sumokit.Trot()\n def act(self, obs): return self.g.step(obs, 0.8)\n"


def make(folder, code=GOOD, manifest='{"name": "T", "author": "me"}'):
    folder.mkdir()
    (folder / "controller.py").write_text(code)
    (folder / "manifest.json").write_text(manifest)
    return folder


def quiet(*_):
    pass


# --- physics and rules

def test_start_is_the_same_for_both_sides():
    arena = sim.Arena()
    for start in range(len(sim.STARTS)):
        arena.reset(start + 10, start)
        a, b = arena.observe(0), arena.observe(1)
        assert np.allclose(a, b, atol=1e-9)
        o = kit.unpack(a)
        assert o["pos"][0] < 0 and abs(abs(o["opp_yaw"]) - math.pi) < 1e-6 and o["opp_up"] > 0.99


def test_the_kit_fits_the_robot():
    assert [(n, k) for n, k, _ in OBS_LAYOUT] == kit.OBS_LAYOUT
    assert np.allclose(kit.JOINT_LOW, JOINT_LOW) and np.allclose(kit.JOINT_HIGH, JOINT_HIGH)
    assert np.array_equal(kit.STAND, STAND) and kit.DT == pytest.approx(sim.CONTROL_DT)


def test_ring_shrinks_to_nothing():
    r = sim.RULES
    assert sim.ring_radius(0) == sim.ring_radius(r["shrink_start"]) == r["ring_radius"]
    assert 0 < sim.ring_radius(35) < r["ring_radius"] and sim.ring_radius(r["shrink_end"]) == 0


@pytest.mark.parametrize("side", [0, 1])
def test_leaving_the_ring_loses(side):
    arena = sim.Arena()
    arena.reset(0)
    arena.data.qpos[arena.q[side]] = 1.6 * (-1 if side == 0 else 1)
    assert arena.step([kit.STAND] * 2) == ([side], "out of ring")


@pytest.mark.parametrize("side", [0, 1])
def test_lying_on_the_back_loses_after_three_seconds(side):
    arena = sim.Arena()
    arena.reset(0)
    q = arena.q[side]
    arena.data.qpos[q + 3:q + 7] = 0, 1, 0, 0
    while arena.step([kit.STAND] * 2) is None:
        pass
    assert arena.result == ([side], "knocked over")
    assert arena.time == pytest.approx(3.0)


def test_leg_ik_matches_the_simulated_robot():
    arena = sim.Arena()
    m, d = arena.model, arena.data
    for i, leg in enumerate(["FL", "FR", "RL", "RR"]):
        want = np.array([0.05, kit.SIDE[i] * 0.12, -0.25])
        arena.reset(0)
        d.qpos[arena.q[0]:arena.q[0] + 7] = 0, 0, 1, 1, 0, 0, 0
        d.qpos[arena.q[0] + 7 + 3 * i:arena.q[0] + 10 + 3 * i] = kit.leg_ik(*want, kit.SIDE[i])
        import mujoco
        mujoco.mj_forward(m, d)
        foot = d.geom(f"r0_{leg}").xpos - d.body(f"r0_{leg}_hip").xpos
        assert np.allclose(foot, want, atol=0.004)


def test_bad_actions_are_rejected_and_wild_ones_clamped():
    assert sim.clean_action([0] * 11) is None
    assert sim.clean_action([float("nan")] * 12) is None
    assert np.array_equal(sim.clean_action([99] * 12), kit.JOINT_HIGH)


def test_torque_limits_hold():
    arena = sim.Arena()
    arena.reset(0)
    limit, top = np.tile(ROBOT.torque_nm, 2), np.tile(ROBOT.speed_rad_s, 2)
    seen = []

    def check(a):
        force, speed = a.data.actuator_force[a.all_u], a.data.qvel[a.all_v]
        assert (np.abs(force) <= limit + 1e-9).all()
        seen.append(np.abs(speed) / top)
    for i in range(50):
        arena.step([JOINT_HIGH if i // 5 % 2 else JOINT_LOW] * 2, check)
        if arena.result:
            break
    assert np.max(seen) > 0.5      # it really was fast


def test_a_motor_cannot_push_beyond_its_top_speed():
    arena = sim.Arena()
    arena.reset(0)
    arena.data.qvel[arena.all_v] = arena.top_speed
    forces = []
    for s in range(2):
        arena.data.ctrl[arena.u[s]] = JOINT_HIGH
    arena.advance(lambda a: forces.append(a.data.actuator_force[a.all_u].copy()))
    assert (forces[0] <= 1e-9).all()


# --- entries

def test_folder_and_zip_have_the_same_hash(tmp_path):
    src = make(tmp_path / "e")
    for prefix in ("", "e/"):
        z = tmp_path / f"z{len(prefix)}.zip"
        with zipfile.ZipFile(z, "w") as f:
            for p in src.iterdir():
                f.write(p, prefix + p.name)
        assert load_entry(z, tmp_path / f"o{len(prefix)}").sha256 == load_entry(src, tmp_path / f"f{len(prefix)}").sha256


@pytest.mark.parametrize("name", ["../evil.py", "/evil.py", "a/../../evil.py", "..\\evil.py", "C:evil.py"])
def test_zip_paths_cannot_escape(tmp_path, name):
    z = tmp_path / "z.zip"
    with zipfile.ZipFile(z, "w") as f:
        f.writestr("manifest.json", '{"name": "x"}')
        f.writestr("controller.py", GOOD)
        info = zipfile.ZipInfo("x")
        info.filename = name
        f.writestr(info, "x")
    with pytest.raises(EntryError, match="unsafe"):
        load_entry(z, tmp_path / "out")
    assert not (tmp_path / "out").exists() and not (tmp_path / "evil.py").exists()


def test_zip_links_and_bombs_are_refused(tmp_path, monkeypatch):
    z = tmp_path / "link.zip"
    with zipfile.ZipFile(z, "w") as f:
        info = zipfile.ZipInfo("controller.py")
        info.external_attr = (stat.S_IFLNK | 0o777) << 16
        f.writestr(info, "/etc/passwd")
    with pytest.raises(EntryError, match="links"):
        load_entry(z, tmp_path / "a")
    monkeypatch.setattr("sumo.entry.MAX_BYTES", 10_000)
    z = tmp_path / "bomb.zip"
    with zipfile.ZipFile(z, "w", zipfile.ZIP_DEFLATED) as f:
        f.writestr("controller.py", "0" * 1_000_000)
    with pytest.raises(EntryError, match="larger"):
        load_entry(z, tmp_path / "b")


@pytest.mark.parametrize("manifest", ["{", "[]", "{}", '{"name": ""}', '{"name": 3}', '{"name": "a\\nb"}'])
def test_bad_manifests(tmp_path, manifest):
    with pytest.raises(EntryError):
        load_entry(make(tmp_path / "e", manifest=manifest), tmp_path / "out")


# --- matches

def test_match_replays_exactly_and_tampering_is_caught(tmp_path):
    replay = match.play_match([ENTRIES / "shovel", ENTRIES / "bulldozer"], 3, tmp_path, say=quiet)
    replay.save(tmp_path / "m.sumo")
    loaded = match.Replay.load(tmp_path / "m.sumo")
    assert loaded.meta == json.loads(json.dumps(replay.meta))
    assert match.verify(loaded) == ([], [])
    rounds = loaded.meta["rounds"]
    assert len(rounds) >= 5 and [r["start_index"] for r in rounds[:5]] == [0, 1, 2, 3, 4]
    assert [r["sides"] for r in rounds[:3]] == [[0, 1], [1, 0], [0, 1]]

    changed = copy.deepcopy(loaded)
    changed.actions[0][5, 0, 1] += 0.01
    assert match.verify(changed)[0]
    changed = copy.deepcopy(loaded)
    changed.meta["rounds"][0]["winner"] = 1 - loaded.meta["rounds"][0]["winner"]
    assert any("different result" in p for p in match.verify(changed)[0])


@pytest.mark.parametrize("code, word", [
    ("raise RuntimeError('no')", "stopped"),
    (GOOD.replace("return self.g", "raise ValueError() #"), "stopped"),
    (GOOD.replace("return self.g.step(obs, 0.8)", "return [float('nan')] * 12"), "missed or invalid"),
])
def test_broken_controller_forfeits(tmp_path, code, word):
    bad = make(tmp_path / "bad", code)
    replay = match.play_match([bad, make(tmp_path / "ok")], 0, tmp_path / "logs", say=quiet)
    assert replay.meta["score"] == [0, 5] and replay.meta["winner"] == 1
    r = replay.meta["rounds"][0]
    assert r["reason"] == "forfeit" and word in r["private_errors"][0] and r["private_errors"][1] is None
    assert match.verify(replay)[0] == []


def test_hanging_controller_forfeits(tmp_path):
    hang = GOOD.replace("return self.g.step(obs, 0.8)", "\n  while True: pass")
    replay = match.play_match([make(tmp_path / "ok"), make(tmp_path / "bad", hang)], 0, tmp_path / "logs", say=quiet)
    assert replay.meta["winner"] == 0 and replay.meta["rounds"][0]["misses"][1] == match.MAX_MISSES - 1


def test_one_slow_step_holds_the_last_action(tmp_path):
    slow = ("import time, sumokit\nclass Controller:\n def reset(self, info): self.n = 0\n def act(self, obs):\n"
            "  self.n += 1\n  if self.n == 11: time.sleep(0.15)\n  print('hello', self.n)\n"
            "  return sumokit.STAND + 0.001 * self.n\n")
    replay = match.play_match([make(tmp_path / "s", slow), ENTRIES / "shovel"], 0, tmp_path / "logs", say=quiet)
    missed = replay.meta["rounds"][0]["missed_steps"][0]
    assert 10 in missed
    a = replay.actions[0][:, 0]
    assert np.array_equal(a[10], a[9]) and not np.array_equal(a[9], a[8])
    assert match.verify(replay)[0] == []
    assert "hello 1" in (tmp_path / "logs" / "log_A.txt").read_text()


@pytest.mark.parametrize("scores, more", [
    ([0, 0, 0], True), ([0, 0, 0, 0, 0], False), ([0, 1, 0, 1, None], True), ([0, 1, 0, 1, None, 1], False),
    ([0, 0, 0, 1, 1], False), ([None] * 7, True), ([None] * 8, False)])
def test_all_five_rounds_then_sudden_death(scores, more):
    assert match._undecided([dict(winner=w) for w in scores]) == more


def test_the_draft_standard_is_up_to_date():
    from sumo import standard
    name, frozen = standard.latest()
    assert standard.require()["name"] == name
    assert (standard.FOLDER / f"{name}.md").read_text() == standard.markdown(name, frozen)


def test_changed_code_stops_official_matches(monkeypatch):
    from sumo import standard
    changed = json.loads(json.dumps(standard.current()))
    changed["environment"]["ring_radius_m"] = 9
    monkeypatch.setattr(standard, "current", lambda: changed)
    with pytest.raises(standard.StandardError, match="ring_radius_m"):
        standard.require()
    assert standard.stamp()["official"] is False


# --- training

def test_training_environment():
    from gymnasium.utils.env_checker import check_env
    env = SumoEnv(ENTRIES / "bulldozer")
    check_env(env, skip_render_check=True)
    env.reset(seed=1)
    done = False
    while not done:
        obs, reward, done, _, info = env.step(np.zeros(12))
        assert np.isfinite(reward) and obs.shape == (OBS_SIZE,)
    assert "won" in info
