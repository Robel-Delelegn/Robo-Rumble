import copy
import json
import math

import numpy as np
import pytest

from engine import match
from sumo import kit, sim
from sumo.env import SumoEnv, VecSumo
from sumo.robot import COMMAND, HOLD, JOINT_HIGH, JOINT_LOW, LARGEST, ROBOT, STAND, clean_command, command


# --- physics and rules

def test_start_is_the_same_for_both_sides():
    arena = sim.Arena()
    for start in range(len(sim.STARTS)):
        arena.reset(start + 10, start)
        a, b = arena.truth(0), arena.truth(1)
        assert np.allclose(a, b, atol=1e-9)
        o = kit.unpack(a)
        assert o["pos"][0] < 0 and abs(abs(o["opp_yaw"]) - math.pi) < 1e-6 and o["opp_up"] > 0.99


def test_the_kit_fits_the_robot():
    assert ROBOT.joints == [f"{l}_{p}_joint" for l in ("FR", "FL", "RR", "RL") for p in ("hip", "thigh", "calf")]
    assert np.allclose(kit.JOINT_LOW[sim.KIT_ORDER], JOINT_LOW) and np.allclose(kit.JOINT_HIGH[sim.KIT_ORDER], JOINT_HIGH)
    assert np.array_equal(kit.STAND, STAND) and kit.DT == pytest.approx(sim.CONTROL_DT)


@pytest.mark.parametrize("near, far, losers", [(0.3, 0.6, [1]), (0.6, 0.3, [0]), (0.5, 0.5, [0, 1]), (0.5, 0.505, [0, 1])])
def test_when_time_runs_out_the_robot_nearer_the_centre_wins(near, far, losers):
    arena = sim.Arena()
    arena.reset(0)
    arena.steps = sim.MAX_STEPS - 1
    arena.data.qpos[arena.q[0]:arena.q[0] + 2] = -near, 0
    arena.data.qpos[arena.q[1]:arena.q[1] + 2] = far, 0
    arena.data.qvel[:] = 0
    assert arena.step([None, None]) == (losers, "time")
    assert arena.time == sim.RULES["round_seconds"] == 120


@pytest.mark.parametrize("side", [0, 1])
def test_leaving_the_ring_loses(side):
    arena = sim.Arena()
    arena.reset(0)
    arena.data.qpos[arena.q[side]] = 1.6 * (-1 if side == 0 else 1)
    assert arena.step([None, None]) == ([side], "out of ring")


@pytest.mark.parametrize("side", [0, 1])
def test_lying_on_the_back_loses_after_three_seconds(side):
    arena = sim.Arena()
    arena.reset(0)
    q = arena.q[side]
    arena.data.qpos[q + 3:q + 7] = 0, 1, 0, 0
    while arena.step([None, None]) is None:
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
        for part, angle in zip(("hip", "thigh", "calf"), kit.leg_ik(*want, kit.SIDE[i])):
            d.joint(f"r0_{leg}_{part}_joint").qpos = angle
        import mujoco
        mujoco.mj_forward(m, d)
        foot = d.geom(f"r0_{leg}").xpos - d.body(f"r0_{leg}_hip").xpos
        assert np.allclose(foot, want, atol=0.004)


def test_commands_are_cleaned():
    assert clean_command(np.zeros((11, 5))) is None and clean_command(np.full((12, 5), np.nan)) is None
    wild = clean_command(np.full((12, 5), 1e30, np.float32))
    assert (wild[:, 0] == LARGEST[0]).all() and (wild[:, 3:] == 0).all()      # beyond the "no target" values
    c = command(STAND, -5, 1e9)
    assert (clean_command(c)[:, 3] == 0).all() and (clean_command(c)[:, 4] == LARGEST[4]).all()
    again = clean_command(clean_command(np.full((12, 5), 1e30, np.float32)))
    assert np.array_equal(again, wild) and HOLD.shape == (12, len(COMMAND))


def test_the_motor_does_what_the_command_says():
    arena = sim.Arena()
    arena.reset(0)
    c = command(STAND, 20, 0.5, dq=1.0, tau=2.0)
    q, dq = arena.data.qpos[arena.jq[0]].copy(), arena.data.qvel[arena.jv[0]].copy()
    forces = []
    arena.step([c, None], lambda a: forces.append(a.data.actuator_force[a.u[0]].copy()))
    # Within a physics step the damping already uses the speed at the end of it, hence the tolerance.
    assert np.allclose(forces[0], 2 + 20 * (STAND - q) + 0.5 * (1 - dq), atol=0.8)


def test_torque_and_speed_limits_hold_for_wild_commands():
    arena, rng, seen = sim.Arena(), np.random.default_rng(0), []
    arena.reset(0)

    def check(a):
        assert (np.abs(a.data.actuator_force[a.all_u]) <= np.maximum(a.drive, a.brake) + 1e-9).all()
        seen.append(np.abs(a.data.actuator_force[a.all_u]) / a.brake)
    for _ in range(100):
        wild = rng.uniform([-3, -30, -45, 0, 0], [3, 30, 45, 1000, 50], (2, 12, 5))
        if arena.step([clean_command(w) for w in wild], check):
            break
    assert np.max(seen) > 0.8


def test_a_motor_cannot_push_beyond_its_top_speed():
    arena = sim.Arena()
    arena.reset(0)
    arena.data.qvel[arena.all_v] = arena.top_speed
    forces = []
    full = command(np.zeros(12), 0, 0, tau=100)
    arena.held = [full, full]
    arena.advance(lambda a: forces.append(a.data.actuator_force[a.all_u].copy()))
    assert (np.abs(forces[0]) <= 1e-9).all()


def test_broken_physics_is_a_draw():
    arena = sim.Arena()
    arena.reset(0)
    arena.data.qvel[arena.v[0]] = 1e12
    assert arena.step([None, None]) == ([0, 1], "physics fault")
    arena.reset(0)
    assert arena.step([None, None]) is None


@pytest.mark.parametrize("scores, more", [
    ([0, 0, 0], True), ([0, 0, 0, 0, 0], False), ([0, 1, 0, 1, None], True), ([0, 1, 0, 1, None, 1], False),
    ([0, 0, 0, 1, 1], False), ([None] * 7, True), ([None] * 8, False)])
def test_all_five_rounds_then_sudden_death(scores, more):
    assert match._undecided([dict(winner=w) for w in scores]) == more


def test_the_written_standard_is_up_to_date():
    from engine import standard
    name, frozen = standard.latest()
    assert standard.require()["name"] == name
    assert (standard.FOLDER / f"{name}.md").read_text() == standard.markdown(name, frozen)


def test_changed_code_stops_official_matches(monkeypatch):
    from engine import standard
    changed = json.loads(json.dumps(standard.current()))
    changed["environment"]["ring_radius_m"] = 9
    monkeypatch.setattr(standard, "current", lambda: changed)
    with pytest.raises(standard.StandardError, match="ring_radius_m"):
        standard.require()
    assert standard.stamp()["official"] is False


# --- training

def test_training_environment():
    from gymnasium.utils.env_checker import check_env
    env = SumoEnv("bulldozer", ("motor_q", "imu_rpy", "lidar_points"), seconds=5)
    check_env(env, skip_render_check=True)
    env.reset(seed=1)
    done = False
    while not done:
        obs, reward, ended, cut, info = env.step(HOLD)
        done = ended or cut
        assert np.isfinite(reward) and set(obs) == {"motor_q", "imu_rpy", "lidar_points"}
        assert info["truth"].shape == (kit.OBS_SIZE,)
    with pytest.raises(ValueError):
        env.step(np.zeros(12))


class Brain:
    def see(self, r):
        return r["motor_q"]

    def command(self, output):
        return command(output, 100, 2)


def test_many_fights_at_once():
    env = VecSumo(Brain, ["motor_q"], 12, 12, 8, 2, {"statue": 1, "self": 1}, seconds=1)
    try:
        ended = 0
        for _ in range(120):
            obs, truth, reward, done, won = env.step(np.tile(STAND, (8, 2, 1)))
            ended += done.sum()
        assert ended == 16 and obs.shape == (8, 2, 12) and truth.shape == (8, 2, kit.OBS_SIZE)
        assert np.isfinite(obs).all() and np.isfinite(truth).all() and np.isfinite(reward).all()
    finally:
        env.close()
