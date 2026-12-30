"""The sensor simulation, checked against the exact state."""
import math

import numpy as np
import pytest

from sumo import sim
from sumo.robot import ROBOT
from sumo.sensors import CAMERA, POINTS, SENSORS, Eyes, Sensors


@pytest.fixture(scope="module")
def eyes():
    return Eyes()


def readings(names, steps, side=0, seed=0, eyes=None, start=0):
    arena = sim.Arena()
    arena.reset(seed, start)
    s = Sensors(arena, names, eyes)
    s.reset(seed, side)
    out = []
    for _ in range(steps):
        out.append(s.read())
        arena.step([None, None])
    return arena, out


def test_shapes_types_and_unknown_names(eyes):
    _, out = readings(list(SENSORS), 1, eyes=eyes)
    for name, s in SENSORS.items():
        assert out[0][name].shape == s.shape and out[0][name].dtype == s.kind, name
    with pytest.raises(ValueError, match="no such sensor: opponent_position"):
        Sensors(sim.Arena(), ["opponent_position"])


def test_standing_still_reads_as_expected():
    arena, out = readings(["motor_q", "imu_accelerometer", "imu_rpy", "foot_force", "motor_tau_est"], 100)
    late = {k: np.mean([r[k] for r in out[50:]], 0) for k in out[0]}
    assert np.allclose(late["motor_q"], arena.data.qpos[arena.jq[0]], atol=0.01)
    assert np.allclose(late["imu_accelerometer"], [0, 0, 9.81], atol=0.3)
    assert np.allclose(late["imu_rpy"][:2], 0, atol=0.05)
    assert late["foot_force"].sum() == pytest.approx(15.206 * 9.81, rel=0.05)


def test_the_heading_says_nothing_about_the_ring():
    first = [readings(["imu_rpy"], 1, seed=s)[1][0]["imu_rpy"][2] for s in range(40)]
    assert np.std(first) > 1.2          # all the way around, although every robot faces the centre
    both = [readings(["imu_rpy"], 1, side=k)[1][0]["imu_rpy"][2] for k in (0, 1)]
    assert abs(both[0] - both[1]) > 0.01


def test_what_one_robot_reads_does_not_depend_on_what_the_other_reads():
    a = readings(["motor_q", "imu_rpy"], 5)[1]
    arena = sim.Arena()
    arena.reset(0)
    mine, other = Sensors(arena, ["motor_q", "imu_rpy"]), Sensors(arena, ["lidar_points", "motor_dq"])
    mine.reset(0, 0), other.reset(0, 1)
    for r in a:
        other.read()
        assert all(np.array_equal(v, r[k]) for k, v in mine.read().items())
        arena.step([None, None])


def test_lidar_rate_and_geometry():
    names = ["lidar_points", "lidar_stamp"]
    arena, out = readings(names, 200)
    stamps = np.unique([r["lidar_stamp"][0] for r in out])
    assert np.allclose(np.diff(stamps), POINTS / ROBOT.lidar["points_per_s"], atol=1e-4)
    p = out[0]["lidar_points"]
    p = p[p[:, :3].any(1)]
    assert len(p) > 0.8 * POINTS and (p[:, 3] >= 0).all() and p[:, 3].max() < 0.066
    # In the ring frame every point must lie on the ring, the floor, a wall, a robot or the ring's side.
    arena.reset(0)
    s = Sensors(arena, names)
    s.reset(0, 0)
    p = s.read()["lidar_points"]
    p = p[p[:, :3].any(1)][:, :3]
    d = arena.data
    w = p @ d.site_xmat[s.site].reshape(3, 3).T + d.site_xpos[s.site]
    r, reach, near = np.hypot(w[:, 0], w[:, 1]), np.abs(w[:, :2]).max(1), 0.07
    ok = ((abs(w[:, 2] - 0.2) < near) & (r < 1.57)) | (abs(w[:, 2]) < near) | (abs(reach - 4.3) < near)
    ok |= (abs(r - 1.5) < near) & (w[:, 2] < 0.27)
    for q in arena.q:
        ok |= np.hypot(w[:, 0] - d.qpos[q], w[:, 1] - d.qpos[q + 1]) < 0.55
    assert ok.mean() > 0.999


def test_the_camera_sees_the_opponent_in_its_colour(eyes):
    eyes.colors([(0, 0.6, 0), (0.8, 0, 0.8)])
    names = [f"camera_{s}" for s in CAMERA["sizes"]] + ["camera_stamp"]
    arena, out = readings(names, 20, eyes=eyes)
    image = out[0]["camera_720p"].astype(int)
    middle = image[300:480, 480:800]
    purple = (middle[:, :, 0] > middle[:, :, 1] + 40) & (middle[:, :, 2] > middle[:, :, 1] + 40)
    green = (image[:, :, 1] > image[:, :, 0] + 40) & (image[:, :, 1] > image[:, :, 2] + 40)
    assert purple.mean() > 0.01 and green.mean() < 0.02
    assert len(np.unique([r["camera_stamp"][0] for r in out])) == 6       # 15 a second in 0.4 s
    eyes.colors([(0.78, 0.13, 0.06), (0.06, 0.31, 0.78)])


def test_camera_view_width():
    model = sim.build_model(True)
    fov = math.radians(float(model.cam_fovy[model.camera("r0_front").id]))
    assert 2 * math.degrees(math.atan(math.tan(fov / 2) * 1280 / 720)) == pytest.approx(CAMERA["width_view_deg"])
