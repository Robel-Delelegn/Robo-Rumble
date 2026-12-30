"""What a model can read: the sensors of a real Unitree Go2 EDU and nothing else.

Names, order and units follow Unitree's messages (LowState, the lidar's point cloud and IMU,
the front camera). Where a number is not published it says "assumption" in SENSORS.
A model declares the inputs it wants; only those are computed.
"""
import atexit
import math
from dataclasses import dataclass

import mujoco
import numpy as np

from . import sim
from .robot import ROBOT

LIDAR, CAMERA = ROBOT.lidar, ROBOT.camera
POINTS = LIDAR["points_per_message"]
MESSAGE = POINTS / LIDAR["points_per_s"]                  # s between two point clouds
DRIFT = math.radians(1) / 60                              # rad/s


@dataclass(frozen=True)
class Sensor:
    shape: tuple
    unit: str
    rate: str
    meaning: str
    noise: str
    kind: str = "float32"


N, STEP = ROBOT.motors, f"{1 / sim.CONTROL_DT:.0f} Hz"
SCAN, PICTURES = f"{1 / MESSAGE:.1f} Hz", f"{CAMERA['rate_hz']:.0f} Hz (assumption)"
UNITREE, GUESS = "(Unitree's training code)", "(assumption)"

SENSORS = dict(
    tick=Sensor((1,), "ms", STEP, "LowState.tick: the robot's clock, 0 at the start of the round", "none"),
    motor_q=Sensor((N,), "rad", STEP, "MotorState.q: angle of each motor", f"±0.01 {UNITREE}"),
    motor_dq=Sensor((N,), "rad/s", STEP, "MotorState.dq: speed of each motor", f"±1.5 {UNITREE}"),
    motor_ddq=Sensor((N,), "rad/s²", STEP, "MotorState.ddq: acceleration of each motor", f"±5 {GUESS}"),
    motor_tau_est=Sensor((N,), "Nm", STEP, "MotorState.tau_est: torque each motor estimates it gives", f"±0.5 {GUESS}"),
    imu_quaternion=Sensor((4,), "w, x, y, z", STEP, "IMUState.quaternion: orientation of the body. Its heading starts at a "
                          "random value every round, so it says nothing about the ring, and drifts by up to 1 degree a minute "
                          f"{GUESS}", f"±0.05 rad on each axis {UNITREE}"),
    imu_rpy=Sensor((3,), "rad", STEP, "IMUState.rpy: the same orientation as roll, pitch, yaw", "as imu_quaternion"),
    imu_gyroscope=Sensor((3,), "rad/s", STEP, "IMUState.gyroscope: turning speed, body frame", f"±0.2 {UNITREE}"),
    imu_accelerometer=Sensor((3,), "m/s²", STEP, "IMUState.accelerometer, body frame: about 0, 0, 9.8 when standing", f"±0.3 {GUESS}"),
    foot_force=Sensor((4,), "N", STEP, "LowState.foot_force: push on each foot (FR, FL, RR, RL). The real robot gives raw numbers "
                      "without a published unit; here it is newtons", f"±5 {GUESS}"),
    lidar_points=Sensor((POINTS, 4), "m, m, m, s", SCAN, "Latest point cloud, lidar frame: x, y, z and the time since lidar_stamp. "
                        "Rays that hit nothing are left out; unused rows at the end are 0", "distance ±0.02 m (Unitree's data sheet)"),
    lidar_stamp=Sensor((1,), "s", SCAN, "Time of the first point of the latest cloud, on the clock of tick. It changes when a new cloud arrives", "none"),
    lidar_imu_gyroscope=Sensor((3,), "rad/s", STEP, "The IMU inside the lidar: turning speed, lidar frame", f"±0.2 {GUESS}"),
    lidar_imu_accelerometer=Sensor((3,), "m/s²", STEP, "The IMU inside the lidar: accelerometer, lidar frame", f"±0.3 {GUESS}"),
    **{f"camera_{name}": Sensor((h, w, 3), "0-255", PICTURES, f"Front camera, red green blue, rows from the top, {w}x{h}", "none", "uint8")
       for name, (w, h) in CAMERA["sizes"].items()},
    camera_stamp=Sensor((1,), "s", PICTURES, "Time of the latest picture, on the clock of tick. It changes when a new picture arrives", "none"),
)
# These only change now and then, so they are only sent to a model when they are new.
SLOW = {n for n in SENSORS if n in ("lidar_points", "lidar_stamp") or n.startswith("camera_")}


def _multiply(a, b):
    out = np.empty(4)
    mujoco.mju_mulQuat(out, a, b)
    return out


def _small_turn(v):
    q = np.empty(4)
    angle = float(np.linalg.norm(v))
    mujoco.mju_axisAngle2Quat(q, v / angle if angle > 0 else np.array([1.0, 0, 0]), angle)
    return q


def roll_pitch_yaw(q):
    """As in Unitree's simulator."""
    w, x, y, z = q
    return np.array([math.atan2(2 * (w * x + y * z), 1 - 2 * (x * x + y * y)), math.asin(max(-1, min(1, 2 * (w * y - z * x)))),
                     math.atan2(2 * (w * z + x * y), 1 - 2 * (y * y + z * z))])


def scan_directions(first, count, phase):
    """Directions in the lidar frame of ray number first, first + 1, ... The mirror sweeps over the
    top of the lidar from rim to rim while the lidar turns slowly, so the pattern never repeats."""
    t = np.arange(first, first + count) / LIDAR["points_per_s"]
    down = math.pi * ((t * LIDAR["sweeps_per_s"] + phase[0]) % 1.0) - math.pi / 2
    turn = 2 * math.pi * (t * LIDAR["turns_per_s"] + phase[1])
    s = np.sin(down)
    return np.stack([s * np.cos(turn), s * np.sin(turn), np.cos(down)], 1), t


class Eyes:
    """Draws what the front cameras see. One per process is enough; needs OpenGL."""

    def __init__(self, colors=None):
        self.model = sim.build_model(True)
        self.model.vis.quality.offsamples = 0       # with smoothed edges, pictures don't repeat exactly
        self.data = mujoco.MjData(self.model)
        self.renderers = {}
        self.option = mujoco.MjvOption()
        self.colors(colors or [(0.78, 0.13, 0.06), (0.06, 0.31, 0.78)])

    def colors(self, colors):
        """The paint of the robots on side 0 and 1, as red, green, blue from 0 to 1."""
        for side, rgb in enumerate(colors):
            for name in ROBOT.tint_materials:
                self.model.material(f"r{side}_{name}").rgba[:3] = rgb

    def close(self):
        for r in self.renderers.values():
            r.close()
        self.renderers = {}

    def look(self, arena, side, size):
        w, h = CAMERA["sizes"][size]
        if size not in self.renderers:
            self.renderers[size] = mujoco.Renderer(self.model, h, w)
            atexit.unregister(self.close), atexit.register(self.close)     # before OpenGL is taken apart
        self.data.qpos[:] = arena.data.qpos
        mujoco.mj_kinematics(self.model, self.data)
        mujoco.mj_camlight(self.model, self.data)
        groups = [1, 0, 1, 1, 1, 0]
        groups[sim.NOSE + side] = 0           # the camera sits behind the robot's own face
        self.option.geomgroup[:] = groups
        r = self.renderers[size]
        r.update_scene(self.data, f"r{side}_front", self.option)
        return r.render()


class Sensors:
    """The sensors of one robot. Call reset() at the start of a round, then read() once per step."""

    def __init__(self, arena, names, eyes=None):
        unknown = set(names) - set(SENSORS)
        if unknown:
            raise ValueError(f"no such sensor: {', '.join(sorted(unknown))}")
        self.arena, self.names, self.eyes = arena, [n for n in SENSORS if n in names], eyes
        self.lidar = any(n in ("lidar_points", "lidar_stamp") for n in names)
        self.sizes = [n[7:] for n in self.names if n.startswith("camera_") and n != "camera_stamp"]

    def reset(self, seed, side):
        self.side = side
        self.rng = np.random.default_rng([seed, side, 1])      # its own noise, whatever the opponent reads
        self.heading = self.rng.uniform(-math.pi, math.pi)
        self.drift = self.rng.uniform(-DRIFT, DRIFT)
        self.phase = self.rng.uniform(size=2)
        self.slow = {}
        self.cloud, self.cast_to, self.picture = [], -POINTS, None
        m = self.arena.model
        self.site = m.site(f"r{side}_lidar").id
        self.groups = np.array([1, 1, 0, 0, 0, 0], np.uint8)
        self.groups[sim.NOSE + 1 - side] = 1

    def _noise(self, size, amount):
        return self.rng.uniform(-amount, amount, size)

    def _cast(self):
        """Rays since the last step, from where the lidar is now. Before the round: one full cloud."""
        d = self.arena.data
        until = int(round(self.arena.time * LIDAR["points_per_s"]))
        n = until - self.cast_to
        ways, t = scan_directions(self.cast_to, n, self.phase)
        self.cast_to = until
        hit, dist = np.empty(n, np.int32), np.empty(n)
        low, high = LIDAR["range_m"]
        mujoco.mj_multiRay(self.arena.model, d, d.site_xpos[self.site],
                           (ways @ d.site_xmat[self.site].reshape(3, 3).T).ravel(), self.groups, 1, -1, hit, dist, None, n, high)
        dist = np.where((hit >= 0) & (dist >= low) & (dist <= high), dist + self._noise(n, 0.02), 0)
        self.cloud.append(np.concatenate([ways * dist[:, None], t[:, None]], 1))
        waiting = np.concatenate(self.cloud)
        if len(waiting) >= POINTS:
            points, stamp = waiting[:POINTS], waiting[0, 3]
            waiting = waiting[POINTS:]
            points = points[points[:, :3].any(1)]
            out = np.zeros((POINTS, 4), np.float32)
            out[:len(points)] = points - [0, 0, 0, stamp]
            self.slow.update(lidar_points=out, lidar_stamp=np.array([stamp], np.float32))
        self.cloud = [waiting]

    def _look(self):
        number = int(self.arena.time * CAMERA["rate_hz"] + 1e-6)
        if number != self.picture:
            self.picture = number
            for size in self.sizes:
                self.slow[f"camera_{size}"] = self.eyes.look(self.arena, self.side, size)
            self.slow["camera_stamp"] = np.array([self.arena.time], np.float32)

    def read(self):
        """name -> array, without the batch dimension. Slow sensors repeat their last reading."""
        a, s, wanted, out = self.arena, self.side, self.names, {}
        d, where = a.data, a.sensor[s]
        if self.lidar:
            self._cast()
        if self.sizes or "camera_stamp" in wanted:
            self._look()

        def three(name):
            return d.sensordata[where[name]:where[name] + 3]
        orientation = None
        for name in wanted:
            if name in SLOW:
                out[name] = self.slow[name]
                continue
            if name == "tick":
                v = np.array([a.time * 1000])
            elif name == "motor_q":
                v = d.qpos[a.jq[s]] + self._noise(N, 0.01)
            elif name == "motor_dq":
                v = d.qvel[a.jv[s]] + self._noise(N, 1.5)
            elif name == "motor_ddq":
                v = d.qacc[a.jv[s]] + self._noise(N, 5)
            elif name == "motor_tau_est":
                v = d.actuator_force[a.u[s]] + self._noise(N, 0.5)
            elif name in ("imu_quaternion", "imu_rpy"):
                if orientation is None:
                    turn = (self.heading + self.drift * a.time) / 2
                    q = _multiply(np.array([math.cos(turn), 0, 0, math.sin(turn)]), d.qpos[a.q[s] + 3:a.q[s] + 7])
                    orientation = _multiply(q, _small_turn(self._noise(3, 0.05)))
                    orientation *= 1 if orientation[0] >= 0 else -1
                v = orientation if name == "imu_quaternion" else roll_pitch_yaw(orientation)
            elif name == "imu_gyroscope":
                v = three("gyro") + self._noise(3, 0.2)
            elif name == "imu_accelerometer":
                v = three("accel") + self._noise(3, 0.3)
            elif name == "lidar_imu_gyroscope":
                v = three("lidar_gyro") + self._noise(3, 0.2)
            elif name == "lidar_imu_accelerometer":
                v = three("lidar_accel") + self._noise(3, 0.3)
            else:
                v = np.array([d.sensordata[where[f"{f}_force"]] for f in ROBOT.feet]) + self._noise(4, 5)
            out[name] = v.astype(np.float32)
        return out
