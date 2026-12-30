"""Physics and rules of one round. The same code plays, replays and verifies."""
import copy
import hashlib
import json
import math
import platform
from functools import lru_cache

import mujoco
import numpy as np

from .robot import ACTIVE, JOINT_HIGH, JOINT_LOW, ROBOT, ROOT, STAND

RULES = dict(
    ring_radius=1.5,       # m
    ring_height=0.20,      # m, platform above the floor
    shrink_start=20.0,     # s, the legal ring starts to shrink
    shrink_end=50.0,       # s, the legal ring has shrunk to nothing
    down_seconds=3.0,      # s on your side or back = lost round
    down_up=0.5,           # "down" when tilted more than 60 degrees
    timestep=0.004, substeps=5,   # 50 Hz control
    speed_taper=0.2,       # the last 20% before top speed: motor torque fades to zero
)
CONTROL_DT = RULES["timestep"] * RULES["substeps"]
MAX_STEPS = round(RULES["shrink_end"] / CONTROL_DT)

# How a round starts: (name, sideways offset in m, heading in rad). Robot 1 gets the same
# start turned by 180 degrees around the ring centre, so neither side has an advantage.
STARTS = [
    ("Face to face", 0.0, 0.0),
    ("Offset", 0.4, 0.0),
    ("Angled", 0.0, math.pi / 4),
    ("Side on", 0.0, math.pi / 2),
    ("Back to back", 0.0, math.pi),
]
# Small seeded changes on top, the same for both robots.
JITTER = dict(distance=0.05, sideways=0.05, heading=0.08, joints=0.03)


# MuJoCo's own alarms for impossible positions, speeds or accelerations
UNSTABLE = [int(getattr(mujoco.mjtWarning, f"mjWARN_BADQ{x}")) for x in ("POS", "VEL", "ACC")]


def ring_radius(t):
    r = RULES
    left = 1 - (t - r["shrink_start"]) / (r["shrink_end"] - r["shrink_start"])
    return r["ring_radius"] * min(1.0, max(0.0, left))


def _robot(visual):
    spec = mujoco.MjSpec.from_file(str(ROOT / ROBOT.xml))
    for key in list(spec.keys):
        spec.delete(key)
    for geom in list(spec.geoms):
        if geom.classname.name == "visual":
            if not visual:
                spec.delete(geom)
        elif geom.classname.name == "collision":
            # The original is frictionless between bodies, which makes pushing slippery.
            geom.condim = 3
            geom.friction[0] = ROBOT.body_friction
        else:
            geom.condim = 3     # feet: sliding friction only; the original also resists rolling
    if not visual:
        for mesh in list(spec.meshes):
            spec.delete(mesh)
    for name, limit in zip(ROBOT.actuators, ROBOT.torque_nm):
        act = spec.actuator(name)
        act.set_to_position(kp=ROBOT.kp, kv=ROBOT.kd)
        act.ctrllimited = False
        act.forcelimited = True
        act.forcerange = [-limit, limit]
    for kind, name in ((mujoco.mjtSensor.mjSENS_GYRO, "gyro"),
                       (mujoco.mjtSensor.mjSENS_ACCELEROMETER, "accel")):
        spec.add_sensor(name=name, type=kind, objtype=mujoco.mjtObj.mjOBJ_SITE, objname=ROBOT.imu_site)
    return spec


@lru_cache(maxsize=2)
def build_model(visual=False):
    """visual=False is the official physics model; visual=True adds the meshes to look at."""
    r = RULES
    spec = mujoco.MjSpec()
    spec.modelname = "sumo"
    spec.option.timestep = r["timestep"]
    spec.option.cone = mujoco.mjtCone.mjCONE_ELLIPTIC
    spec.option.impratio = 100
    world = spec.worldbody
    world.add_geom(name="floor", type=mujoco.mjtGeom.mjGEOM_PLANE, size=[0, 0, 0.05])
    world.add_geom(name="ring", type=mujoco.mjtGeom.mjGEOM_CYLINDER,
                   size=[r["ring_radius"], r["ring_height"] / 2, 0],
                   pos=[0, 0, r["ring_height"] / 2])
    for side in range(2):
        frame = world.add_frame()
        spec.attach(_robot(visual), prefix=f"r{side}_", frame=frame)
    return spec.compile()


def _heading(quat):
    w, x, y, z = quat
    return math.atan2(2 * (w * z + x * y), 1 - 2 * (y * y + z * z))


def wrap(angle):
    return (angle + math.pi) % (2 * math.pi) - math.pi


class Arena:
    """One round. Side 0 starts at -x facing +x; side 1 is the same turned by 180 degrees."""

    def __init__(self):
        self.model = copy.copy(build_model())     # own copy: the motor limits change with speed
        self.data = mujoco.MjData(self.model)
        m = self.model
        self.q, self.v, self.sensor = [], [], []
        self.jq, self.jv, self.u = [], [], []     # joint positions, speeds and motors of each robot
        for s in range(2):
            base = m.joint(m.body(f"r{s}_{ROBOT.base}").jntadr[0])
            self.q.append(int(base.qposadr[0]))
            self.v.append(int(base.dofadr[0]))
            self.jq.append(np.array([m.joint(f"r{s}_{j}").qposadr[0] for j in ROBOT.joints]))
            self.jv.append(np.array([m.joint(f"r{s}_{j}").dofadr[0] for j in ROBOT.joints]))
            self.u.append(np.array([m.actuator(f"r{s}_{a}").id for a in ROBOT.actuators]))
            self.sensor.append((int(m.sensor(f"r{s}_gyro").adr[0]), int(m.sensor(f"r{s}_accel").adr[0])))
        self.all_v, self.all_u = np.concatenate(self.jv), np.concatenate(self.u)
        self.last = [STAND.copy(), STAND.copy()]
        self.torque = np.tile(ROBOT.torque_nm, 2)
        self.top_speed = np.tile(ROBOT.speed_rad_s, 2)

    def reset(self, seed, start=0):
        rng = np.random.default_rng(seed)
        r, d = RULES, self.data
        mujoco.mj_resetData(self.model, d)
        _, sideways, heading = STARTS[start]

        def near(value, spread):
            return value + rng.uniform(-spread, spread)
        x = -near(ROBOT.start_distance_m, JITTER["distance"])
        y, yaw = near(sideways, JITTER["sideways"]), near(heading, JITTER["heading"])
        joints = STAND + rng.uniform(-JITTER["joints"], JITTER["joints"], len(STAND))
        c, s = math.cos(yaw / 2), math.sin(yaw / 2)
        for side in range(2):
            q = self.q[side]
            turn = 1.0 if side == 0 else -1.0
            d.qpos[q:q + 3] = turn * x, turn * y, r["ring_height"] + ROBOT.stand_height_m
            d.qpos[q + 3:q + 7] = (c, 0, 0, s) if side == 0 else (-s, 0, 0, c)
            d.qpos[self.jq[side]] = joints
            d.ctrl[self.u[side]] = STAND
            self.last[side][:] = STAND
        mujoco.mj_forward(self.model, d)
        self.steps = 0
        self.down = [0, 0]
        self.result = None

    @property
    def time(self):
        return self.steps * CONTROL_DT

    def _pose(self, side):
        """Position and orientation in this robot's own ring frame (exact 180 degree turn)."""
        q = self.data.qpos[self.q[side]:self.q[side] + 7]
        x, y, z, qw, qx, qy, qz = (float(a) for a in q)
        z -= RULES["ring_height"]
        if side == 0:
            return (x, y, z), (qw, qx, qy, qz)
        return (-x, -y, z), (-qz, -qy, qx, qw)

    def up(self, side):
        _, (w, x, y, z) = self._pose(side)
        return 1 - 2 * (x * x + y * y)

    def observe(self, side):
        d, other = self.data, 1 - side
        v = self.v[side]
        pos, quat = self._pose(side)
        inv = np.array([quat[0], -quat[1], -quat[2], -quat[3]])
        gravity, vel = np.empty(3), np.empty(3)
        mujoco.mju_rotVecQuat(gravity, np.array([0.0, 0.0, -1.0]), inv)
        world_vel = d.qvel[v:v + 3] * (np.array([1.0, 1, 1]) if side == 0 else np.array([-1.0, -1, 1]))
        mujoco.mju_rotVecQuat(vel, world_vel, inv)
        yaw = _heading(quat)
        o = self.data.qpos[self.q[other]:self.q[other] + 7]
        sign = 1.0 if side == 0 else -1.0
        dx, dy = sign * float(o[0]) - pos[0], sign * float(o[1]) - pos[1]
        ox, oy = sign * float(d.qvel[self.v[other]]), sign * float(d.qvel[self.v[other] + 1])
        c, s = math.cos(yaw), math.sin(yaw)
        opp_pos, opp_quat = self._pose(other)
        opp_yaw = wrap(_heading(opp_quat) + math.pi - yaw)
        gyro, accel = self.sensor[side]
        return np.concatenate([
            d.qpos[self.jq[side]], d.qvel[self.jv[side]],
            d.sensordata[gyro:gyro + 3], d.sensordata[accel:accel + 3],
            gravity, self.last[side], vel, pos, [yaw, ring_radius(self.time)],
            [c * dx + s * dy, -s * dx + c * dy], [c * ox + s * oy, -s * ox + c * oy], [opp_pos[2], opp_yaw, self.up(other), self.time]])

    def advance(self, after_substep=None):
        """Physics for one control step. Motors weaken towards their top speed, like real
        ones: no more torque in the direction of motion at top speed, full braking torque."""
        d, limits = self.data, self.model.actuator_forcerange
        for _ in range(RULES["substeps"]):
            speed = d.qvel[self.all_v] / self.top_speed
            limits[self.all_u, 1] = self.torque * np.clip((1 - speed) / RULES["speed_taper"], 0, 1)
            limits[self.all_u, 0] = -self.torque * np.clip((1 + speed) / RULES["speed_taper"], 0, 1)
            mujoco.mj_step(self.model, d)
            if after_substep:
                after_substep(self)

    def step(self, targets, after_substep=None):
        """targets[side]: one joint position per motor. Returns None, or (losing sides, reason)."""
        assert self.result is None
        for side in range(2):
            self.data.ctrl[self.u[side]] = targets[side]
            self.last[side][:] = targets[side]
        self.advance(after_substep)
        self.steps += 1
        if self.data.warning.number[UNSTABLE].any():     # the physics broke down: a draw, nobody's fault
            self.result = ([0, 1], "physics fault")
            return self.result
        radius = ring_radius(self.time)
        out, floored = [], []
        for side in range(2):
            x, y = self.data.qpos[self.q[side]:self.q[side] + 2]
            if math.hypot(x, y) > radius:
                out.append(side)
            self.down[side] = self.down[side] + 1 if self.up(side) < RULES["down_up"] else 0
            if self.down[side] * CONTROL_DT >= RULES["down_seconds"] - 1e-9:
                floored.append(side)
        losers = sorted(set(out) | set(floored))
        if losers:
            if out:
                reason = "out of ring" if self.time <= RULES["shrink_start"] else "out of shrinking ring"
            else:
                reason = "knocked over"
            self.result = (losers, reason)
        elif self.steps >= MAX_STEPS:
            self.result = ([0, 1], "time")
        return self.result

    def state_hash(self):
        h = hashlib.sha256()
        for a in (self.data.qpos, self.data.qvel):
            h.update(np.ascontiguousarray(a, dtype="<f8").tobytes())
        h.update(str(self.steps).encode())
        return h.hexdigest()


def clean_action(action):
    """Clamp to the joint ranges, or None if the action is unusable."""
    a = np.asarray(action, dtype=np.float64)
    if a.shape != STAND.shape or not np.isfinite(a).all():
        return None
    return np.clip(a, JOINT_LOW, JOINT_HIGH)


def _processor():
    try:
        with open("/proc/cpuinfo") as f:
            return next(line.split(":", 1)[1].strip() for line in f if line.startswith("model name"))
    except (OSError, StopIteration):
        return platform.processor() or "unknown"


@lru_cache(maxsize=1)
def environment():
    """What a result depends on besides the entries, and a hash of it."""
    m = build_model()
    buf = np.empty(mujoco.mj_sizeModel(m), np.uint8)
    mujoco.mj_saveModel(m, None, buf)
    info = dict(
        python=platform.python_version(), mujoco=mujoco.__version__, numpy=np.__version__,
        processor=_processor(), machine=platform.machine(), system=platform.system(), libc=" ".join(platform.libc_ver()),
        robot=ACTIVE, rules=RULES, starts=STARTS, jitter=JITTER, model_sha256=hashlib.sha256(buf.tobytes()).hexdigest(),
        sim_sha256=hashlib.sha256((ROOT / "sumo/sim.py").read_bytes()).hexdigest(),
        robot_sha256=hashlib.sha256((ROOT / f"robots/{ACTIVE}.json").read_bytes()).hexdigest())
    info["hash"] = hashlib.sha256(json.dumps(info, sort_keys=True).encode()).hexdigest()
    return info
