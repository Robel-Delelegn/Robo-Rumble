"""Physics and rules of one round. The same code plays, replays and verifies."""
import hashlib
import json
import math
import platform
from functools import lru_cache
from pathlib import Path

import mujoco
import numpy as np

from . import kit

ROOT = Path(__file__).resolve().parent.parent
GO2 = ROOT / "assets" / "unitree_go2" / "go2.xml"

RULES = dict(
    ring_radius=1.5,       # m
    ring_height=0.20,      # m, platform above the floor
    shrink_start=20.0,     # s, the legal ring starts to shrink
    shrink_end=50.0,       # s, the legal ring has shrunk to nothing
    down_seconds=3.0,      # s on your side or back = lost round
    down_up=0.5,           # "down" when tilted more than 60 degrees
    start_x=0.85,          # m from the centre
    kp=150.0, kd=1.5,      # joint gains, same for everybody
    timestep=0.002, substeps=10,   # 50 Hz control
    body_friction=0.5,
)
CONTROL_DT = RULES["timestep"] * RULES["substeps"]
MAX_STEPS = round(RULES["shrink_end"] / CONTROL_DT)
assert abs(CONTROL_DT - kit.DT) < 1e-12


def ring_radius(t):
    r = RULES
    left = 1 - (t - r["shrink_start"]) / (r["shrink_end"] - r["shrink_start"])
    return r["ring_radius"] * min(1.0, max(0.0, left))


def _robot(color, visual):
    spec = mujoco.MjSpec.from_file(str(GO2))
    for key in list(spec.keys):
        spec.delete(key)
    for geom in list(spec.geoms):
        if geom.classname.name == "visual":
            if not visual:
                spec.delete(geom)
        elif geom.classname.name == "collision":
            # The original is frictionless between bodies, which makes pushing slippery.
            geom.condim = 3
            geom.friction[0] = RULES["body_friction"]
    if not visual:
        for mesh in list(spec.meshes):
            spec.delete(mesh)
    for act in spec.actuators:
        limit = 45.43 if act.name.endswith("calf") else 23.7
        act.set_to_position(kp=RULES["kp"], kv=RULES["kd"])
        act.ctrllimited = False
        act.forcelimited = True
        act.forcerange = [-limit, limit]
    if visual:
        for mat in spec.materials:
            if mat.name in ("gray", "white"):
                mat.rgba = color
    base = spec.body("base")
    imu = "imu"
    for kind, name in ((mujoco.mjtSensor.mjSENS_GYRO, "gyro"),
                       (mujoco.mjtSensor.mjSENS_ACCELEROMETER, "accel")):
        spec.add_sensor(name=name, type=kind, objtype=mujoco.mjtObj.mjOBJ_SITE, objname=imu)
    assert base is not None
    return spec


COLORS = ([0.85, 0.16, 0.14, 1], [0.13, 0.38, 0.85, 1])  # entry A red, entry B blue


@lru_cache(maxsize=2)
def build_model(visual=False):
    """visual=False is the official physics model; visual=True adds meshes for watching."""
    r = RULES
    spec = mujoco.MjSpec()
    spec.modelname = "sumo"
    spec.option.timestep = r["timestep"]
    spec.option.cone = mujoco.mjtCone.mjCONE_ELLIPTIC
    spec.option.impratio = 100
    world = spec.worldbody
    if visual:
        spec.visual.global_.offwidth, spec.visual.global_.offheight = 1920, 1080
        spec.visual.headlight.ambient = [0.35] * 3
        spec.visual.headlight.diffuse = [0.45] * 3
        spec.add_texture(name="sky", type=mujoco.mjtTexture.mjTEXTURE_SKYBOX,
                         builtin=mujoco.mjtBuiltin.mjBUILTIN_GRADIENT,
                         rgb1=[0.55, 0.65, 0.75], rgb2=[0.12, 0.14, 0.2], width=256, height=1536)
        world.add_light(pos=[1.5, -2, 5], dir=[-0.25, 0.35, -1], castshadow=True,
                        type=mujoco.mjtLightType.mjLIGHT_DIRECTIONAL, diffuse=[0.6] * 3)
    world.add_geom(name="floor", type=mujoco.mjtGeom.mjGEOM_PLANE, size=[0, 0, 0.05],
                   rgba=[0.22, 0.24, 0.28, 1])
    world.add_geom(name="ring", type=mujoco.mjtGeom.mjGEOM_CYLINDER,
                   size=[r["ring_radius"], r["ring_height"] / 2, 0],
                   pos=[0, 0, r["ring_height"] / 2], rgba=[0.86, 0.80, 0.68, 1])
    for side in range(2):
        frame = world.add_frame()
        spec.attach(_robot(COLORS[side], visual), prefix=f"r{side}_", frame=frame)
    return spec.compile()


def _heading(quat):
    w, x, y, z = quat
    return math.atan2(2 * (w * z + x * y), 1 - 2 * (y * y + z * z))


class Arena:
    """One round. Side 0 starts at -x facing +x; side 1 is the same turned by 180 degrees."""

    def __init__(self):
        self.model = build_model()
        self.data = mujoco.MjData(self.model)
        m = self.model
        self.q, self.v, self.u, self.sensor = [], [], [], []
        for s in range(2):
            base = m.joint(m.body(f"r{s}_base").jntadr[0])
            self.q.append(int(base.qposadr[0]))
            self.v.append(int(base.dofadr[0]))
            self.u.append(int(m.actuator(f"r{s}_FL_hip").id))
            self.sensor.append((int(m.sensor(f"r{s}_gyro").adr[0]), int(m.sensor(f"r{s}_accel").adr[0])))

    def reset(self, seed):
        rng = np.random.default_rng(seed)
        r, d = RULES, self.data
        mujoco.mj_resetData(self.model, d)
        x = -(r["start_x"] + rng.uniform(-0.1, 0.1))
        y, yaw = rng.uniform(-0.2, 0.2), rng.uniform(-0.25, 0.25)
        joints = kit.STAND + rng.uniform(-0.03, 0.03, 12)
        c, s = math.cos(yaw / 2), math.sin(yaw / 2)
        for side in range(2):
            q = self.q[side]
            turn = 1.0 if side == 0 else -1.0
            d.qpos[q:q + 3] = turn * x, turn * y, r["ring_height"] + 0.29
            d.qpos[q + 3:q + 7] = (c, 0, 0, s) if side == 0 else (-s, 0, 0, c)
            d.qpos[q + 7:q + 19] = joints
            d.ctrl[self.u[side]:self.u[side] + 12] = kit.STAND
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
        q, v = self.q[side], self.v[side]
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
        c, s = math.cos(yaw), math.sin(yaw)
        opp_pos, opp_quat = self._pose(other)
        opp_yaw = kit.wrap(_heading(opp_quat) + math.pi - yaw)
        gyro, accel = self.sensor[side]
        return np.concatenate([
            d.qpos[q + 7:q + 19], d.qvel[v + 6:v + 18],
            d.sensordata[gyro:gyro + 3], d.sensordata[accel:accel + 3],
            gravity, vel, pos, [yaw, ring_radius(self.time)],
            [c * dx + s * dy, -s * dx + c * dy], [opp_pos[2], opp_yaw, self.up(other), self.time]])

    def step(self, targets):
        """targets[side]: 12 joint positions. Returns None, or (losing sides, reason)."""
        assert self.result is None
        for side in range(2):
            self.data.ctrl[self.u[side]:self.u[side] + 12] = targets[side]
        mujoco.mj_step(self.model, self.data, RULES["substeps"])
        self.steps += 1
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
    if a.shape != (12,) or not np.isfinite(a).all():
        return None
    return np.clip(a, kit.JOINT_LOW, kit.JOINT_HIGH)


@lru_cache(maxsize=1)
def environment():
    """What a result depends on besides the entries, and a hash of it."""
    m = build_model()
    buf = np.empty(mujoco.mj_sizeModel(m), np.uint8)
    mujoco.mj_saveModel(m, None, buf)
    info = dict(
        python=platform.python_version(), mujoco=mujoco.__version__, numpy=np.__version__,
        machine=platform.machine(), system=platform.system(), libc=" ".join(platform.libc_ver()),
        rules=RULES, model_sha256=hashlib.sha256(buf.tobytes()).hexdigest(),
        sim_sha256=hashlib.sha256((ROOT / "sumo/sim.py").read_bytes()).hexdigest(),
        kit_sha256=hashlib.sha256((ROOT / "sumo/kit.py").read_bytes()).hexdigest())
    info["hash"] = hashlib.sha256(json.dumps(info, sort_keys=True).encode()).hexdigest()
    return info
