"""Physics and rules of one round. The same code plays, replays and verifies."""
import copy
import hashlib
import json
import math
import platform
from functools import lru_cache
from pathlib import Path

import mujoco
import numpy as np

from . import kit
from .robot import ACTIVE, CHALLENGE, HOLD, ROBOT, ROOT, STAND, command

RULES = dict(
    ring_radius=1.5,       # m
    ring_height=0.20,      # m, platform above the floor
    round_seconds=120.0,   # then the robot nearer the centre wins
    tie=0.01,              # m, a smaller difference at the end of the time is a draw
    wall_distance=4.3,     # m from the centre to the barriers on all four sides
    wall_height=0.56,      # m
    down_seconds=3.0,      # s on your side or back = lost round
    down_up=0.5,           # "down" when tilted more than 60 degrees
    timestep=0.004, substeps=5,   # 50 Hz control
)
CONTROL_DT = RULES["timestep"] * RULES["substeps"]
MAX_STEPS = round(RULES["round_seconds"] / CONTROL_DT)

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


NOSE = 3        # geom group of robot 0's base shapes around the lidar; robot 1 has the next one


def _robot(visual):
    spec = mujoco.MjSpec.from_file(str(CHALLENGE / ROBOT.xml))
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
    for name in ROBOT.actuators:
        act = spec.actuator(name)        # torque = ctrl - kp * angle - kd * speed; set every step
        act.gaintype, act.biastype = mujoco.mjtGain.mjGAIN_FIXED, mujoco.mjtBias.mjBIAS_AFFINE
        act.gainprm[:3], act.biasprm[:3] = (1, 0, 0), (0, 0, 0)
        act.ctrllimited, act.forcelimited = False, True
        act.forcerange = [-1, 1]
    site = mujoco.mjtObj.mjOBJ_SITE
    base = spec.body(ROBOT.base)
    if visual:
        eye, (w, h) = ROBOT.camera, ROBOT.camera["sizes"]["720p"]
        tall = 2 * math.degrees(math.atan(math.tan(math.radians(eye["width_view_deg"] / 2)) * h / w))
        base.add_camera(name="front", pos=eye["position"], quat=[.5, .5, -.5, -.5], fovy=tall)
    turn = ROBOT.lidar["pitch_rad"] / 2
    base.add_site(name="lidar", pos=ROBOT.lidar["position"], quat=[math.cos(turn), 0, math.sin(turn), 0])
    for foot in ROBOT.feet:
        geom = spec.geom(foot)
        geom.parent.add_site(name=f"{foot}_force", pos=geom.pos, size=[1.5 * geom.size[0]] * 3)
        spec.add_sensor(name=f"{foot}_force", type=mujoco.mjtSensor.mjSENS_TOUCH, objtype=site, objname=f"{foot}_force")
    for where, prefix in ((ROBOT.imu_site, ""), ("lidar", "lidar_")):
        for kind, name in ((mujoco.mjtSensor.mjSENS_GYRO, "gyro"), (mujoco.mjtSensor.mjSENS_ACCELEROMETER, "accel")):
            spec.add_sensor(name=prefix + name, type=kind, objtype=site, objname=where)
    return spec


def _paint(spec):
    """Looks for the camera, matching the match window. No effect on the physics."""
    def paint(name, *rgb):
        spec.add_material(name=name, rgba=[*rgb, 1])
        return name
    look = dict(floor=paint("floor", .36, .37, .39), ring=paint("side", .10, .11, .13))
    look.update({f"wall{i}": paint(f"wall{i}", .06, .07, .08) for i in range(4)})
    for name, material in look.items():
        spec.geom(name).material = material
    r, world = RULES, spec.worldbody
    for name, radius, height, rgb in (("border", r["ring_radius"], .001, (.92, .92, .90)),
                                      ("mat", r["ring_radius"] - .08, .002, (.72, .66, .56))):
        world.add_geom(name=name, type=mujoco.mjtGeom.mjGEOM_CYLINDER, contype=0, conaffinity=0,
                       size=[radius, height / 2, 0], pos=[0, 0, r["ring_height"] + height / 2], material=paint(name, *rgb))
    for x, y in ((2.6, -2.8), (-3, 2.2)):
        world.add_light(pos=[x, y, 5.6], dir=[-x, -y, -5.4], diffuse=[.55, .55, .55], specular=[.2, .2, .2])


@lru_cache(maxsize=2)
def build_model(visual=False):
    """visual=False is the official physics model; visual=True adds the meshes to look at."""
    r = RULES
    spec = mujoco.MjSpec()
    spec.modelname = "sumo"
    spec.option.timestep = r["timestep"]
    spec.option.cone = mujoco.mjtCone.mjCONE_ELLIPTIC
    spec.option.impratio = 100
    spec.visual.global_.offwidth, spec.visual.global_.offheight = 1280, 720
    spec.option.integrator = mujoco.mjtIntegrator.mjINT_IMPLICITFAST
    world = spec.worldbody
    world.add_geom(name="floor", type=mujoco.mjtGeom.mjGEOM_PLANE, size=[0, 0, 0.05])
    world.add_geom(name="ring", type=mujoco.mjtGeom.mjGEOM_CYLINDER,
                   size=[r["ring_radius"], r["ring_height"] / 2, 0],
                   pos=[0, 0, r["ring_height"] / 2])
    for i in range(4):
        turn, far = i * math.pi / 2, r["wall_distance"] + 0.06
        world.add_geom(name=f"wall{i}", type=mujoco.mjtGeom.mjGEOM_BOX, contype=0, conaffinity=0,
                       size=[r["wall_distance"], 0.06, r["wall_height"] / 2],
                       pos=[far * math.sin(turn), -far * math.cos(turn), r["wall_height"] / 2],
                       quat=[math.cos(turn / 2), 0, 0, math.sin(turn / 2)])
    for side in range(2):
        frame = world.add_frame()
        spec.attach(_robot(visual), prefix=f"r{side}_", frame=frame)
    if visual:
        _paint(spec)
    model = spec.compile()
    # Groups: 0 surroundings, 1 robot shapes, 2 robot looks, 3 and 4 the nose of robot 0 and 1,
    # which its own lidar and camera look out of and must not see, 5 hidden.
    for g in range(model.ngeom):
        body, looks = model.body(model.geom_bodyid[g]).name, model.geom_contype[g] == 0
        nose = body.endswith(f"_{ROBOT.base}") and (looks or model.geom_type[g] != mujoco.mjtGeom.mjGEOM_BOX)
        model.geom_group[g] = (0 if body == "world" else 5 if visual and not looks else
                               NOSE + int(body[1]) if nose else 2 if looks else 1)
    return model


def _heading(quat):
    w, x, y, z = quat
    return math.atan2(2 * (w * z + x * y), 1 - 2 * (y * y + z * z))


def wrap(angle):
    return (angle + math.pi) % (2 * math.pi) - math.pi


# The sparring robots name the legs FL, FR, RL, RR; the motors are FR, FL, RR, RL.
KIT_ORDER = np.array([3, 4, 5, 0, 1, 2, 9, 10, 11, 6, 7, 8])


def sparring_command(angles):
    """What a Python sparring robot answers (12 angles in the order of kit.py) as a motor command."""
    a = np.asarray(angles, np.float64)
    return command(a[KIT_ORDER], ROBOT.sparring_kp, ROBOT.sparring_kd) if a.shape == (ROBOT.motors,) else None


class Arena:
    """One round. Side 0 starts at -x facing +x; side 1 is the same turned by 180 degrees."""

    def __init__(self):
        self.model = copy.copy(build_model())     # own copy: gains and motor limits change all the time
        self.data = mujoco.MjData(self.model)
        m = self.model
        self.q, self.v, self.base = [], [], []
        self.jq, self.jv, self.u = [], [], []     # joint positions, speeds and motors of each robot
        self.sensor = []                          # where each sensor of each robot starts in sensordata
        for s in range(2):
            self.base.append(m.body(f"r{s}_{ROBOT.base}").id)
            joint = m.joint(m.body(f"r{s}_{ROBOT.base}").jntadr[0])
            self.q.append(int(joint.qposadr[0]))
            self.v.append(int(joint.dofadr[0]))
            self.jq.append(np.array([m.joint(f"r{s}_{j}").qposadr[0] for j in ROBOT.joints]))
            self.jv.append(np.array([m.joint(f"r{s}_{j}").dofadr[0] for j in ROBOT.joints]))
            self.u.append(np.array([m.actuator(f"r{s}_{a}").id for a in ROBOT.actuators]))
            names = ["gyro", "accel", "lidar_gyro", "lidar_accel", *(f"{f}_force" for f in ROBOT.feet)]
            self.sensor.append({n: int(m.sensor(f"r{s}_{n}").adr[0]) for n in names})
        self.all_v, self.all_u = np.concatenate(self.jv), np.concatenate(self.u)
        self.drive, self.brake, self.knee, self.top_speed = (np.tile(x, 2) for x in (
            ROBOT.torque_drive_nm, ROBOT.torque_brake_nm, ROBOT.speed_full_torque_rad_s, ROBOT.speed_max_rad_s))
        self.held = [HOLD.copy(), HOLD.copy()]    # the command each robot is following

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
            self.held[side] = HOLD.copy()
        self._gains()
        self._limits()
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

    def from_centre(self, side):
        """Horizontal distance of the body's centre (origin of the base link) from the ring's centre."""
        x, y = self.data.qpos[self.q[side]:self.q[side] + 2]
        return math.hypot(x, y)

    def truth(self, side):
        """Exact values no real robot knows, in the order of kit.OBS_LAYOUT. Only for the Python
        sparring robots, and for rewards while training. Submitted models never get this."""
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
        gyro, accel = self.sensor[side]["gyro"], self.sensor[side]["accel"]
        return np.concatenate([
            d.qpos[self.jq[side]][KIT_ORDER], d.qvel[self.jv[side]][KIT_ORDER],
            d.sensordata[gyro:gyro + 3], d.sensordata[accel:accel + 3],
            gravity, self.held[side][KIT_ORDER, 0], vel, pos, [yaw, RULES["ring_radius"]],
            [c * dx + s * dy, -s * dx + c * dy], [c * ox + s * oy, -s * ox + c * oy], [opp_pos[2], opp_yaw, self.up(other), self.time]])

    def _gains(self):
        """torque = tau + kp * (q - angle) + kd * (dq - speed), as the real motors compute it."""
        m = self.model
        for side in range(2):
            u, (q, dq, tau, kp, kd) = self.u[side], self.held[side].astype(np.float64).T
            self.data.ctrl[u] = tau + kp * q + kd * dq
            m.actuator_biasprm[u, 1], m.actuator_biasprm[u, 2] = -kp, -kd

    def _limits(self):
        """Torque available at the present speed: Unitree's published curve for these motors."""
        speed = self.data.qvel[self.all_v]
        left = np.clip((self.top_speed - np.abs(speed)) / (self.top_speed - self.knee), 0, 1)
        limits, forward = self.model.actuator_forcerange, speed > 0
        limits[self.all_u, 1] = left * np.where(forward, self.drive, self.brake)
        limits[self.all_u, 0] = -left * np.where(speed < 0, self.drive, self.brake)

    def advance(self, after_substep=None):
        """Physics for one control step, both robots following their held commands."""
        self._gains()
        for _ in range(RULES["substeps"]):
            self._limits()
            mujoco.mj_step(self.model, self.data)
            if after_substep:
                after_substep(self)

    def step(self, commands, after_substep=None):
        """commands[side]: a motor command from clean_command, or None to keep the last one.
        Returns None, or (losing sides, reason)."""
        assert self.result is None
        for side in range(2):
            if commands[side] is not None:
                self.held[side] = commands[side]
        self.advance(after_substep)
        self.steps += 1
        if self.data.warning.number[UNSTABLE].any():     # the physics broke down: a draw, nobody's fault
            self.result = ([0, 1], "physics fault")
            return self.result
        out, floored = [], []
        for side in range(2):
            if self.from_centre(side) > RULES["ring_radius"]:
                out.append(side)
            self.down[side] = self.down[side] + 1 if self.up(side) < RULES["down_up"] else 0
            if self.down[side] * CONTROL_DT >= RULES["down_seconds"] - 1e-9:
                floored.append(side)
        losers = sorted(set(out) | set(floored))
        if losers:
            self.result = (losers, "out of ring" if out else "knocked over")
        elif self.steps >= MAX_STEPS:
            a, b = self.from_centre(0), self.from_centre(1)
            self.result = ([0, 1] if abs(a - b) < RULES["tie"] else [int(b > a)], "time")
        return self.result

    def state_hash(self):
        h = hashlib.sha256()
        for a in (self.data.qpos, self.data.qvel):
            h.update(np.ascontiguousarray(a, dtype="<f8").tobytes())
        h.update(str(self.steps).encode())
        return h.hexdigest()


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
        sim_sha256=hashlib.sha256(Path(__file__).read_bytes()).hexdigest(),
        robot_sha256=hashlib.sha256((CHALLENGE / f"robot/{ACTIVE}.json").read_bytes()).hexdigest())
    info["hash"] = hashlib.sha256(json.dumps(info, sort_keys=True).encode()).hexdigest()
    return info
