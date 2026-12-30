"""The published standard: robot, ring, limits and rules as one frozen, hashed document.

current() collects everything from the running code. standard/vN.json is the frozen copy.
Official matches only run while the two are identical.
"""
import hashlib
import json
import sys
from functools import lru_cache

import mujoco
import numpy as np

from . import kit, sim

FOLDER = sim.ROOT / "standard"
NAME = "Sumo Standard"
COVERED = ["sumo/sim.py", "sumo/kit.py", "sumo/match.py", "sumo/entry.py", "sumo/worker.py",
           "sumo/sandbox.py", "assets/unitree_go2/go2.xml"]


class StandardError(Exception):
    """The code no longer matches the published standard."""


@lru_cache(maxsize=1)
def current():
    from . import entry, match, sandbox
    m, r = sim.build_model(), sim.RULES
    base = m.body("r0_base").id
    bodies = [b for b in range(m.nbody) if m.body_rootid[b] == base]
    act = [m.actuator(f"r0_{leg}_{part}").id for leg in ("FL", "FR", "RL", "RR")
           for part in ("hip", "thigh", "calf")]
    joints = [f"{leg}_{part}" for leg in ("FL", "FR", "RL", "RR") for part in ("hip", "thigh", "calf")]
    round_ = lambda x: round(float(x), 6)
    foot = m.geom("r0_FL").id
    spec = dict(
        robot=dict(
            model="Unitree Go2, MuJoCo Menagerie commit 0b8773ab17a2472e819ac366cd9f73d4df352435",
            total_mass_kg=round_(m.body_mass[bodies].sum()),
            body_masses_kg={m.body(b).name[3:]: round_(m.body_mass[b]) for b in bodies},
            joint_order=joints,
            joint_low_rad=[round_(x) for x in kit.JOINT_LOW],
            joint_high_rad=[round_(x) for x in kit.JOINT_HIGH],
            torque_limit_nm=[round_(m.actuator_forcerange[a][1]) for a in act],
            gain_kp=round_(m.actuator_gainprm[act[0]][0]), gain_kd=round_(-m.actuator_biasprm[act[0]][2]),
            body_friction=round_(r["body_friction"]), foot_friction=round_(m.geom_friction[foot][0])),
        environment=dict(
            simulator=f"MuJoCo {mujoco.__version__}", timestep_s=round_(m.opt.timestep),
            control_rate_hz=round_(1 / sim.CONTROL_DT), gravity_m_s2=round_(m.opt.gravity[2]),
            ring_radius_m=r["ring_radius"], ring_height_m=r["ring_height"],
            shrink_start_s=r["shrink_start"], shrink_end_s=r["shrink_end"],
            start_distance_from_centre_m=r["start_x"], start_variation=(
                "distance +-0.1 m, sideways +-0.2 m, heading +-0.25 rad, joints +-0.03 rad; "
                "the same for both robots, turned by 180 degrees")),
        observation=[dict(name=n, size=k, meaning=OBS_MEANING[n]) for n, k in kit.OBS_LAYOUT],
        action="12 target joint angles in rad, in joint_order; clamped to the joint range",
        limits=dict(
            load_s=match.START_LIMIT, reset_s=match.RESET_LIMIT, act_s=match.STEP_LIMIT,
            act_total_per_round_s=match.ROUND_BUDGET, misses_in_a_row_to_forfeit=match.MAX_MISSES,
            printed_bytes_kept=match.LOG_KEEP, printed_bytes_allowed=match.LOG_MAX,
            **sandbox.LIMITS),
        entry=dict(
            files="manifest.json (name, author) and controller.py with a class Controller",
            max_files=entry.MAX_FILES, max_unpacked_mb=entry.MAX_BYTES >> 20,
            python=f"{sys.version_info.major}.{sys.version_info.minor}",
            packages=["Python standard library", f"numpy {np.__version__}", "sumokit (sumo/kit.py)"],
            isolation="no network, read-only files, own files only, small writable /tmp"),
        match=dict(
            wins_needed=match.WINS, max_rounds=match.MAX_ROUNDS, sides="swapped every round",
            knocked_over=f"tilted so that up < {r['down_up']} (60 degrees) for {r['down_seconds']} s",
            loses="body centre outside the legal ring, knocked over, or forfeit",
            draw="both lose in the same control step"),
        model_sha256=sim.environment()["model_sha256"],
        files={f: hashlib.sha256((sim.ROOT / f).read_bytes()).hexdigest() for f in COVERED})
    return json.loads(json.dumps(spec))


OBS_MEANING = dict(
    joint_pos="joint angles, rad", joint_vel="joint speeds, rad/s",
    gyro="IMU angular velocity, body frame, rad/s", accel="IMU accelerometer, body frame, m/s^2",
    gravity="direction of down, body frame; (0, 0, -1) when level", lin_vel="own velocity, body frame, m/s",
    pos="own body centre, ring frame, m; z is height above the ring", yaw="own heading, ring frame, rad",
    ring_radius="current legal radius, m", opp_rel="opponent position from you: ahead, left, m",
    opp_height="opponent body centre above the ring, m", opp_yaw="opponent heading minus yours, rad",
    opp_up="1 = opponent upright, 0 = on its side, -1 = on its back", time="seconds since the round started")


def digest(spec):
    return hashlib.sha256(json.dumps(spec, sort_keys=True).encode()).hexdigest()


def latest():
    """(version, frozen spec) of the newest declared standard."""
    versions = sorted(int(p.stem[1:]) for p in FOLDER.glob("v*.json"))
    if not versions:
        raise StandardError("no standard has been declared")
    return versions[-1], json.loads((FOLDER / f"v{versions[-1]}.json").read_text())


def _differences(a, b, path=""):
    if isinstance(a, dict) and isinstance(b, dict):
        return [d for k in sorted(a.keys() | b.keys()) for d in _differences(a.get(k), b.get(k), f"{path}{k}: ")]
    return [] if a == b else [path.rstrip(": ")]


def require():
    """The version and hash official matches run under. Raises if the code has changed."""
    version, frozen = latest()
    changed = _differences(frozen, current())
    if changed:
        raise StandardError(f"{NAME} v{version} no longer matches the code. Changed: {'; '.join(changed)}. "
                            f"Undo the change, or declare a new version with: ./play standard declare")
    return dict(name=f"{NAME} v{version}", version=version, hash=digest(frozen), official=True)


def stamp():
    """Like require(), but marks changed code as unofficial instead of refusing."""
    try:
        return require()
    except StandardError:
        return dict(name="modified, unofficial", version=None, hash=digest(current()), official=False)


def declare():
    """Freeze the current code as the next version. Old versions stay as they are."""
    try:
        version, frozen = latest()
        if frozen == current():
            raise StandardError(f"nothing changed since v{version}")
    except FileNotFoundError:
        version = 0
    except StandardError as e:
        if "declared" not in str(e):
            raise
        version = 0
    FOLDER.mkdir(exist_ok=True)
    version += 1
    (FOLDER / f"v{version}.json").write_text(json.dumps(current(), indent=1) + "\n")
    (FOLDER / f"v{version}.md").write_text(markdown(version, current()))
    return version


def sections(spec):
    """[(title, [(left, right)])] for both the Markdown file and the web page."""
    def words(key):
        for unit in ("m_s2", "kg", "nm", "rad", "hz", "mb", "percent", "s", "m"):
            if key.endswith("_" + unit):
                nice = dict(m_s2="m/s²", nm="Nm", hz="Hz", mb="MB", percent="% of one core").get(unit, unit)
                return f"{key[:-len(unit) - 1].replace('_', ' ')} ({nice})"
        return key.replace("_", " ")

    def text(v):
        if isinstance(v, dict):
            return ", ".join(f"{k} {x}" for k, x in v.items())
        return ", ".join(map(str, v)) if isinstance(v, list) else str(v)

    out = [(title, [(words(k).capitalize(), text(v)) for k, v in spec[key].items()])
           for title, key in (("Robot", "robot"), ("Environment", "environment"), ("Entry", "entry"),
                              ("Time and compute limits", "limits"), ("Match", "match"))]
    out.insert(2, ("Observation, in order", [(f"{o['name']} ({o['size']})", o["meaning"]) for o in spec["observation"]]))
    out.insert(3, ("Action", [("act() returns", spec["action"])]))
    out.append(("Fingerprints (SHA-256)", [("compiled model", spec["model_sha256"]), *spec["files"].items()]))
    return out


def markdown(version, spec):
    lines = [f"# {NAME} v{version}", "",
             "Every official match runs under exactly these rules. Written by the code; do not edit.", "",
             f"Hash: `{digest(spec)}`", ""]
    for title, rows in sections(spec):
        lines += [f"## {title}", "", "| | |", "|---|---|", *(f"| {a} | {b} |" for a, b in rows), ""]
    return "\n".join(lines)
