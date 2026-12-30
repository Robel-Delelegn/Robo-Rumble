"""The published standard: robot, ring, limits and rules as one frozen, hashed document.

current() collects everything from the running code. standard/<name>.json is the frozen
copy: the release candidate until v1 is declared. `./play fight` only runs while both are identical.
"""
import hashlib
import json
import math
from functools import lru_cache
from importlib import metadata

import mujoco

from . import sim
from .robot import ACTIVE, JOINT_HIGH, JOINT_LOW, OBSERVATION, OBS_SIZE, ROBOT

FOLDER = sim.ROOT / "standard"
NAME = "Robo-Rumble Standard"
CANDIDATE = "rc1"
COVERED = ["sumo/robot.py", "sumo/sim.py", "sumo/match.py", "sumo/entry.py", "sumo/model_worker.py",
           "sumo/sandbox.py", "sumo/box.py", f"robots/{ACTIVE}.json", ROBOT.xml]


class StandardError(Exception):
    """The code no longer matches the published standard."""


@lru_cache(maxsize=1)
def current():
    from . import entry, match, sandbox
    m, r = sim.build_model(), sim.RULES
    base = m.body(f"r0_{ROBOT.base}").id
    bodies = [b for b in range(m.nbody) if m.body_rootid[b] == base]
    round_ = lambda x: round(float(x), 6)
    spec = dict(
        robot=dict(
            name=ROBOT.name, source=ROBOT.source,
            total_mass_kg=round_(m.body_mass[bodies].sum()), motors=ROBOT.motors,
            position_gain_kp=ROBOT.kp, damping_gain_kd=ROBOT.kd,
            body_friction=ROBOT.body_friction,
            foot_friction=round_(m.geom_friction[m.geom(f"r0_{ROBOT.feet[0]}").id][0])),
        motors=[dict(joint=j, low_rad=round_(lo), high_rad=round_(hi), stand_rad=st, torque_nm=t, speed_rad_s=v)
                for j, lo, hi, st, t, v in zip(ROBOT.joints, JOINT_LOW, JOINT_HIGH, ROBOT.stand,
                                               ROBOT.torque_nm, ROBOT.speed_rad_s)],
        motor_model=(f"torque = kp * (target - angle) - kd * speed, limited to the motor's torque. In the last "
                     f"{r['speed_taper']:.0%} before top speed the torque in the direction of motion fades to zero."),
        environment=dict(
            simulator=f"MuJoCo {mujoco.__version__}", timestep_s=r["timestep"],
            control_rate_hz=round_(1 / sim.CONTROL_DT), gravity_m_s2=round_(m.opt.gravity[2]),
            ring_radius_m=r["ring_radius"], ring_height_m=r["ring_height"],
            shrink_start_s=r["shrink_start"], shrink_end_s=r["shrink_end"]),
        starts=dict(
            distance_from_centre_m=ROBOT.start_distance_m,
            positions=[dict(name=n, sideways_m=y, heading_deg=round_(math.degrees(h))) for n, y, h in sim.STARTS],
            random_variation=sim.JITTER, mirrored="both robots get the same start, turned by 180 degrees"),
        observation=_observation(),
        observation_noise="none, and no delay: the values are exact, from the moment before your answer is used",
        model=dict(
            input=f"obs: float32 [1, {OBS_SIZE}]", output=f"action: float32 [1, {ROBOT.motors}]",
            action_meaning="target angle of each joint in rad, in motor order; clipped to the joint range",
            action_example="stand still = " + ", ".join(map(str, ROBOT.stand[:3])) + " for every leg",
            optional_memory=f"state_in / state_out: float32 [1, S], S up to {match.MAX_STATE}; zero at the start of each round",
            runtime=f"ONNX Runtime {metadata.version('onnxruntime')}, processor only, one thread",
            opset=f"{match.OPSET[0]} to {match.OPSET[1]}",
            operators="standard ONNX operators only, no custom operators, no external data files",
            normalization="put any scaling inside the model; the platform sends and expects plain units"),
        entry=dict(
            file="one .onnx file with the weights inside",
            metadata=f"{match.STANDARD_KEY} = the name of this standard (the export tool writes it)",
            max_model_mb=entry.MAX_MODEL >> 20,
            isolation="no network, no other files, no access to the opponent"),
        limits=dict(
            load_s=match.START_LIMIT, one_step_s=match.STEP_LIMIT, all_steps_of_a_round_s=match.ROUND_BUDGET,
            misses_in_a_row_to_forfeit=match.MAX_MISSES, memory_mb=sandbox.LIMITS["memory_mb"],
            processor_percent=sandbox.LIMITS["cpu_percent"]),
        match=dict(
            rounds=match.ROUNDS, winner="most rounds won", sudden_death_rounds_if_level=match.SUDDEN_DEATH,
            sides="swapped every round", loses="body centre outside the legal ring, knocked over, or forfeit",
            knocked_over=f"tilted more than 60 degrees for {r['down_seconds']} s",
            draw="both lose in the same control step, or the physics breaks down"),
        model_sha256=sim.environment()["model_sha256"],
        files={f: hashlib.sha256((sim.ROOT / f).read_bytes()).hexdigest() for f in COVERED})
    return json.loads(json.dumps(spec))


def _observation():
    out, at = [], 0
    for name, size, unit, source, usual, meaning in OBSERVATION:
        out.append(dict(index=str(at) if size == 1 else f"{at}-{at + size - 1}", name=name, unit=unit or "-",
                        source=source, usual_range=usual, meaning=meaning))
        at += size
    return out


def digest(spec):
    return hashlib.sha256(json.dumps(spec, sort_keys=True).encode()).hexdigest()


def latest():
    """(name, frozen spec): the newest declared version, or the release candidate if there is none yet."""
    versions = sorted(int(p.stem[1:]) for p in FOLDER.glob("v*.json"))
    name = f"v{versions[-1]}" if versions else CANDIDATE
    path = FOLDER / f"{name}.json"
    if not path.exists():
        raise StandardError("there is no standard yet; write one with: ./play standard update")
    return name, json.loads(path.read_text())


def _differences(a, b, path=""):
    if isinstance(a, dict) and isinstance(b, dict):
        return [d for k in sorted(a.keys() | b.keys()) for d in _differences(a.get(k), b.get(k), f"{path}{k}: ")]
    return [] if a == b else [path.rstrip(": ")]


def require():
    """The standard official matches run under. Raises if the code has changed."""
    name, frozen = latest()
    changed = _differences(frozen, current())
    if changed:
        raise StandardError(f"{NAME} {name} no longer matches the code. Changed: {'; '.join(changed)}. "
                            "Undo the change, or run ./play standard update (while it is a candidate) "
                            "or ./play standard declare (a new version)")
    return dict(name=name, hash=digest(frozen), official=True)


def stamp():
    """Like require(), but marks changed code as unofficial instead of refusing."""
    try:
        return require()
    except StandardError:
        return dict(name="modified", hash=digest(current()), official=False)


def write(name):
    FOLDER.mkdir(exist_ok=True)
    (FOLDER / f"{name}.json").write_text(json.dumps(current(), indent=1) + "\n")
    (FOLDER / f"{name}.md").write_text(markdown(name, current()))
    return name


def update():
    if list(FOLDER.glob("v*.json")):
        raise StandardError("a version has been declared, so the candidate is closed; declare the next version")
    return write(CANDIDATE)


def declare():
    """Freeze the current code as the next version. Declared versions never change."""
    versions = sorted(int(p.stem[1:]) for p in FOLDER.glob("v*.json"))
    if versions and latest()[1] == current():
        raise StandardError(f"nothing changed since v{versions[-1]}")
    return write(f"v{(versions or [0])[-1] + 1}")


UNITS = dict(m_s2="m/s²", rad_s="rad/s", kg="kg", nm="Nm", rad="rad", deg="degrees", hz="Hz", mb="MB", s="s", m="m")


def label(key):
    for unit, nice in UNITS.items():
        if key.endswith("_" + unit):
            return f"{key[:-len(unit) - 1].replace('_', ' ').capitalize()} ({nice})"
    return key.replace("_", " ").capitalize()


def sections(spec):
    """[(title, header, rows)] for both the Markdown file and the web page."""
    def pairs(d):
        return [(label(k), ", ".join(f"{a} {b}" for a, b in v.items()) if isinstance(v, dict) else str(v))
                for k, v in d.items() if not isinstance(v, list)]

    def table(items):
        return [label(k) for k in items[0]], [[str(x) for x in i.values()] for i in items]
    two = ["", ""]
    return [
        ("Robot", two, pairs(spec["robot"]) + [("Motor model", spec["motor_model"])]),
        ("Motors, in order", *table(spec["motors"])),
        ("What your model receives (obs), in order", *table(spec["observation"])),
        ("About the observation", two, [
            ("Source", "robot: a real Go2 has this sensor. arena: measured from outside; a real Go2 does not know it"),
            ("Ring frame", "origin at the ring centre; you always start on the negative x side, whichever side you are on"),
            ("Body frame", "x ahead, y left, z up, fixed to the body. Heading frame: the same, but kept level"),
            ("Noise and delay", spec["observation_noise"])]),
        ("Your model's input and output", two, pairs(spec["model"])),
        ("Your file", two, pairs(spec["entry"])),
        ("Limits", two, pairs(spec["limits"])),
        ("Ring and physics", two, pairs(spec["environment"])),
        ("Starting positions", *table(spec["starts"]["positions"])),
        ("About the starts", two, pairs(spec["starts"])),
        ("Match", two, pairs(spec["match"])),
    ]


def markdown(name, spec):
    lines = [f"# {NAME}: {name}", "", "Written by `./play standard`; do not edit by hand.", ""]
    if name == CANDIDATE:
        lines += ["**This is a release candidate and may still change.** Fine for trying out training; "
                  "wait for v1 before training your final model.", ""]
    for title, header, rows in sections(spec):
        lines += [f"## {title}", "", f"| {' | '.join(header)} |", "|" + "---|" * len(header),
                  *(f"| {' | '.join(r)} |" for r in rows), ""]
    return "\n".join(lines)
