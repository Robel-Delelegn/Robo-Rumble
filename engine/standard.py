"""The published standard: robot, ring, limits and rules as one frozen, hashed document.

current() collects everything from the running code. standard/<name>.json is the frozen
copy: the release candidate until v1 is declared. `./play fight` only runs while both are identical.
"""
import hashlib
import json
import math
from functools import lru_cache

import mujoco

from sumo import sim
from sumo.robot import ACTIVE, CHALLENGE, HOLD, JOINT_HIGH, JOINT_LOW, LARGEST, ROBOT
from sumo.sensors import SENSORS

FOLDER = CHALLENGE / "standard"
NAME = "Robo-Rumble Standard"
CANDIDATE = "rc2"
GAME = CHALLENGE.relative_to(sim.ROOT).as_posix()
COVERED = [*(f"{GAME}/environment/sumo/{n}.py" for n in ("robot", "sim", "sensors")), "engine/ros.py", "engine/match.py", "engine/entry.py",
           "engine/ros2/cyclonedds.xml", "engine/ros2/env.sh", f"{GAME}/robot/{ACTIVE}.json", f"{GAME}/{ROBOT.xml}"]


class StandardError(Exception):
    """The code no longer matches the published standard."""


@lru_cache(maxsize=1)
def current():
    from . import entry, match, ros
    m, r = sim.build_model(), sim.RULES
    base = m.body(f"r0_{ROBOT.base}").id
    bodies = [b for b in range(m.nbody) if m.body_rootid[b] == base]
    round_ = lambda x: round(float(x), 6)
    q, dq, tau, kp, kd = (round_(x) for x in LARGEST)
    lidar, camera = ROBOT.lidar, ROBOT.camera
    spec = dict(
        robot=dict(
            name=ROBOT.name, version=ROBOT.version, source=ROBOT.source,
            total_mass_kg=round_(m.body_mass[bodies].sum()), motors=ROBOT.motors, body_friction=ROBOT.body_friction,
            foot_friction=round_(m.geom_friction[m.geom(f"r0_{ROBOT.feet[0]}").id][0])),
        motors=[dict(index=i, joint=j, low_rad=round_(lo), high_rad=round_(hi), stand_rad=st, torque_driving_nm=d,
                     torque_braking_nm=b, full_torque_up_to_rad_s=k, top_speed_rad_s=v)
                for i, (j, lo, hi, st, d, b, k, v) in enumerate(zip(
                    ROBOT.joints, JOINT_LOW, JOINT_HIGH, ROBOT.stand, ROBOT.torque_drive_nm, ROBOT.torque_brake_nm,
                    ROBOT.speed_full_torque_rad_s, ROBOT.speed_max_rad_s))],
        sensor_positions=dict(
            frame="metres from the centre of the body (base link): x ahead, y left, z up",
            body_imu=[round_(x) for x in m.site(f"r0_{ROBOT.imu_site}").pos],
            lidar=lidar["position"], lidar_turned_about_y_rad=lidar["pitch_rad"], front_camera=camera["position"],
            front_camera_width_of_view_deg=camera["width_view_deg"]),
        topics=[dict(topic=t, message=k, direction=d, rate=v) for t, k, d, v in (
            ("/lowstate", "unitree_go/msg/LowState", "you subscribe", SENSORS["tick"].rate),
            ("/utlidar/cloud", "sensor_msgs/msg/PointCloud2", "you subscribe", SENSORS["lidar_points"].rate),
            ("/utlidar/imu", "sensor_msgs/msg/Imu", "you subscribe", SENSORS["lidar_imu_gyroscope"].rate),
            ("/frontvideostream", "unitree_go/msg/Go2FrontVideoData", "you subscribe", SENSORS["camera_stamp"].rate),
            (ros.COMMAND_TOPIC, "unitree_go/msg/LowCmd", "you publish", "one for every /lowstate"))],
        fields=[dict(topic=t, reading=n, size=" x ".join(map(str, SENSORS[n].shape)), unit=SENSORS[n].unit,
                     meaning=SENSORS[n].meaning, noise=SENSORS[n].noise) for t in reversed(ros.TOPICS) for n in ros.TOPICS[t]],
        lidar=dict(model=lidar["model"], points_per_message_at_most=lidar["points_per_message"],
                   points_per_second=lidar["points_per_s"], turns_per_second=lidar["turns_per_s"],
                   sweeps_per_second=lidar["sweeps_per_s"], view_deg=lidar["view_deg"], range_m=lidar["range_m"]),
        camera=dict(sizes={k: f"{w} x {h}" for k, (w, h) in camera["sizes"].items()}, format=f"JPEG, quality {ros.JPEG_QUALITY}"),
        command=dict(
            motor_model="torque = tau + kp * (q - angle) + kd * (dq - speed), worked out again at every physics step and "
                        "then limited to the motor's torque, which fades to zero between the full-torque speed and the top speed",
            mode=f"{ros.MOTOR_ON} = motor on, anything else = off",
            accepted_range=f"q ±{q:g} rad, dq ±{dq:g} rad/s, tau ±{tau:g} Nm, kp 0 to {kp:g}, kd 0 to {kd:g}; values beyond "
                           "are cut to it. These ranges are ours, Unitree publishes none",
            no_target="q = 2.146e9 means no position target, dq = 16000 no speed target, as in Unitree's SDK",
            until_the_first_command=f"standing, kp {HOLD[0, 3]:g}, kd {HOLD[0, 4]:g}",
            invalid="a command with NaN or infinity counts as missed", motors_12_to_19="ignored", crc="not checked"),
        environment=dict(
            simulator=f"MuJoCo {mujoco.__version__}", timestep_s=r["timestep"],
            control_rate_hz=round_(1 / sim.CONTROL_DT), gravity_m_s2=round_(m.opt.gravity[2]),
            ring_radius_m=r["ring_radius"], ring_height_m=r["ring_height"],
            distance_from_centre_to_walls_m=r["wall_distance"], wall_height_m=r["wall_height"]),
        starts=dict(
            distance_from_centre_m=ROBOT.start_distance_m,
            positions=[dict(name=n, sideways_m=y, heading_deg=round_(math.degrees(h))) for n, y, h in sim.STARTS],
            random_variation=sim.JITTER, mirrored="both robots get the same start, turned by 180 degrees"),
        entry=dict(
            file="a folder, or a ZIP of it, with robot.yaml, your ROS 2 program and everything it loads",
            largest_zip_mb=entry.MAX_ZIP >> 20, largest_unpacked_mb=entry.MAX_UNPACKED >> 20, most_files=entry.MAX_FILES),
        robot_yaml=[dict(field=n, required="yes" if need else "no", most_characters=most, meaning=text)
                    for n, (need, most, text) in entry.FIELDS.items()],
        software=dict(ubuntu="24.04", ros=f"ROS 2 {ros.DISTRO.capitalize()} with Cyclone DDS", python="3.12",
                      packages=(sim.ROOT / "requirements.txt").read_text().split("# training")[0].split("\n", 1)[1].split(),
                      graphics_card="hidden from entries, models run on the processor"),
        limits=dict(
            from_start_to_first_command_s=match.START_LIMIT, first_command_of_a_round_s=match.FIRST_LIMIT,
            every_other_command_s=match.STEP_LIMIT, answering_time_per_round_s=match.ROUND_BUDGET,
            misses_in_a_row_to_be_out=match.MAX_MISSES),
        match=dict(
            rounds=match.ROUNDS, round_s=r["round_seconds"], winner="most rounds won",
            sudden_death_rounds_if_level=match.SUDDEN_DEATH, sides="swapped every round",
            loses="body centre outside the ring, knocked over, or the program failed",
            knocked_over=f"body tilted more than {math.degrees(math.acos(r['down_up'])):.0f} degrees for {r['down_seconds']} s",
            when_time_runs_out=f"the robot whose body centre is nearer the ring's centre wins; less than {r['tie']} m apart is a draw",
            draw="both lose in the same control step, or the physics breaks down"),
        model_sha256=sim.environment()["model_sha256"],
        files={f: hashlib.sha256((sim.ROOT / f).read_bytes()).hexdigest() for f in COVERED})
    return json.loads(json.dumps(spec))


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
                for k, v in d.items() if not (isinstance(v, list) and v and isinstance(v[0], (dict, str)))]

    def table(items):
        return [label(k) for k in items[0]], [[str(x) for x in i.values()] for i in items]
    two = ["", ""]
    return [
        ("Robot", two, pairs(spec["robot"])),
        ("Motors, in order", *table(spec["motors"])),
        ("Sensor positions", two, pairs(spec["sensor_positions"])),
        ("Topics", *table(spec["topics"])),
        ("What the topics contain", *table(spec["fields"])),
        ("Lidar", two, pairs(spec["lidar"])),
        ("Camera", two, pairs(spec["camera"])),
        ("Motor command", two, pairs(spec["command"])),
        ("Ring and physics", two, pairs(spec["environment"])),
        ("Starting positions", *table(spec["starts"]["positions"])),
        ("About the starts", two, pairs(spec["starts"])),
        ("Match", two, pairs(spec["match"])),
        ("Limits", two, pairs(spec["limits"])),
        ("Your entry", two, pairs(spec["entry"])),
        ("robot.yaml", *table(spec["robot_yaml"])),
        ("Software", two, [*pairs(spec["software"]), ("Python packages", ", ".join(spec["software"]["packages"]))]),
    ]


def markdown(name, spec):
    lines = [f"# {NAME}: {name}", "", "Written by `./play standard`; do not edit by hand.", ""]
    if name == CANDIDATE:
        lines += ["**Draft, not locked: do not train for the competition yet.** Fine for trying things out; "
                  "anything may still change until version 1.", ""]
    for title, header, rows in sections(spec):
        lines += [f"## {title}", "", f"| {' | '.join(header)} |", "|" + "---|" * len(header),
                  *(f"| {' | '.join(r)} |" for r in rows), ""]
    return "\n".join(lines)
