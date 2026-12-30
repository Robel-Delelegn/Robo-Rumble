"""The one place that says which robot is used. Everything else reads ROBOT.

To swap the robot: add robots/<name>.json and its model, then change ACTIVE.
The Python sparring robots and sumokit are written for the Go2 and would need replacing.
"""
import json
from dataclasses import dataclass
from pathlib import Path

import mujoco
import numpy as np

ROOT = Path(__file__).resolve().parent.parent
ACTIVE = "go2"


@dataclass(frozen=True)
class Robot:
    name: str
    source: str
    license: str
    xml: str
    base: str
    imu_site: str
    joints: list
    actuators: list
    torque_nm: list
    speed_rad_s: list
    kp: float
    kd: float
    stand: list
    stand_height_m: float
    feet: list
    body_friction: float
    start_distance_m: float
    tint_materials: list
    sparring: list

    @property
    def motors(self):
        return len(self.joints)


ROBOT = Robot(**json.loads((ROOT / f"robots/{ACTIVE}.json").read_text()))
STAND = np.array(ROBOT.stand)
_model = mujoco.MjModel.from_xml_path(str(ROOT / ROBOT.xml))
JOINT_LOW, JOINT_HIGH = np.array([_model.joint(j).range for j in ROBOT.joints]).T.copy()
del _model

N = ROBOT.motors
ON_BOARD, ARENA = "robot", "arena"
# Everything a model is told, in order: (name, size, unit, source, usual range, meaning).
# "robot": the real robot has this sensor. "arena": measured from outside, like a camera
# system above the ring would; a real Go2 does not know it by itself.
# Ring frame: origin at the ring centre, and YOU always start on the negative x side.
# Body frame: x ahead, y left, z up, fixed to your body. Heading frame: the same, but level.
OBSERVATION = [
    ("joint_pos", N, "rad", ON_BOARD, "joint range", "angle of each joint, in motor order"),
    ("joint_vel", N, "rad/s", ON_BOARD, "+-30", "speed of each joint, in motor order"),
    ("gyro", 3, "rad/s", ON_BOARD, "+-10", "IMU: turning speed, body frame"),
    ("accel", 3, "m/s^2", ON_BOARD, "+-50, short peaks above", "IMU: accelerometer, body frame; about (0, 0, 9.8) when standing"),
    ("gravity", 3, "", ON_BOARD, "-1 to 1", "IMU: direction of down, body frame; (0, 0, -1) when level"),
    ("last_action", N, "rad", ON_BOARD, "joint range", "your previous answer as it was applied; the standing pose at the start"),
    ("lin_vel", 3, "m/s", ARENA, "+-3", "your velocity, body frame"),
    ("pos", 3, "m", ARENA, "x, y: +-1.5; z: 0 to 0.4", "your body centre, ring frame; z is the height above the ring"),
    ("yaw", 1, "rad", ARENA, "-pi to pi", "your heading, ring frame"),
    ("ring_radius", 1, "m", ARENA, "1.5 down to 0", "current size of the legal ring"),
    ("opp_rel", 2, "m", ARENA, "+-3", "opponent's position seen from you: ahead, left (heading frame)"),
    ("opp_vel", 2, "m/s", ARENA, "+-3", "opponent's velocity over the ground: ahead, left (your heading frame)"),
    ("opp_height", 1, "m", ARENA, "0 to 0.4", "opponent's body centre above the ring"),
    ("opp_yaw", 1, "rad", ARENA, "-pi to pi", "opponent's heading minus yours; pi = facing you"),
    ("opp_up", 1, "", ARENA, "-1 to 1", "1 = opponent upright, 0 = on its side, -1 = on its back"),
    ("time", 1, "s", ARENA, "0 to 50", "time since the round started"),
]
OBS_SIZE = sum(o[1] for o in OBSERVATION)


def obs_slice(name):
    """Where an observation sits in the vector, for example obs[..., obs_slice("pos")]."""
    at = 0
    for o in OBSERVATION:
        if o[0] == name:
            return slice(at, at + o[1])
        at += o[1]
    raise KeyError(name)
