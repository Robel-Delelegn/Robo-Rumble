"""The one place that says which robot is used. Everything else reads ROBOT.

To swap the robot: add robots/<name>.json and its model, then change ACTIVE.
The Python sparring robots and sumokit are written for the Go2 and need replacing with it.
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
    status: str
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
# Everything a controller is told, in order. "Ring frame": origin at the ring centre, and
# YOU always start on the negative x side, whichever side of the ring you are on.
OBS_LAYOUT = [
    ("joint_pos", N, "joint angles, rad"),
    ("joint_vel", N, "joint speeds, rad/s"),
    ("gyro", 3, "IMU angular velocity, body frame, rad/s"),
    ("accel", 3, "IMU accelerometer, body frame, m/s^2"),
    ("gravity", 3, "direction of down in the body frame; (0, 0, -1) when level"),
    ("lin_vel", 3, "own velocity, body frame, m/s"),
    ("pos", 3, "own body centre, ring frame, m; z is the height above the ring"),
    ("yaw", 1, "own heading, ring frame, rad"),
    ("ring_radius", 1, "current legal radius, m"),
    ("opp_rel", 2, "opponent position seen from you: ahead, left, m"),
    ("opp_height", 1, "opponent body centre above the ring, m"),
    ("opp_yaw", 1, "opponent heading minus yours, rad (pi = facing you)"),
    ("opp_up", 1, "1 = opponent upright, 0 = on its side, -1 = on its back"),
    ("time", 1, "seconds since the round started"),
]
OBS_SIZE = sum(n for _, n, _ in OBS_LAYOUT)
