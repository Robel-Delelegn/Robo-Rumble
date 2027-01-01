"""The one place that says which robot is used. Everything else reads ROBOT.

Motors are in the order of Unitree's SDK2: front right, front left, rear right, rear left,
and hip, thigh, calf in each leg. The robot itself is in the folder robot/ of this challenge.
"""
import json
from dataclasses import dataclass
from pathlib import Path

import mujoco
import numpy as np

CHALLENGE = Path(__file__).resolve().parents[2]      # challenges/01-robot-sumo
ROOT = CHALLENGE.parents[1]                          # the whole repository
ACTIVE = "go2"


@dataclass(frozen=True)
class Robot:
    name: str
    version: str
    source: str
    license: str
    xml: str
    base: str
    imu_site: str
    joints: list
    actuators: list
    feet: list
    torque_drive_nm: list           # most torque in the direction of motion
    torque_brake_nm: list           # most torque against the direction of motion
    speed_full_torque_rad_s: list   # up to this speed the full torque is available ...
    speed_max_rad_s: list           # ... and here none is left
    stand: list
    stand_height_m: float
    body_friction: float
    start_distance_m: float
    lidar: dict
    camera: dict
    tint_materials: list
    sparring: list
    sparring_kp: float
    sparring_kd: float
    sources: dict

    @property
    def motors(self):
        return len(self.joints)


ROBOT = Robot(**json.loads((CHALLENGE / f"robot/{ACTIVE}.json").read_text()))
STAND = np.array(ROBOT.stand)
_model = mujoco.MjModel.from_xml_path(str(CHALLENGE / ROBOT.xml))
JOINT_LOW, JOINT_HIGH = np.array([_model.joint(j).range for j in ROBOT.joints]).T.copy()
del _model

# The motor command, one row per motor, as in Unitree's MotorCmd message.
COMMAND = ("q", "dq", "tau", "kp", "kd")
STOP_Q, STOP_DQ = 2.146e9, 16000.0      # Unitree's values for "no position target" and "no speed target"
# Beyond these the torque limit decides anyway; they keep the arithmetic finite.
LARGEST = np.array([100.0, 1000.0, 1000.0, 1000.0, 50.0])


def command(q, kp, kd, dq=0.0, tau=0.0):
    """Motor command [motors, 5] from target angles; other values may be one number for all."""
    return np.stack(np.broadcast_arrays(np.asarray(q, np.float32), *(np.float32(x) for x in (dq, tau, kp, kd))), -1)


def clean_command(raw):
    """The command as the motors use it, or None if it is unusable (wrong size, not finite)."""
    a = np.asarray(raw, np.float32)
    if a.shape != (ROBOT.motors, len(COMMAND)) or not np.isfinite(a).all():
        return None
    a = a.copy()
    a[a[:, 0] >= STOP_Q, 3] = 0          # no position target: no stiffness
    a[a[:, 1] >= STOP_DQ, 4] = 0         # no speed target: no damping
    low = -LARGEST
    low[3:] = 0
    return np.clip(a, low, LARGEST).astype(np.float32)


# Standing still with the gains of Unitree's SDK2 stand example; used until a first valid command.
HOLD = command(STAND, 60.0, 5.0)
