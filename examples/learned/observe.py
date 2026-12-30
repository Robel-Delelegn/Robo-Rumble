"""Turns raw sensor readings into the numbers the network gets. Training and the match use this
same file, so the network sees the same thing in both. Plain numpy."""
import math

import numpy as np

STAND = np.array([0.0, 0.9, -1.8] * 4, np.float32)
LIDAR_POSITION, LIDAR_PITCH = np.array([0.28945, 0.0, -0.046825]), 2.8782
MOUNT = np.array([[math.cos(LIDAR_PITCH), 0, math.sin(LIDAR_PITCH)], [0, 1, 0],
                  [-math.sin(LIDAR_PITCH), 0, math.cos(LIDAR_PITCH)]])
SECTORS, FAR = 24, 3.0
SIZE = 12 + 12 + 2 + 3 + 12 + 2 + 1 + 2 * SECTORS
BEAT = 2.2                              # steps per second: a clock the network can walk to
KP, KD, REACH = 150.0, 1.5, 0.5         # motor gains, and how far an output of 1 moves a joint (rad)
SENSORS = ("tick", "motor_q", "motor_dq", "imu_rpy", "imu_gyroscope", "lidar_points", "lidar_stamp")


class Observer:
    """Make a new one at the start of every round."""

    def __init__(self):
        self.tilt, self.last = None, np.zeros(12, np.float32)
        self.lidar = np.ones(2 * SECTORS, np.float32)
        self.age = 0.0

    def __call__(self, now, q, dq, rpy, gyro, points):
        """points: a new cloud [n, 3], or None. Returns SIZE numbers."""
        rpy, gyro = np.asarray(rpy, float), np.asarray(gyro, float)
        if self.tilt is None:
            self.tilt = rpy[:2].copy()
        self.tilt += 0.02 * gyro[:2]
        self.tilt += 0.08 * ((rpy[:2] - self.tilt + math.pi) % (2 * math.pi) - math.pi)
        self.age += 0.02
        if points is not None:
            self.look(points)
            self.age = 0.0
        beat = 2 * math.pi * BEAT * now
        return np.concatenate([q - STAND, 0.05 * np.asarray(dq), self.tilt, 0.25 * gyro, self.last,
                               [math.sin(beat), math.cos(beat), 5 * self.age], self.lidar]).astype(np.float32)

    def look(self, points):
        """For 24 directions: how near is something that stands on the ring, and how near is the drop."""
        cr, sr, cp, sp = *(f(self.tilt[0]) for f in (math.cos, math.sin)), *(f(self.tilt[1]) for f in (math.cos, math.sin))
        level = np.array([[cp, sp * sr, sp * cr], [0, cr, -sr], [-sp, cp * sr, cp * cr]])
        body = points @ MOUNT.T + LIDAR_POSITION
        p = body[(np.abs(body[:, 0]) > 0.45) | (np.abs(body[:, 1]) > 0.28)] @ level.T
        far = np.hypot(p[:, 0], p[:, 1])
        under = p[(far < 1.0) & (p[:, 2] < -0.05) & (p[:, 2] > -0.5), 2]
        ring = np.median(under) if len(under) > 20 else -0.27
        sector = ((np.arctan2(p[:, 1], p[:, 0]) / (2 * math.pi) + 0.5) * SECTORS).astype(int) % SECTORS
        out = np.full((2, SECTORS), FAR)
        for row, chosen in enumerate(((p[:, 2] > ring + 0.06) & (far < FAR), (p[:, 2] < ring - 0.12) & (far < FAR))):
            np.minimum.at(out[row], sector[chosen], far[chosen])
        self.lidar = (out.ravel() / FAR).astype(np.float32)

    def angles(self, output):
        """Network output (12 numbers) -> joint angles for the motors."""
        self.last = np.clip(np.asarray(output, np.float32), -4, 4)
        return STAND + REACH * self.last
