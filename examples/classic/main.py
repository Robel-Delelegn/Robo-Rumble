"""An ordinary ROS 2 node: listens to the robot's topics, answers every /lowstate with one /lowcmd."""
import numpy as np
import rclpy
from rclpy.executors import ExternalShutdownException
from rclpy.node import Node
from sensor_msgs.msg import PointCloud2
from unitree_go.msg import LowCmd, LowState

from fighter import Fighter


class Classic(Node):
    def __init__(self):
        super().__init__("classic")
        self.fighter = Fighter()
        self.last_tick = -1
        self.points = None          # the latest cloud, until it has been used
        self.command = LowCmd()
        self.publisher = self.create_publisher(LowCmd, "/lowcmd", 10)
        self.create_subscription(PointCloud2, "/utlidar/cloud", self.on_cloud, 10)
        # /lowstate last: if a cloud and a /lowstate wait together, ROS then handles the cloud first.
        self.create_subscription(LowState, "/lowstate", self.on_state, 10)

    def on_cloud(self, message):
        # Fields can sit anywhere inside a point, so look the places up by name.
        place = {f.name: f.offset for f in message.fields}
        kind = np.dtype(dict(names=["x", "y", "z"], formats=["<f4"] * 3, offsets=[place[n] for n in "xyz"],
                             itemsize=message.point_step))
        p = np.frombuffer(message.data, kind)
        self.points = np.stack([p["x"], p["y"], p["z"]], 1)

    def on_state(self, message):
        if message.tick <= self.last_tick:
            self.fighter = Fighter()        # the clock went back to 0: a new round
        self.last_tick = message.tick
        motors, imu = message.motor_state[:12], message.imu_state
        angles, kp, kd = self.fighter.step(
            message.tick / 1000, np.array([m.q for m in motors]), np.array([m.dq for m in motors]),
            np.array(imu.rpy), np.array(imu.gyroscope), self.points)
        self.points = None
        for motor, angle in zip(self.command.motor_cmd, angles):
            motor.mode, motor.q, motor.dq, motor.tau, motor.kp, motor.kd = 1, float(angle), 0.0, 0.0, kp, kd
        self.publisher.publish(self.command)


rclpy.init()
try:
    rclpy.spin(Classic())
except (KeyboardInterrupt, ExternalShutdownException):
    pass
