"""An ordinary ROS 2 node that runs a trained network, loaded from this folder."""
from pathlib import Path

import numpy as np
import onnxruntime
import rclpy
from rclpy.node import Node
from sensor_msgs.msg import PointCloud2
from unitree_go.msg import LowCmd, LowState

from observe import KD, KP, Observer


class Learned(Node):
    def __init__(self):
        super().__init__("learned")
        options = onnxruntime.SessionOptions()
        options.intra_op_num_threads = 1        # a small network is fastest on one thread
        self.network = onnxruntime.InferenceSession(str(Path(__file__).parent / "model.onnx"), options,
                                                    providers=["CPUExecutionProvider"])
        self.observer, self.last_tick, self.points = Observer(), -1, None
        self.command = LowCmd()
        self.publisher = self.create_publisher(LowCmd, "/lowcmd", 10)
        self.create_subscription(PointCloud2, "/utlidar/cloud", self.on_cloud, 10)
        # /lowstate last: if a cloud and a /lowstate wait together, ROS then handles the cloud first.
        self.create_subscription(LowState, "/lowstate", self.on_state, 10)

    def on_cloud(self, message):
        place = {f.name: f.offset for f in message.fields}
        kind = np.dtype(dict(names=["x", "y", "z"], formats=["<f4"] * 3, offsets=[place[n] for n in "xyz"],
                             itemsize=message.point_step))
        p = np.frombuffer(message.data, kind)
        self.points = np.stack([p["x"], p["y"], p["z"]], 1)

    def on_state(self, message):
        if message.tick <= self.last_tick:
            self.observer = Observer()          # the clock went back to 0: a new round
        self.last_tick = message.tick
        motors, imu = message.motor_state[:12], message.imu_state
        seen = self.observer(message.tick / 1000, np.array([m.q for m in motors], np.float32),
                             np.array([m.dq for m in motors], np.float32), imu.rpy, imu.gyroscope, self.points)
        self.points = None
        output = self.network.run(None, {"obs": seen[None]})[0][0]
        for motor, angle in zip(self.command.motor_cmd, self.observer.angles(output)):
            motor.mode, motor.q, motor.dq, motor.tau, motor.kp, motor.kd = 1, float(angle), 0.0, 0.0, KP, KD
        self.publisher.publish(self.command)


rclpy.init()
try:
    rclpy.spin(Learned())
except KeyboardInterrupt:
    pass
