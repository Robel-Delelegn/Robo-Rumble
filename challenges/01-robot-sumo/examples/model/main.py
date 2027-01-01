"""Shows how to load a model from your own folder and run it. The model only stands: it was never trained."""
from pathlib import Path

import numpy as np
import onnxruntime
import rclpy
from rclpy.executors import ExternalShutdownException
from rclpy.node import Node
from unitree_go.msg import LowCmd, LowState

options = onnxruntime.SessionOptions()
options.intra_op_num_threads = 1                # a small network is fastest on one thread
network = onnxruntime.InferenceSession(Path(__file__).parent / "model.onnx", options, providers=["CPUExecutionProvider"])

rclpy.init()
node = Node("model")
publisher = node.create_publisher(LowCmd, "/lowcmd", 10)


def on_state(state):
    motors = state.motor_state[:12]
    readings = np.array([[m.q for m in motors] + [m.dq for m in motors]], np.float32)       # what this network gets
    angles = network.run(None, {"readings": readings})[0][0]                                # what it answers
    command = LowCmd()
    for motor, angle in zip(command.motor_cmd, angles):
        motor.mode, motor.q, motor.kp, motor.kd = 1, float(angle), 100.0, 2.0
    publisher.publish(command)


node.create_subscription(LowState, "/lowstate", on_state, 10)
try:
    rclpy.spin(node)
except (KeyboardInterrupt, ExternalShutdownException):
    pass
