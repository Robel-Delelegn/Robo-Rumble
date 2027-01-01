"""The smallest entry: for every /lowstate, publish one /lowcmd. This one just keeps standing."""
import rclpy
from rclpy.executors import ExternalShutdownException
from rclpy.node import Node
from unitree_go.msg import LowCmd, LowState

STAND = [0.0, 0.9, -1.8] * 4                    # hip, thigh, calf of the four legs, in rad

rclpy.init()
node = Node("starter")
publisher = node.create_publisher(LowCmd, "/lowcmd", 10)


def on_state(state):
    if state.tick == 0:
        print("a new round")                    # reset your memory here

    # Your control goes here. The sensors: state.motor_state[0..11], state.imu_state, state.foot_force
    angles = STAND

    command = LowCmd()
    for motor, angle in zip(command.motor_cmd, angles):
        motor.mode, motor.q, motor.kp, motor.kd = 1, angle, 100.0, 2.0
    publisher.publish(command)


node.create_subscription(LowState, "/lowstate", on_state, 10)
try:
    rclpy.spin(node)
except (KeyboardInterrupt, ExternalShutdownException):     # the match is over
    pass
