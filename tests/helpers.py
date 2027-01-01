from sumo.robot import CHALLENGE

EXAMPLES = CHALLENGE / "examples"
YAML = "standard: rc2\nrobot_name: {name}\ncompetitor: Player A\nprogram: main.py\n"
# A minimal ROS 2 entry. {act} runs for every /lowstate and may change the command c; {extra} runs at the start.
NODE = '''
import os, sys, time, rclpy
from rclpy.node import Node
from sensor_msgs.msg import Imu, PointCloud2
from unitree_go.msg import Go2FrontVideoData, LowCmd, LowState
STAND = [0.0, 0.9, -1.8] * 4
rclpy.init()
node = Node("entry")
publisher = node.create_publisher(LowCmd, "/lowcmd", 10)
n = 0
def on_state(m):
    global n
    n += 1
    c = LowCmd()
    for i in range(12):
        c.motor_cmd[i].mode, c.motor_cmd[i].q, c.motor_cmd[i].kp, c.motor_cmd[i].kd = 1, STAND[i], 100.0, 2.0
{act}
    publisher.publish(c)
{extra}
node.create_subscription(LowState, "/lowstate", on_state, 10)
try: rclpy.spin(node)
except KeyboardInterrupt: pass
'''


def node(act="", extra=""):
    return NODE.replace("{act}", "\n".join("    " + x for x in act.splitlines())).replace("{extra}", extra)


def make(folder, code=None, yaml=None, name="Test"):
    folder.mkdir()
    (folder / "main.py").write_text(node() if code is None else code)
    (folder / "robot.yaml").write_text(YAML.format(name=name) if yaml is None else yaml)
    return folder


def quiet(*_):
    pass
