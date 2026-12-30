"""The ROS 2 side of a match: every robot gets the topics of a real Unitree Go2.

Each robot has its own ROS domain, so both use the same topic names and never see each other.
The settings in ros/env.sh keep all of it on this computer.

One control step, for one robot:
  1. the camera and lidar topics, if they have something new, then /utlidar/imu
  2. /lowstate, always last
  3. wait for the first /lowcmd sent after that. If none comes in time, the last command stays.
A program that does not listen to /lowstate is waited for whenever a topic it does listen to is new.
A topic nobody listens to is never computed.
"""
import array
import fcntl
import os
import tempfile
import time

import numpy as np

from .robot import ROBOT, clean_command
from .sensors import SENSORS

# topic -> the readings of sensors.py it carries
TOPICS = {
    "/frontvideostream": ("camera_720p", "camera_360p", "camera_180p", "camera_stamp"),
    "/utlidar/cloud": ("lidar_points", "lidar_stamp"),
    "/utlidar/imu": ("lidar_imu_gyroscope", "lidar_imu_accelerometer"),
    "/lowstate": tuple(n for n in SENSORS if n.startswith(("motor_", "imu_")) or n in ("tick", "foot_force")),
}
COMMAND_TOPIC = "/lowcmd"
DISTRO = "jazzy"
DOMAINS = range(20, 100, 2)       # pairs of ROS domains; every running match takes one pair
JPEG_QUALITY = 95
GAP = 0.0005                      # s between a new picture or cloud and /lowstate, so that it is handled first
MOTOR_ON = 1                      # MotorCmd.mode: 1 = on, anything else = off, as on the real motors
POINT = np.dtype(dict(names=["x", "y", "z", "intensity", "ring", "time"], itemsize=32,
                      formats=["<f4", "<f4", "<f4", "<f4", "<u2", "<f4"], offsets=[0, 4, 8, 16, 20, 24]))


class RosError(Exception):
    """ROS 2 is not ready on this computer; the message says what to do."""


def require():
    """Import ROS 2, or explain what is missing."""
    try:
        import rclpy  # noqa: F401
        import unitree_go.msg  # noqa: F401
    except ImportError as e:
        raise RosError(f"ROS 2 {DISTRO.capitalize()} or Unitree's messages are missing ({e}). Run ./setup.sh once, "
                       "and start everything through ./play") from None
    if os.environ.get("RMW_IMPLEMENTATION") != "rmw_cyclonedds_cpp" or "cyclonedds.xml" not in os.environ.get("CYCLONEDDS_URI", ""):
        raise RosError("the ROS 2 settings for matches are not loaded; start everything through ./play")


class Domains:
    """Two ROS domains that no other match on this computer is using."""

    def __init__(self):
        folder = os.path.join(tempfile.gettempdir(), f"robo_rumble_{os.getuid()}")
        os.makedirs(folder, mode=0o700, exist_ok=True)
        for first in DOMAINS:
            self.file = open(os.path.join(folder, f"domains_{first}"), "w")
            try:
                fcntl.flock(self.file, fcntl.LOCK_EX | fcntl.LOCK_NB)
                self.pair = (first, first + 1)
                return
            except OSError:
                self.file.close()
        raise RosError("too many matches are running at the same time")

    def close(self):
        self.file.close()


def _stamp(message, seconds):
    message.header.stamp.sec, message.header.stamp.nanosec = divmod(round(seconds * 1e9), 1_000_000_000)


def fill_low_state(m, r):
    """Write the readings into a LowState message."""
    lists = [r[n].tolist() for n in ("motor_q", "motor_dq", "motor_ddq", "motor_tau_est")]
    for motor, q, dq, ddq, tau in zip(m.motor_state, *lists):
        motor.mode, motor.q, motor.dq, motor.ddq, motor.tau_est = MOTOR_ON, q, dq, ddq, tau
    imu = m.imu_state
    imu.quaternion, imu.rpy = r["imu_quaternion"], r["imu_rpy"]
    imu.gyroscope, imu.accelerometer = r["imu_gyroscope"], r["imu_accelerometer"]
    m.foot_force = np.clip(np.rint(r["foot_force"]), -32768, 32767).astype(np.int16)
    m.tick = int(r["tick"][0])


def cloud_message(r):
    from sensor_msgs.msg import PointCloud2, PointField
    points = r["lidar_points"]
    points = points[points[:, :3].any(1)]
    data = np.zeros(len(points), POINT)
    for i, name in enumerate(("x", "y", "z", "time")):
        data[name] = points[:, i]
    m = PointCloud2(height=1, width=len(points), is_bigendian=False, point_step=32, row_step=32 * len(points), is_dense=True)
    kinds = dict(ring=PointField.UINT16)
    m.fields = [PointField(name=n, offset=POINT.fields[n][1], datatype=kinds.get(n, PointField.FLOAT32), count=1) for n in POINT.names]
    m.data = array.array("B", data.tobytes())
    m.header.frame_id = "utlidar_lidar"
    _stamp(m, float(r["lidar_stamp"][0]))
    return m


def lidar_imu_message(r, seconds):
    from sensor_msgs.msg import Imu
    m = Imu()
    m.header.frame_id = "utlidar_imu"
    _stamp(m, seconds)
    m.orientation_covariance[0] = -1.0       # the ROS way to say: no orientation here
    for part, name in ((m.angular_velocity, "lidar_imu_gyroscope"), (m.linear_acceleration, "lidar_imu_accelerometer")):
        part.x, part.y, part.z = r[name].tolist()
    return m


def video_message(r):
    import cv2
    from unitree_go.msg import Go2FrontVideoData
    m = Go2FrontVideoData(time_frame=round(float(r["camera_stamp"][0]) * 1000))
    for size in ("720p", "360p", "180p"):
        ok, data = cv2.imencode(".jpg", r[f"camera_{size}"][:, :, ::-1], [cv2.IMWRITE_JPEG_QUALITY, JPEG_QUALITY])
        assert ok
        setattr(m, f"video{size}", array.array("B", data.tobytes()))
    return m


def read_command(m):
    """LowCmd -> motor command [motors, 5], or None if it holds something that is not a number."""
    motors = m.motor_cmd[:ROBOT.motors]
    raw = np.array([(c.q, c.dq, c.tau, c.kp, c.kd) for c in motors], np.float32)
    raw[[c.mode != MOTOR_ON for c in motors], 2:] = 0       # off: no torque at all
    return clean_command(raw)


class Link:
    """The topics of one robot, in one ROS domain, seen from the simulator."""

    def __init__(self, domain):
        import rclpy
        from rclpy.context import Context
        from rclpy.executors import SingleThreadedExecutor
        from rclpy.node import Node
        from rclpy.qos import QoSProfile
        from rclpy.signals import SignalHandlerOptions
        from sensor_msgs.msg import Imu, PointCloud2
        from unitree_go.msg import Go2FrontVideoData, LowCmd, LowState
        self.rclpy, self.domain, self.context = rclpy, domain, Context()
        rclpy.init(context=self.context, domain_id=domain, signal_handler_options=SignalHandlerOptions.NO)
        self.node = Node("go2", context=self.context, start_parameter_services=False, enable_rosout=False)
        self.executor = SingleThreadedExecutor(context=self.context)
        self.executor.add_node(self.node)
        kinds = {"/frontvideostream": Go2FrontVideoData, "/utlidar/cloud": PointCloud2, "/utlidar/imu": Imu, "/lowstate": LowState}
        self.publishers = {t: self.node.create_publisher(kinds[t], t, QoSProfile(depth=10)) for t in TOPICS}
        self.commands = []
        self.subscription = self.node.create_subscription(
            LowCmd, COMMAND_TOPIC, lambda m, info: self.commands.append((info["source_timestamp"], m)), QoSProfile(depth=10))
        self.low_state = LowState()
        self.sent, self.told, self.waiting = 0, {}, False
        self.listening = ()

    def look(self):
        """Which topics have a listener now."""
        self.listening = tuple(t for t in TOPICS if self.publishers[t].get_subscription_count())
        return self.listening

    def connected(self):
        return bool(self.node.count_publishers(COMMAND_TOPIC)) and self.subscription.get_publisher_count() > 0

    def names(self):
        """The sensors that are needed for the topics somebody listens to."""
        return [n for t in self.listening for n in TOPICS[t]]

    def new_round(self):
        self.told = {}

    def _publish(self, topic, message):
        self.sent = time.time_ns()
        self.publishers[topic].publish(message)
        self.waiting = True

    def send(self, readings, seconds):
        """Publish the readings of one step, /lowstate last."""
        self._spin(0)
        self.commands.clear()
        self.waiting, first = False, []
        for topic in self.listening:
            if topic == "/lowstate":
                continue
            if topic == "/utlidar/imu":
                message = lidar_imu_message(readings, seconds)
            else:
                stamp = float(readings[TOPICS[topic][-1]][0])
                if self.told.get(topic) == stamp:
                    continue
                self.told[topic] = stamp
                message = (video_message if topic == "/frontvideostream" else cloud_message)(readings)
            self._publish(topic, message)
            first.append(topic)
        if "/lowstate" in self.listening:
            fill_low_state(self.low_state, readings)
            if set(first) - {"/utlidar/imu"}:
                time.sleep(GAP)
            self._publish("/lowstate", self.low_state)

    def _spin(self, seconds):
        self.executor.spin_once(timeout_sec=seconds)

    def answer(self, limit):
        """(command message or None, seconds it took). Waits until `limit` s after the last message."""
        while self.waiting:
            for stamp, message in self.commands:
                if stamp >= self.sent:
                    self.waiting = False
                    return message, (stamp - self.sent) / 1e9
            left = self.sent / 1e9 + limit - time.time()
            if left <= 0:
                return None, limit
            self._spin(left)
        # Nothing was sent that this program reacts to: take what came by itself, if anything.
        return (self.commands[-1][1] if self.commands else None), 0.0

    def close(self):
        self.executor.shutdown()
        self.node.destroy_node()
        self.rclpy.shutdown(context=self.context)
