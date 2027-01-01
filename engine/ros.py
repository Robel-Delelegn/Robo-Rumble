"""The ROS 2 side of a match: every robot gets the topics of a real Unitree Go2.

Each robot has its own ROS domain, so both use the same topic names and never see each other.
The settings in engine/ros2/env.sh keep all of it on this computer.

One control step, for one robot:
  1. the camera and lidar topics, if they have something new, then /utlidar/imu
  2. /lowstate, always last
  3. wait for the first /lowcmd sent after that. If none comes in time, the last command stays.
A topic nobody listens to is never computed.
"""
import array
import fcntl
import os
import tempfile
import time

import numpy as np

from sumo.robot import ROBOT, clean_command
from sumo.sensors import SENSORS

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
MARK = "ROBO_RUMBLE_ENTRY"         # in the environment of every program a match starts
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


# --- who is in which ROS domain. Every ROS 2 program opens UDP ports that follow from its domain
# (the DDS standard: 7400 + 250 * domain + ...), so the system's list of open ports shows them all.

def _port_domain(port):
    domain, rest = divmod(port - 7400, 250)
    return domain if 0 <= domain <= 101 and rest < 90 else None


def _open_ports():
    """{socket number: ROS domain} of all ROS 2 programs on this computer."""
    out = {}
    for name in ("udp", "udp6"):
        try:
            lines = open(f"/proc/net/{name}").readlines()[1:]
        except OSError:
            continue
        for words in map(str.split, lines):
            domain = _port_domain(int(words[1].rsplit(":", 1)[1], 16))
            if domain is not None:
                out[words[9]] = domain
    return out


def _sockets(pid):
    out = set()
    try:
        for fd in os.scandir(f"/proc/{pid}/fd"):
            try:
                link = os.readlink(fd.path)
            except OSError:
                continue
            if link.startswith("socket:["):
                out.add(link[8:-1])
    except OSError:
        pass
    return out


def marked(mark):
    """The processes that were started with this mark in their environment, and everything they started."""
    wanted, out = f"{MARK}={mark}".encode(), []
    for pid in filter(str.isdigit, os.listdir("/proc")):
        try:
            with open(f"/proc/{pid}/environ", "rb") as f:
                if wanted in f.read().split(b"\0"):
                    out.append(int(pid))
        except OSError:
            pass
    return out


def domains_of(pids):
    """The ROS domains these processes take part in."""
    ports = _open_ports()
    return {ports[s] for pid in pids for s in _sockets(pid) if s in ports}


def strangers(domain, pids):
    """Words for the programs in this ROS domain that are not among pids; empty if there are none."""
    left = {s for s, d in _open_ports().items() if d == domain}
    for pid in pids:
        left -= _sockets(pid)
    if not left:
        return []
    out = []
    for pid in filter(str.isdigit, os.listdir("/proc")):
        if _sockets(pid) & left:
            try:
                with open(f"/proc/{pid}/cmdline", "rb") as f:
                    words = f.read().decode(errors="replace").replace("\0", " ").strip()
            except OSError:
                words = "?"
            out.append(f"{words[:120]} (process {pid})")
    return out or ["a program of another user"]


class Domains:
    """Two ROS domains that nothing else on this computer is using."""

    def __init__(self):
        folder = os.path.join(tempfile.gettempdir(), f"robo_rumble_{os.getuid()}")
        os.makedirs(folder, mode=0o700, exist_ok=True)
        self.skipped = []                       # what was in the way, in words
        for first in DOMAINS:
            self.file = open(os.path.join(folder, f"domains_{first}"), "w")
            try:
                fcntl.flock(self.file, fcntl.LOCK_EX | fcntl.LOCK_NB)
            except OSError:                     # another match is running
                self.file.close()
                continue
            found = [f"ROS domain {d}: {x}" for d in (first, first + 1) for x in strangers(d, ())]
            if not found:
                self.pair = (first, first + 1)
                return
            self.skipped += found
            self.file.close()
        raise RosError("no free ROS domains between 20 and 99. Stop other matches and ROS 2 programs"
                       + "".join(f"\n  {x}" for x in self.skipped[:10]))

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

    def senders(self):
        """How many publishers the simulator gets commands from. Fast enough for every step."""
        return self.subscription.get_publisher_count()

    def missing(self):
        """What is not connected yet, in words for the competitor, or None."""
        kind = "unitree_go/msg/LowCmd"
        if not self.senders():
            for p in self.node.get_publishers_info_by_topic(COMMAND_TOPIC):
                if p.topic_type != kind:
                    return f"it publishes {COMMAND_TOPIC} as {p.topic_type}. Use {kind}"
                return f"its publisher for {COMMAND_TOPIC} does not fit. Use the default quality of service: create_publisher(LowCmd, \"{COMMAND_TOPIC}\", 10)"
            return f"it does not publish {COMMAND_TOPIC} ({kind})"
        if "/lowstate" not in self.look():
            for s in self.node.get_subscriptions_info_by_topic("/lowstate"):
                if s.topic_type != "unitree_go/msg/LowState":
                    return f"it subscribes to /lowstate as {s.topic_type}. Use unitree_go/msg/LowState"
                return "its subscription to /lowstate does not fit. Use the default quality of service: create_subscription(LowState, \"/lowstate\", callback, 10)"
            return "it does not subscribe to /lowstate (unitree_go/msg/LowState)"
        return None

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
        return None, 0.0

    def close(self):
        self.executor.shutdown()
        self.node.destroy_node()
        self.rclpy.shutdown(context=self.context)
