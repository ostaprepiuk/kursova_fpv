import json
import math

from geometry_msgs.msg import PoseStamped
from nav_msgs.msg import Path
from rclpy.qos import QoSProfile, ReliabilityPolicy, HistoryPolicy, DurabilityPolicy
from std_msgs.msg import String

from ..core.geometry import Point

SENSOR_QOS = QoSProfile(reliability=ReliabilityPolicy.BEST_EFFORT, history=HistoryPolicy.KEEP_LAST, depth=5)
MAP_QOS = QoSProfile(reliability=ReliabilityPolicy.RELIABLE, history=HistoryPolicy.KEEP_LAST, depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL)
EVENT_QOS = QoSProfile(reliability=ReliabilityPolicy.RELIABLE, history=HistoryPolicy.KEEP_LAST, depth=50)

WORLD_FRAME = "odom"


def yaw_from_quaternion(q):
    return math.atan2(2.0 * (q.w * q.z + q.x * q.y), 1.0 - 2.0 * (q.y * q.y + q.z * q.z))


def tilt_from_quaternion(q):
    roll = math.atan2(2.0 * (q.w * q.x + q.y * q.z), 1.0 - 2.0 * (q.x * q.x + q.y * q.y))
    pitch = math.asin(max(-1.0, min(1.0, 2.0 * (q.w * q.y - q.z * q.x))))
    return max(abs(roll), abs(pitch))


def odom_point(msg):
    p = msg.pose.pose.position
    return Point(p.x, p.y)


def to_json_msg(payload):
    msg = String()
    msg.data = json.dumps(payload)
    return msg


def from_json_msg(msg):
    return json.loads(msg.data)


def path_message(points, stamp, frame=WORLD_FRAME, z=1.5):
    msg = Path()
    msg.header.stamp = stamp
    msg.header.frame_id = frame
    for p in points:
        pose = PoseStamped()
        pose.header = msg.header
        pose.pose.position.x = float(p.x)
        pose.pose.position.y = float(p.y)
        pose.pose.position.z = z
        pose.pose.orientation.w = 1.0
        msg.poses.append(pose)
    return msg


def seconds(node):
    return node.get_clock().now().nanoseconds * 1e-9
