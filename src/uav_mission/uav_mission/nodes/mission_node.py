import math

import rclpy
from ardupilot_msgs.msg import Status
from ardupilot_msgs.srv import ArmMotors, ModeSwitch, Takeoff
from geometry_msgs.msg import TwistStamped, PointStamped
from nav_msgs.msg import OccupancyGrid, Odometry
from rclpy.node import Node
from sensor_msgs.msg import LaserScan
from std_msgs.msg import String
from std_srvs.srv import Trigger

from ..core.geometry import Point
from ..mission.controller import MissionController, MissionConfig, MissionIO, Telemetry
from ..mission.follower import FollowerConfig
from ..mission.safety import SafetyConfig
from ..mission.state import MissionState
from .common import SENSOR_QOS, MAP_QOS, EVENT_QOS, odom_point, yaw_from_quaternion, tilt_from_quaternion, to_json_msg, from_json_msg, seconds, WORLD_FRAME


class RosMissionIO(MissionIO):
    def __init__(self, node):
        self.node = node

    def send_velocity(self, vx, vy, vz):
        msg = TwistStamped()
        msg.header.stamp = self.node.get_clock().now().to_msg()
        msg.header.frame_id = "map"
        msg.twist.linear.x = float(vx)
        msg.twist.linear.y = float(vy)
        msg.twist.linear.z = float(vz)
        self.node.cmd_pub.publish(msg)

    def request_mode(self, mode):
        req = ModeSwitch.Request()
        req.mode = mode
        name = "land" if mode == 9 else "mode"
        self.node.call(self.node.mode_client, req, name, lambda r: bool(getattr(r, "status", False)))

    def request_arm(self):
        req = ArmMotors.Request()
        req.arm = True
        self.node.call(self.node.arm_client, req, "arm", lambda r: bool(getattr(r, "result", False)))

    def request_takeoff(self, altitude):
        req = Takeoff.Request()
        req.alt = float(altitude)
        self.node.call(self.node.takeoff_client, req, "takeoff", lambda r: bool(getattr(r, "status", False)))

    def publish_goal(self, request_id, point):
        tracker = self.node.controller.tracker
        self.node.goal_pub.publish(to_json_msg({
            "id": request_id, "x": point.x, "y": point.y,
            "waypoint": tracker.index if tracker else None,
        }))
        marker = PointStamped()
        marker.header.stamp = self.node.get_clock().now().to_msg()
        marker.header.frame_id = WORLD_FRAME
        marker.point.x, marker.point.y, marker.point.z = point.x, point.y, self.node.config.altitude
        self.node.goal_marker_pub.publish(marker)

    def emit(self, event, **data):
        payload = {"t": seconds(self.node), "event": event, "data": data}
        self.node.event_pub.publish(to_json_msg(payload))
        if event == "state":
            return
        if event in ("failsafe", "path_blocked", "obstacle_stop", "plan_failed"):
            self.node.get_logger().warning(f"{event} {data}")
        else:
            self.node.get_logger().info(f"{event} {data}")

    def state_changed(self, state):
        self.node.state_pub.publish(to_json_msg({"state": state.value}))
        self.node.get_logger().info(f"state -> {state.value}")


class MissionNode(Node):
    def __init__(self):
        super().__init__("mission_node")
        defaults = {
            "route": [5.2, 0.2, 7.8, -0.1, 8.2, 0.8, 5.8, 1.4, 4.0, 0.5],
            "altitude": 1.5, "tolerance": 0.20, "settle_time": 1.0, "max_speed": 0.5, "min_speed": 0.08,
            "approach_gain": 0.6, "corner_radius": 0.35, "corner_slowdown": 0.6, "lookahead": 0.6,
            "takeoff_timeout": 60.0, "segment_timeout": 150.0, "mission_timeout": 900.0,
            "replan_timeout": 20.0, "landing_timeout": 60.0, "request_timeout": 10.0, "arm_retries": 5, "retry_delay": 2.0,
            "data_timeout": 3.0, "stop_distance": 0.45, "critical_distance": 0.25,
            "control_period": 0.1, "start_delay": 3.0, "max_tilt_deg": 8.0,
        }
        for k, v in defaults.items():
            self.declare_parameter(k, v)
        p = lambda n: self.get_parameter(n).value
        self.config = MissionConfig(
            route=[tuple(x) for x in zip(p("route")[0::2], p("route")[1::2])],
            altitude=p("altitude"), tolerance=p("tolerance"), settle_time=p("settle_time"),
            takeoff_timeout=p("takeoff_timeout"), segment_timeout=p("segment_timeout"),
            mission_timeout=p("mission_timeout"), replan_timeout=p("replan_timeout"),
            landing_timeout=p("landing_timeout"), request_timeout=p("request_timeout"),
            arm_retries=p("arm_retries"), retry_delay=p("retry_delay"),
            follower=FollowerConfig(p("max_speed"), p("min_speed"), p("approach_gain"), p("corner_radius"), p("corner_slowdown"), p("lookahead")),
            safety=SafetyConfig(data_timeout=p("data_timeout"), stop_distance=p("stop_distance"), critical_distance=p("critical_distance")),
        )
        self.start_delay = p("start_delay")
        self.max_tilt = math.radians(p("max_tilt_deg"))
        self.tilt = 0.0
        self.cmd_pub = self.create_publisher(TwistStamped, "/ap/v1/cmd_vel", SENSOR_QOS)
        self.goal_pub = self.create_publisher(String, "/mission/goal", EVENT_QOS)
        self.goal_marker_pub = self.create_publisher(PointStamped, "/mission/goal_point", 5)
        self.event_pub = self.create_publisher(String, "/mission/events", EVENT_QOS)
        self.state_pub = self.create_publisher(String, "/mission/state", EVENT_QOS)
        self.prearm_client = self.create_client(Trigger, "/ap/v1/prearm_check")
        self.mode_client = self.create_client(ModeSwitch, "/ap/v1/mode_switch")
        self.arm_client = self.create_client(ArmMotors, "/ap/v1/arm_motors")
        self.takeoff_client = self.create_client(Takeoff, "/ap/v1/experimental/takeoff")
        self.controller = MissionController(self.config, RosMissionIO(self))
        self.telemetry = Telemetry()
        self.ground_z = None
        self.prearm_ok = False
        self.prearm_pending = False
        self.started_at = None
        self.create_subscription(Status, "/ap/v1/status", self.on_status, SENSOR_QOS)
        self.create_subscription(Odometry, "/odometry", self.on_odom, SENSOR_QOS)
        self.create_subscription(LaserScan, "/scan", self.on_scan, SENSOR_QOS)
        self.create_subscription(OccupancyGrid, "/map", self.on_map, MAP_QOS)
        self.create_subscription(String, "/planner/plan", self.on_plan, EVENT_QOS)
        self.create_timer(p("control_period"), self.tick)
        self.create_timer(2.0, self.check_prearm)
        self.get_logger().info(f"route {self.config.route}, altitude {self.config.altitude} m, vmax {self.config.follower.max_speed} m/s")

    def call(self, client, request, name, ok_of):
        if not client.service_is_ready():
            self.controller.on_request_result(seconds(self), name, False)
            return
        future = client.call_async(request)
        future.add_done_callback(lambda f: self.controller.on_request_result(
            seconds(self), name, f.exception() is None and f.result() is not None and ok_of(f.result())))

    def services_ready(self):
        return all(c.service_is_ready() for c in (self.prearm_client, self.mode_client, self.arm_client, self.takeoff_client))

    def check_prearm(self):
        if self.prearm_ok or self.prearm_pending or not self.services_ready():
            return
        self.prearm_pending = True
        future = self.prearm_client.call_async(Trigger.Request())
        future.add_done_callback(self.on_prearm)

    def on_prearm(self, future):
        self.prearm_pending = False
        result = future.result()
        self.prearm_ok = bool(result and result.success)
        if self.prearm_ok:
            self.get_logger().info("prearm check passed")

    def on_status(self, msg):
        self.telemetry.armed = bool(msg.armed)
        self.controller.touch("status", seconds(self))

    def on_odom(self, msg):
        now = seconds(self)
        z = msg.pose.pose.position.z
        if self.ground_z is None:
            self.ground_z = z
        self.telemetry.position = odom_point(msg)
        self.telemetry.altitude = z - self.ground_z
        self.telemetry.yaw = yaw_from_quaternion(msg.pose.pose.orientation)
        self.tilt = tilt_from_quaternion(msg.pose.pose.orientation)
        v = msg.twist.twist.linear
        self.telemetry.speed = math.hypot(v.x, v.y)
        self.controller.touch("odom", now)

    def on_scan(self, msg):
        self.telemetry.scan = msg if self.tilt <= self.max_tilt else None
        self.controller.touch("scan", seconds(self))

    def on_map(self, msg):
        self.controller.touch("map", seconds(self))

    def on_plan(self, msg):
        data = from_json_msg(msg)
        points = [Point(x, y) for x, y in data.get("points", [])]
        self.controller.on_plan(seconds(self), int(data.get("id", 0)), bool(data.get("found")), points, data.get("cause", "goal"))

    def tick(self):
        now = seconds(self)
        if self.started_at is None:
            self.started_at = now
        if self.controller.state == MissionState.WAIT_READY:
            self.telemetry.services_ready = self.prearm_ok and now - self.started_at >= self.start_delay
        self.controller.step(now, self.telemetry)


def main(args=None):
    rclpy.init(args=args)
    node = MissionNode()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        try:
            node.get_logger().info("stopping, zero velocity")
            RosMissionIO(node).send_velocity(0.0, 0.0, 0.0)
        except Exception:
            pass
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()
