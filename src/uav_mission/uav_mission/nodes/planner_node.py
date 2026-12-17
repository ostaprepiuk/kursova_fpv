import math

import rclpy
from nav_msgs.msg import OccupancyGrid, Odometry, Path
from rclpy.node import Node
from sensor_msgs.msg import LaserScan
from std_msgs.msg import String

from ..core.costmap import to_grid
from ..core.path_builder import PathBuilder, path_blocked
from ..core.planners import create_planner
from ..core.scan_layer import ScanObstacleLayer
from .common import SENSOR_QOS, MAP_QOS, EVENT_QOS, odom_point, yaw_from_quaternion, tilt_from_quaternion, to_json_msg, from_json_msg, path_message, seconds, WORLD_FRAME


class PlannerNode(Node):
    def __init__(self):
        super().__init__("planner_node")
        self.declare_parameter("algorithm", "A")
        self.declare_parameter("weight", -1.0)
        self.declare_parameter("safety_margin", 0.5)
        self.declare_parameter("smoothing", "until_stable")
        self.declare_parameter("unknown_cost", 3.0)
        self.declare_parameter("use_scan_layer", True)
        self.declare_parameter("scan_memory", 3.0)
        self.declare_parameter("scan_max_range", 6.0)
        self.declare_parameter("max_tilt_deg", 8.0)
        self.declare_parameter("check_period", 0.5)
        self.declare_parameter("costmap_period", 2.0)
        p = lambda n: self.get_parameter(n).value
        weight = p("weight")
        self.builder = PathBuilder(
            create_planner(p("algorithm"), None if weight < 0 else weight),
            p("safety_margin"),
            p("smoothing"),
            p("unknown_cost"),
        )
        self.use_scan_layer = p("use_scan_layer")
        self.max_tilt = math.radians(p("max_tilt_deg"))
        self.skipped_scans = 0
        self.layer = ScanObstacleLayer(p("scan_memory"), 0.2, p("scan_max_range"))
        self.grid = None
        self.odom = None
        self.goal = None
        self.active = None
        self.last_costmap = None
        self.create_subscription(OccupancyGrid, "/map", self.on_map, MAP_QOS)
        self.create_subscription(Odometry, "/odometry", self.on_odom, SENSOR_QOS)
        self.create_subscription(LaserScan, "/scan", self.on_scan, SENSOR_QOS)
        self.create_subscription(String, "/mission/goal", self.on_goal, EVENT_QOS)
        self.plan_pub = self.create_publisher(String, "/planner/plan", EVENT_QOS)
        self.path_pub = self.create_publisher(Path, "/planner/path", 5)
        self.costmap_pub = self.create_publisher(OccupancyGrid, "/planner/costmap", 1)
        self.create_timer(p("check_period"), self.check_path)
        self.create_timer(p("costmap_period"), self.publish_costmap)
        self.get_logger().info(
            f"planner {self.builder.planner.name}, margin {self.builder.safety_margin} m, smoothing {self.builder.smoothing_mode}"
        )

    def on_map(self, msg):
        self.grid = to_grid(msg)

    def on_odom(self, msg):
        self.odom = msg

    def on_scan(self, msg):
        if self.odom is None or not self.use_scan_layer:
            return
        q = self.odom.pose.pose.orientation
        if tilt_from_quaternion(q) > self.max_tilt:
            self.skipped_scans += 1
            return
        pos = odom_point(self.odom)
        yaw = yaw_from_quaternion(q)
        self.layer.add_scan(seconds(self), pos.x, pos.y, yaw, msg.angle_min, msg.angle_increment, msg.ranges)

    def obstacles(self):
        self.layer.prune(seconds(self))
        return self.layer.points() if self.use_scan_layer else []

    def on_goal(self, msg):
        data = from_json_msg(msg)
        self.goal = data
        self.plan_and_publish("goal")

    def plan_and_publish(self, cause):
        if self.grid is None or self.odom is None or self.goal is None:
            self.get_logger().warn("planning postponed: map, odometry or goal missing")
            self.publish({"id": self.goal["id"] if self.goal else 0, "found": False, "reason": "inputs_missing", "cause": cause})
            return None
        start = odom_point(self.odom)
        goal = (self.goal["x"], self.goal["y"])
        plan, costmap = self.builder.plan(self.grid, (start.x, start.y), goal, self.obstacles())
        self.last_costmap = costmap
        payload = dict(plan.summary())
        payload.update({
            "id": self.goal["id"],
            "waypoint": self.goal.get("waypoint"),
            "cause": cause,
            "start": [start.x, start.y],
            "goal": list(goal),
            "points": [[q.x, q.y] for q in plan.points],
            "raw_cells": len(plan.raw_cells),
            "stamp": seconds(self),
        })
        self.publish(payload)
        if plan.found:
            self.active = plan
            self.path_pub.publish(path_message(plan.points, self.get_clock().now().to_msg()))
            self.get_logger().info(
                f"plan #{self.goal['id']} ({cause}) wp {self.goal.get('waypoint')}: {plan.length:.2f} m, "
                f"{plan.expanded} cells, {plan.planning_time_ms:.1f} ms, {len(plan.points)} points"
            )
        else:
            self.active = None
            self.get_logger().warn(f"plan #{self.goal['id']} ({cause}) failed: {plan.reason}")
        return plan

    def publish(self, payload):
        self.plan_pub.publish(to_json_msg(payload))

    def remaining(self, position):
        pts = self.active.points
        best = (math.inf, 0)
        for i, (a, b) in enumerate(zip(pts, pts[1:])):
            d = segment_distance(position, a, b)
            if d < best[0]:
                best = (d, i)
        return [position] + pts[best[1] + 1:]

    def check_path(self):
        if self.goal is None or self.grid is None or self.odom is None:
            return
        if self.active is None:
            self.plan_and_publish("retry")
            return
        position = odom_point(self.odom)
        costmap = self.builder.build_costmap(self.grid, (position.x, position.y), (self.goal["x"], self.goal["y"]), self.obstacles())
        self.last_costmap = costmap
        if path_blocked(costmap, self.remaining(position)):
            self.get_logger().warn("current path is blocked, replanning")
            self.plan_and_publish("blocked")

    def publish_costmap(self):
        if self.last_costmap is None:
            return
        g = self.last_costmap.grid
        msg = OccupancyGrid()
        msg.header.stamp = self.get_clock().now().to_msg()
        msg.header.frame_id = WORLD_FRAME
        msg.info.resolution = g.resolution
        msg.info.width = g.width
        msg.info.height = g.height
        msg.info.origin.position.x = g.origin_x
        msg.info.origin.position.y = g.origin_y
        msg.info.origin.orientation.w = 1.0
        msg.data = [int(v) for v in self.last_costmap.to_occupancy().ravel()]
        self.costmap_pub.publish(msg)


def segment_distance(p, a, b):
    ax, ay = b.x - a.x, b.y - a.y
    denom = ax * ax + ay * ay
    t = 0.0 if denom == 0 else max(0.0, min(1.0, ((p.x - a.x) * ax + (p.y - a.y) * ay) / denom))
    return math.hypot(p.x - (a.x + t * ax), p.y - (a.y + t * ay))


def main(args=None):
    rclpy.init(args=args)
    node = PlannerNode()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()
