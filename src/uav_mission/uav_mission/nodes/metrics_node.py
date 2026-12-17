import csv
import json
import os

import numpy as np
import rclpy
from nav_msgs.msg import OccupancyGrid, Odometry
from rclpy.node import Node
from sensor_msgs.msg import LaserScan
from std_msgs.msg import String

from ..mission.metrics import MissionMetrics
from .common import SENSOR_QOS, MAP_QOS, EVENT_QOS, from_json_msg, seconds


class MetricsNode(Node):
    def __init__(self):
        super().__init__("metrics_node")
        self.declare_parameter("output_dir", "logs/runs/latest")
        self.declare_parameter("run_name", "latest")
        self.declare_parameter("parameters_snapshot", "")
        self.declare_parameter("trajectory_period", 0.2)
        self.output_dir = self.get_parameter("output_dir").value
        self.run_name = self.get_parameter("run_name").value
        self.snapshot = self.get_parameter("parameters_snapshot").value
        self.period = self.get_parameter("trajectory_period").value
        self.metrics = MissionMetrics()
        self.events = []
        self.plans = []
        self.map_msg = None
        self.last_sample = -1e9
        self.written = False
        self.create_subscription(String, "/mission/events", self.on_event, EVENT_QOS)
        self.create_subscription(String, "/planner/plan", self.on_plan, EVENT_QOS)
        self.create_subscription(String, "/scenario/events", self.on_scenario, EVENT_QOS)
        self.create_subscription(Odometry, "/odometry", self.on_odom, SENSOR_QOS)
        self.create_subscription(LaserScan, "/scan", self.on_scan, SENSOR_QOS)
        self.create_subscription(OccupancyGrid, "/map", self.on_map, MAP_QOS)
        os.makedirs(self.output_dir, exist_ok=True)
        self.get_logger().info(f"writing results to {self.output_dir}")

    def on_event(self, msg):
        data = from_json_msg(msg)
        self.events.append(data)
        self.metrics.on_event(data["t"], data["event"], data.get("data", {}))
        if data["event"] == "landed":
            self.write()

    def on_scenario(self, msg):
        data = from_json_msg(msg)
        data.setdefault("t", seconds(self))
        self.events.append(data)

    def on_plan(self, msg):
        data = from_json_msg(msg)
        self.plans.append(data)
        if data.get("found"):
            self.metrics.on_plan(data)

    def on_odom(self, msg):
        now = seconds(self)
        p = msg.pose.pose.position
        record = now - self.last_sample >= self.period
        if record:
            self.last_sample = now
        self.metrics.on_position(now, p.x, p.y, p.z, record)

    def on_scan(self, msg):
        self.metrics.on_scan(msg.ranges, msg.range_min, msg.range_max)

    def on_map(self, msg):
        self.map_msg = msg

    def write(self):
        summary = self.metrics.summary()
        summary["run"] = self.run_name
        if self.snapshot:
            summary["parameters"] = json.loads(self.snapshot)
        with open(os.path.join(self.output_dir, "summary.json"), "w") as f:
            json.dump(summary, f, indent=2)
        with open(os.path.join(self.output_dir, "plans.json"), "w") as f:
            json.dump(self.plans, f)
        with open(os.path.join(self.output_dir, "events.jsonl"), "w") as f:
            for e in self.events:
                f.write(json.dumps(e) + "\n")
        with open(os.path.join(self.output_dir, "trajectory.csv"), "w", newline="") as f:
            w = csv.writer(f)
            w.writerow(["t", "x", "y", "z"])
            for row in self.metrics.trajectory:
                w.writerow([f"{v:.3f}" for v in row])
        if self.map_msg is not None:
            info = self.map_msg.info
            np.savez_compressed(
                os.path.join(self.output_dir, "map.npz"),
                data=np.array(self.map_msg.data, dtype=np.int8).reshape(info.height, info.width),
                resolution=info.resolution,
                origin=np.array([info.origin.position.x, info.origin.position.y]),
            )
        with open(os.path.join(self.output_dir, "DONE"), "w") as f:
            f.write(summary.get("result") or "unknown")
        self.written = True
        self.get_logger().info(f"results saved: {json.dumps(summary)}")


def main(args=None):
    rclpy.init(args=args)
    node = MetricsNode()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        if not node.written and node.events:
            node.write()
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()
