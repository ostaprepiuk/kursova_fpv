import subprocess
import threading

import rclpy
from nav_msgs.msg import Odometry
from rclpy.node import Node
from std_msgs.msg import String

from ..scenario.obstacles import build_obstacles, spawn_command, TriggerScheduler
from .common import EVENT_QOS, SENSOR_QOS, to_json_msg, from_json_msg, seconds


class ScenarioNode(Node):
    def __init__(self):
        super().__init__("scenario_node")
        self.declare_parameter("world", "maze")
        self.declare_parameter("obstacle_x", [0.0])
        self.declare_parameter("obstacle_y", [0.0])
        self.declare_parameter("obstacle_size", [0.0])
        self.declare_parameter("obstacle_trigger", ["none"])
        self.declare_parameter("trigger_delay", 1.0)
        self.declare_parameter("min_clearance", 0.8)
        p = lambda n: self.get_parameter(n).value
        self.world = p("world")
        triggers = list(p("obstacle_trigger"))
        obstacles = [] if triggers == ["none"] else build_obstacles(p("obstacle_x"), p("obstacle_y"), p("obstacle_size"), triggers)
        self.scheduler = TriggerScheduler(obstacles, p("trigger_delay"))
        self.clearance = p("min_clearance")
        self.takeoff_time = None
        self.reached = set()
        self.position = None
        self.create_subscription(Odometry, "/odometry", self.on_odom, SENSOR_QOS)
        self.pub = self.create_publisher(String, "/scenario/events", EVENT_QOS)
        self.create_subscription(String, "/mission/events", self.on_event, EVENT_QOS)
        self.create_timer(0.5, self.tick)
        self.get_logger().info(f"scenario with {len(obstacles)} obstacle(s): {[o.trigger for o in obstacles]}")

    def on_event(self, msg):
        data = from_json_msg(msg)
        if data["event"] == "takeoff_started":
            self.takeoff_time = data["t"]
        elif data["event"] == "waypoint_reached":
            self.reached.add(int(data["data"]["index"]))

    def on_odom(self, msg):
        p = msg.pose.pose.position
        self.position = (p.x, p.y)

    def tick(self):
        due = self.scheduler.due(seconds(self), self.takeoff_time, self.reached, self.position, self.clearance)
        for ob in self.scheduler.postponed:
            self.get_logger().info(f"{ob.name} postponed: vehicle closer than {self.clearance} m")
        for ob in due:
            threading.Thread(target=self.spawn, args=(ob,), daemon=True).start()

    def spawn(self, ob):
        try:
            res = subprocess.run(spawn_command(ob, self.world), capture_output=True, text=True, timeout=15)
            ok = res.returncode == 0 and "true" in res.stdout.lower()
            detail = (res.stdout + res.stderr).strip()[:200]
        except Exception as exc:
            ok, detail = False, str(exc)
        self.pub.publish(to_json_msg({"t": seconds(self), "event": "obstacle_spawned", "data": {
            "name": ob.name, "x": ob.x, "y": ob.y, "size": ob.size, "trigger": ob.trigger, "ok": ok, "detail": detail}}))
        text = f"spawn {ob.name} at ({ob.x:.2f}, {ob.y:.2f}): {ok} {detail}"
        if ok:
            self.get_logger().info(text)
        else:
            self.get_logger().error(text)


def main(args=None):
    rclpy.init(args=args)
    node = ScenarioNode()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()
