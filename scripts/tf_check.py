import sys
import time

import rclpy
from rclpy.duration import Duration
from rclpy.node import Node
from rclpy.parameter import Parameter
from rclpy.time import Time
from tf2_ros import Buffer, TransformListener


def main():
    pairs = [tuple(p.split(":")) for p in sys.argv[1:]]
    rclpy.init()
    node = Node("tf_check", parameter_overrides=[Parameter("use_sim_time", Parameter.Type.BOOL, True)])
    buffer = Buffer()
    TransformListener(buffer, node)
    deadline = time.time() + 20.0
    status = {p: False for p in pairs}
    while time.time() < deadline and not all(status.values()):
        rclpy.spin_once(node, timeout_sec=0.2)
        for parent, child in pairs:
            if not status[(parent, child)] and buffer.can_transform(parent, child, Time(), Duration(seconds=0.1)):
                t = buffer.lookup_transform(parent, child, Time()).transform.translation
                status[(parent, child)] = True
                print(f"OK   tf {parent} -> {child} ({t.x:.2f}, {t.y:.2f}, {t.z:.2f})")
    for pair, ok in status.items():
        if not ok:
            print(f"FAIL tf {pair[0]} -> {pair[1]}")
    node.destroy_node()
    rclpy.shutdown()
    sys.exit(0 if all(status.values()) else 1)


if __name__ == "__main__":
    main()
