#!/usr/bin/env python3
"""Show where the object picked in the headset is, in the robot frame. THIS NODE NEVER MOVES THE ARM.

/quest/selected_object (PointStamped, quest_world)   the app sends it while an object is selected
/steelarm/action       (String, JSON)                {"action": "grab", "kind": "grab", "object": "bottle"}
Needs the TF base_link <- quest_world (head_target.launch.py alignment:=tag_once, then LOCK).

Put the bottle at the taught place and press Grab: the pan and distance should be near 0.
Run (with ROS sourced):  python3 target_check.py
"""
import rclpy
from geometry_msgs.msg import PointStamped
from rclpy.executors import ExternalShutdownException
from rclpy.node import Node
from rclpy.time import Time
from std_msgs.msg import String
from tf2_geometry_msgs import do_transform_point
from tf2_ros import Buffer, TransformException, TransformListener

from target_logic import check_target, parse_grab


class TargetCheck(Node):
    def __init__(self):
        super().__init__("target_check")
        self.buffer = Buffer()
        self.listener = TransformListener(self.buffer, self)
        self.point = None
        self.time = None
        self.create_subscription(PointStamped, "/quest/selected_object", self.on_point, 10)
        self.create_subscription(String, "/steelarm/action", self.on_action, 10)
        self.get_logger().info("waiting. This node only prints, it never moves the arm.")

    def now(self):
        return self.get_clock().now().nanoseconds * 1e-9

    def on_point(self, msg):
        # use our own arrival time, the headset clock can be different
        self.point, self.time = msg, self.now()

    def on_action(self, msg):
        name = parse_grab(msg.data)
        if name is None:
            return
        base, age = None, None
        if self.point is not None:
            age = self.now() - self.time
            try:
                tf = self.buffer.lookup_transform("base_link", self.point.header.frame_id, Time())
            except TransformException as e:
                self.get_logger().warn(f"no TF base_link <- {self.point.header.frame_id} (LOCK done?): {e}")
                return
            p = do_transform_point(self.point, tf).point
            base = (p.x, p.y, p.z)
        ok, text = check_target(name, base, age)
        # rclpy does not allow info() and warn() from the same line
        if ok:
            self.get_logger().info("grab OK: " + text)
        else:
            self.get_logger().warn("grab REJECTED: " + text)


def main():
    rclpy.init()
    node = TargetCheck()
    try:
        rclpy.spin(node)
    except (KeyboardInterrupt, ExternalShutdownException):
        pass
    finally:
        node.destroy_node()
        rclpy.try_shutdown()


if __name__ == "__main__":
    main()
