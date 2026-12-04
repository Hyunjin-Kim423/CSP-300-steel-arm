#!/usr/bin/env python3
"""Wait for "Grab" on a bottle from the app menu, then run grab_cap.py. THIS CAN MOVE THE ARM.

/steelarm/action (std_msgs/String, JSON)   {"action": "grab", "kind": "grab", "object": "bottle"}

The headset only says "grab". The arm camera finds where the bottle is.
Only one program can use the arm: do not run pointer_node, manual_arm or the dashboard arm at the same time.

Run (in a terminal you can reach, with ROS sourced):
  python3 grab_listener.py look      go to the back pose and look only (use this first)
  python3 grab_listener.py           pick up. Words after the name go to grab_cap.py, default lift=2
Ctrl+C while the arm moves: grab_cap.py puts the bottle down and goes back. Ctrl+C when idle: quit.
"""
import json
import subprocess
import sys
from pathlib import Path

import rclpy
from rclpy.signals import SignalHandlerOptions
from std_msgs.msg import String

GRAB = Path(__file__).resolve().parent / "grab_cap.py"
CLASSES = ("bottle",)


def main():
    options = sys.argv[1:] or ["lift=2"]
    # keep the normal Ctrl+C, so ROS does not close while the arm is moving
    rclpy.init(signal_handler_options=SignalHandlerOptions.NO)
    node = rclpy.create_node("grab_listener")
    request = []

    def on_action(msg):
        try:
            cmd = json.loads(msg.data)
            action, name = cmd.get("action"), cmd.get("object")
        except (ValueError, AttributeError):
            return
        if action != "grab":
            return
        if name not in CLASSES:
            node.get_logger().warn(f"grab for '{name}': only {', '.join(CLASSES)} can be picked up now")
            return
        request.append(name)

    node.create_subscription(String, "/steelarm/action", on_action, 10)
    node.get_logger().info(f"waiting for Grab on a bottle (grab_cap.py {' '.join(options)})")
    try:
        while rclpy.ok():
            rclpy.spin_once(node, timeout_sec=0.2)
            if not request:
                continue
            node.get_logger().warn("Grab received. The arm starts soon. Ctrl+C stops it.")
            child = subprocess.Popen([sys.executable, str(GRAB), *options])
            while True:
                try:
                    child.wait()
                    break
                except KeyboardInterrupt:
                    # grab_cap.py got the same Ctrl+C, wait until it is back
                    pass
            # presses made while the arm was moving are thrown away
            for _ in range(20):
                rclpy.spin_once(node, timeout_sec=0.05)
            request.clear()
            node.get_logger().info("done. waiting for the next Grab")
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        rclpy.try_shutdown()


if __name__ == "__main__":
    main()
