#!/usr/bin/env python3
"""Wait for "Grab" on a bottle from the app menu, then find it with the arm camera and pick it up.
THIS CAN MOVE THE ARM.

/steelarm/action (std_msgs/String, JSON)   {"action": "grab", "kind": "grab", "object": "bottle"}

The headset only says "grab". find_bottle.py turns the arm and finds the bottle, then
grab_cap.py found goes there. Keep ONLY ONE bottle in front of the arm: the headset position is not used yet.
Only one program can use the arm: do not run pointer_node, manual_arm or the dashboard arm at the same time.

Run (in a terminal you can reach, with ROS sourced):
  python3 grab_listener.py          find and pick up
  python3 grab_listener.py near     find, go 4 cm before the bottle, no closing (use this first)
  python3 grab_listener.py dry      only print what it would run, the arm is never touched
Ctrl+C while the arm moves: the running script goes back. Ctrl+C when idle: quit.
"""
import json
import subprocess
import sys
from pathlib import Path

import rclpy
from rclpy.signals import SignalHandlerOptions
from std_msgs.msg import String

HERE = Path(__file__).resolve().parent
FOUND = HERE / "found.json"
CLASSES = ("bottle",)


def run(node, command):
    """Run one arm script and wait. False if the user pressed Ctrl+C."""
    child = subprocess.Popen([sys.executable, *command])
    stopped = False
    while True:
        try:
            child.wait()
            return not stopped
        except KeyboardInterrupt:
            # the script got the same Ctrl+C, wait until it is back
            stopped = True
            node.get_logger().warn("Ctrl+C: waiting for the arm to go back")


def grab(node, mode):
    find = [str(HERE / "find_bottle.py")]
    go = [str(HERE / "grab_cap.py"), "found"] + (["short=4"] if mode == "near" else [])
    if mode == "dry":
        node.get_logger().info("dry: would run find_bottle.py, then " + " ".join(["grab_cap.py", *go[1:]]))
        return
    # an old result must not be used
    FOUND.unlink(missing_ok=True)
    if not run(node, find):
        node.get_logger().warn("stopped, not going to the bottle")
        return
    if not FOUND.exists():
        node.get_logger().warn("no bottle found, not moving again")
        return
    run(node, go)


def main():
    mode = sys.argv[1] if len(sys.argv) > 1 else "grab"
    if mode not in ("grab", "near", "dry"):
        sys.exit("use: grab_listener.py [near|dry]")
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
    node.get_logger().info(f"waiting for Grab on a bottle (mode: {mode})")
    try:
        while rclpy.ok():
            rclpy.spin_once(node, timeout_sec=0.2)
            if not request:
                continue
            node.get_logger().warn("Grab received. The arm starts soon. Ctrl+C stops it.")
            grab(node, mode)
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
