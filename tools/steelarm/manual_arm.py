#!/usr/bin/env python3
"""Manual control of the arm from the app (wrist menu > Debug > Manual control).

The app sends joint targets (raw motor values); this node moves each joint toward its target at a safe speed,
inside the calibrated range, and sends back the arm's state for the app's preview. Separate from arm_pointer:
the dashboard runs one of them at a time (modes 5 / 6).

  /steelarm/manual_cmd    (std_msgs/String, JSON, from the app)
      {"targets": {"wrist_flex": 2100, ...}}   new targets (raw), clamped to the range
      {"home": true}                           back to the pose the node started in
      {"ping": 1}                              "the panel is open" (sent a few times a second)
    No message for HEARTBEAT_S (panel closed, app gone, link lost): every joint stops where it is.
  /steelarm/manual_state  (std_msgs/String, JSON, to the app, 15 Hz): current / target / range / zero of each joint
  /joint_states           (sensor_msgs/JointState): like pointer_node (radians from raw 2048)

Exit (Ctrl+C, the dashboard's Q): back to the start pose at a safe speed, then torque off.
Dry run (--dry): never writes to the motors; the "current" values follow the targets in the node (simulation),
so the app panel can be tried without moving the arm.

  python3 tools/steelarm/manual_arm.py --port /dev/ttyACM0 [--dry] [--max-speed 40]
"""
import argparse
import json
import math
import sys
import time
from pathlib import Path

import rclpy
from rclpy.executors import ExternalShutdownException
from rclpy.node import Node
from sensor_msgs.msg import JointState
from std_msgs.msg import String

PROJECT = Path(__file__).resolve().parents[2]
sys.path.insert(0, str(PROJECT / "ros2_ws/src/arm_pointer"))
from arm_pointer.feetech_bus import BusError, FeetechBus  # noqa: E402

JOINTS = ["shoulder_pan", "shoulder_lift", "elbow_flex", "wrist_flex", "wrist_roll", "gripper"]
CALIB = PROJECT / "local/calibration/my_follower_arm.json"
PARAMS = PROJECT / "ros2_ws/src/arm_pointer/config/params.yaml"
MARGIN = 60                  # ticks inside the calibrated range (same as the pointing node)
RATE_HZ = 50.0
STATE_HZ = 15.0
HEARTBEAT_S = 1.5
ACCELERATION = 30
TICKS_PER_DEG = 4096 / 360.0


def display_zero_and_sign():
    """For the app's angle display: raw value at 0 deg, and the sign (see params.yaml).
    pan: 0 = front, + = robot's left. lift / elbow / wrist: 0 = URDF "L" pose, + = tilts down. roll: 0 = 2048."""
    p = {}
    try:
        import yaml
        p = yaml.safe_load(PARAMS.read_text())["pointer_node"]["ros__parameters"]
    except Exception:
        pass
    return {
        "shoulder_pan": (p.get("pan_front_raw", 1976), -p.get("pan_sign", -1)),
        "shoulder_lift": (p.get("lift_zero_raw", 2400), p.get("lift_sign", 1)),
        "elbow_flex": (p.get("elbow_zero_raw", 1840), p.get("elbow_sign", 1)),
        "wrist_flex": (p.get("wrist_zero_raw", 2070), p.get("wrist_sign", 1)),
        "wrist_roll": (2048, 1),
        "gripper": (None, 1),            # shown as % of its range
    }


class ManualArm(Node):
    def __init__(self, port, dry, max_speed):
        super().__init__("manual_arm")
        calib = json.loads(CALIB.read_text())
        self.ids = {j: calib[j]["id"] for j in JOINTS}
        self.limits = {j: (calib[j]["range_min"] + MARGIN, calib[j]["range_max"] - MARGIN) for j in JOINTS}
        self.zero = display_zero_and_sign()
        self.dry = dry
        self.step = max_speed * TICKS_PER_DEG / RATE_HZ      # ticks per tick
        self.bus = FeetechBus(port, [self.ids[j] for j in JOINTS])
        self.bus.open()
        raw = self.bus.read_positions()
        self.start = {j: float(raw[self.ids[j]]) for j in JOINTS}
        self.current = dict(self.start)
        self.goal = dict(self.start)                          # what is written (moves step by step)
        self.target = dict(self.start)
        self.last_cmd = 0.0
        self.fails = 0
        self.stopping = False
        if dry:
            self.get_logger().warn("DRY RUN: never writes to the motors; the current values follow the targets in this node.")
        else:
            self.bus.set_acceleration(ACCELERATION)
            self.bus.write_goals({self.ids[j]: self.start[j] for j in JOINTS})
            self.bus.set_torque(True)
            self.get_logger().warn("Torque ENABLED, holding the start pose. Waiting for the app's manual panel.")
        self.get_logger().info("start pose (raw): " + ", ".join(f"{j}={self.start[j]:.0f}" for j in JOINTS))

        self.state_pub = self.create_publisher(String, "/steelarm/manual_state", 10)
        self.joint_pub = self.create_publisher(JointState, "joint_states", 10)
        self.create_subscription(String, "/steelarm/manual_cmd", self.on_cmd, 10)
        self.create_timer(1.0 / RATE_HZ, self.tick)
        self.create_timer(1.0 / STATE_HZ, self.publish_state)
        self.following = False

    def clamp(self, j, v):
        lo, hi = self.limits[j]
        return min(max(float(v), lo), hi)

    def on_cmd(self, msg):
        try:
            cmd = json.loads(msg.data)
        except ValueError:
            return
        self.last_cmd = time.monotonic()
        if not self.following:
            self.following = True
            self.get_logger().info("manual panel connected")
        if cmd.get("home"):
            self.target = {j: self.clamp(j, self.start[j]) for j in JOINTS}
            self.get_logger().info("home: back to the start pose")
        for j, v in (cmd.get("targets") or {}).items():
            if j in self.target and isinstance(v, (int, float)) and math.isfinite(v):
                self.target[j] = self.clamp(j, v)

    def tick(self):
        if self.stopping:
            return
        if self.following and time.monotonic() - self.last_cmd > HEARTBEAT_S:
            # Panel closed or link lost: stop where it is.
            self.following = False
            self.target = dict(self.goal)
            self.get_logger().warn("no message from the manual panel: holding the current pose")
        for j in JOINTS:
            d = self.target[j] - self.goal[j]
            self.goal[j] += max(-self.step, min(self.step, d))
        if self.dry:
            self.current = dict(self.goal)
            return
        try:
            self.bus.write_goals({self.ids[j]: self.goal[j] for j in JOINTS})
            raw = self.bus.read_positions()
            self.current = {j: float(raw[self.ids[j]]) for j in JOINTS}
            self.fails = 0
        except BusError as e:
            self.fails += 1
            self.bus.recover()
            if self.fails >= 25:
                self.get_logger().error(f"bus keeps failing ({e}): stopping")
                raise

    def publish_state(self):
        msg = JointState()
        msg.header.stamp = self.get_clock().now().to_msg()
        msg.name = JOINTS
        msg.position = [(self.current[j] - 2048.0) * 2.0 * math.pi / 4096.0 for j in JOINTS]
        self.joint_pub.publish(msg)
        state = {
            "dry": self.dry,
            "joints": JOINTS,
            "raw": [round(self.current[j]) for j in JOINTS],
            "target": [round(self.target[j]) for j in JOINTS],
            "min": [self.limits[j][0] for j in JOINTS],
            "max": [self.limits[j][1] for j in JOINTS],
            "zero": [self.zero[j][0] if self.zero[j][0] is not None else self.limits[j][0] for j in JOINTS],
            "sign": [self.zero[j][1] for j in JOINTS],
            "percent": [j == "gripper" for j in JOINTS],
            "following": self.following,
        }
        self.state_pub.publish(String(data=json.dumps(state)))

    def shutdown(self):
        """Back to the start pose at a safe speed, then torque off."""
        self.stopping = True
        if self.dry:
            return
        self.get_logger().info("Returning to the start pose before torque off ...")
        try:
            self.bus.recover()
            t_end = time.monotonic() + 15.0
            while time.monotonic() < t_end:
                done = True
                for j in JOINTS:
                    d = self.start[j] - self.goal[j]
                    if abs(d) > 1:
                        done = False
                    self.goal[j] += max(-self.step, min(self.step, d))
                self.bus.write_goals({self.ids[j]: self.clamp(j, self.goal[j]) for j in JOINTS})
                if done:
                    break
                time.sleep(1.0 / RATE_HZ)
            time.sleep(0.4)
        except (BusError, KeyboardInterrupt) as e:
            self.get_logger().warn(f"return interrupted ({e})")
        for _ in range(3):
            try:
                self.bus.recover()
                self.bus.set_torque(False)
                self.get_logger().info("Torque disabled.")
                return
            except BusError:
                time.sleep(0.2)
        self.get_logger().error("torque off failed: hold the arm and unplug the motor power.")


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("--port", required=True)
    ap.add_argument("--dry", action="store_true")
    ap.add_argument("--max-speed", type=float, default=40.0, help="fastest joint speed in deg/s")
    args = ap.parse_args()
    rclpy.init()
    try:
        node = ManualArm(args.port, args.dry, args.max_speed)
    except BusError as e:
        print(f"[ERROR] {e}: motor power off / emergency stop pressed, or another program uses the arm?")
        rclpy.try_shutdown()
        return 1
    code = 0
    try:
        rclpy.spin(node)
    except (KeyboardInterrupt, ExternalShutdownException):
        pass
    except BusError:
        code = 1
    node.shutdown()
    node.bus.close()
    node.destroy_node()
    rclpy.try_shutdown()
    return code


if __name__ == "__main__":
    sys.exit(main())
