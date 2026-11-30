"""Feetech execution adapter for :mod:`webcam_pickplace`.

The webcam node owns object selection and the high-level pick/place sequence.
This node converts each published Cartesian ``PoseStamped`` into conservative
SO-101 raw joint goals and executes the gripper command.  It is deliberately
dry-run by default: set *both* the webcam node and this adapter to
``dry_run:=false`` only after checking its logs and camera/table calibration.
"""
import json
import math
import os
import sys
import time
from pathlib import Path

import rclpy
from geometry_msgs.msg import PoseStamped
from rclpy.node import Node
from std_msgs.msg import Bool

# A sourced install overlay can contain an older arm_pointer than the checkout.
# The stable ~/so101_work link resolves to <repo>/tools/so101, so it gives this
# installed node an unambiguous path back to the current source wrapper.
TOOLS_DIR = (Path.home() / "so101_work").resolve()
REPO_ROOT = TOOLS_DIR.parents[1] if TOOLS_DIR.name == "so101" else Path(__file__).resolve().parents[4]
ARM_POINTER = REPO_ROOT / "ros2_ws" / "src" / "arm_pointer"
if ARM_POINTER.exists():
    sys.path.insert(0, str(ARM_POINTER))

from arm_pointer.feetech_bus import BusError, FeetechBus  # noqa: E402
from arm_pointer.mapping import (  # noqa: E402
    ARM,
    deg_s_to_ticks_per_s,
    phi_to_raw,
    pointing_pitch_deg,
    pan_to_raw,
    solve_vertical_ik,
    step_toward,
    synced_steps,
)

JOINTS = ["shoulder_pan", "shoulder_lift", "elbow_flex", "wrist_flex", "wrist_roll", "gripper"]
VERTICAL = ["shoulder_lift", "elbow_flex", "wrist_flex"]
DEFAULT_LIMITS = Path(os.environ.get(
    "STEELARM_LIMITS_FILE",
    str(Path.home() / "so101_work" / "stand_pose_limits_2026-11-13.json"),
))


class PickPlaceArmAdapter(Node):
    def __init__(self):
        super().__init__("pickplace_arm_adapter")
        self._params()
        configured_limits = str(self.p("calibration_file")).strip()
        limits_file = Path(configured_limits).expanduser() if configured_limits else DEFAULT_LIMITS
        self.calib = json.loads(limits_file.read_text())
        self.ids = {joint: self.calib[joint]["id"] for joint in JOINTS}
        self.limits = {
            joint: (self.calib[joint]["range_min"] + self.limit_margin,
                    self.calib[joint]["range_max"] - self.limit_margin)
            for joint in JOINTS
        }
        self.bus = FeetechBus(self.port, [self.ids[j] for j in JOINTS])
        self.bus.open()
        raw = self._read_positions()
        self.start = {j: float(raw[self.ids[j]]) for j in JOINTS}
        self.goal = dict(self.start)
        self.target = dict(self.start)
        self.step = {j: self.max_step for j in JOINTS}
        self.torque_on = False

        self.create_subscription(PoseStamped, self.pose_topic, self.on_pose, 10)
        self.create_subscription(Bool, self.gripper_topic, self.on_gripper, 10)
        self.create_timer(1.0 / self.rate_hz, self.tick)

        if self.dry_run:
            self.get_logger().warn("DRY RUN: receiving webcam commands but never writing motors.")
        else:
            self.bus.configure_position_mode()
            self.bus.set_acceleration(self.accel)
            self.bus.write_goals({self.ids[j]: self.start[j] for j in JOINTS})
            self.bus.set_torque(True)
            self.torque_on = True
            self.get_logger().warn("LIVE MODE: torque ON, holding startup pose.")
        self.get_logger().info("startup raw: " + ", ".join(f"{j}={self.start[j]:.0f}" for j in JOINTS))

    def _params(self):
        p = self.declare_parameter
        self.dry_run = bool(p("dry_run", True).value)
        self.port = str(p("port", "/dev/ttyACM0").value)
        self.rate_hz = float(p("control_rate_hz", 50.0).value)
        self.max_speed_deg_s = float(p("max_speed_deg_s", 5.0).value)
        self.max_step = deg_s_to_ticks_per_s(self.max_speed_deg_s) / self.rate_hz
        self.accel = int(p("servo_acceleration", 10).value)
        self.limit_margin = int(p("limit_margin_ticks", 10).value)
        self.pose_topic = str(p("pose_topic", "/arm_pick_place/target_pose").value)
        self.gripper_topic = str(p("gripper_topic", "/arm_pick_place/gripper_close").value)
        self.calibration_file = str(p("calibration_file", str(DEFAULT_LIMITS)).value)

        # Camera coordinates must already be in the arm base frame.
        self.pan_front_raw = float(p("pan_front_raw", 1976.0).value)
        self.pan_sign = int(p("pan_sign", -1).value)
        self.shoulder_x_m = float(p("shoulder_x_m", 0.0304).value)
        self.shoulder_z_m = float(p("shoulder_z_m", 0.0).value)
        self.target_side = int(p("target_side", -1).value)
        self.tool_offset_m = float(p("tool_offset_m", 0.035).value)
        self.lift_zero_raw = float(p("lift_zero_raw", 2400.0).value)
        self.elbow_zero_raw = float(p("elbow_zero_raw", 1840.0).value)
        self.wrist_zero_raw = float(p("wrist_zero_raw", 2070.0).value)
        self.lift_sign = int(p("lift_sign", 1).value)
        self.elbow_sign = int(p("elbow_sign", 1).value)
        self.wrist_sign = int(p("wrist_sign", 1).value)
        self.gripper_open_raw = float(p("gripper_open_raw", 3367.0).value)
        self.gripper_close_raw = float(p("gripper_close_raw", 2045.0).value)

    def p(self, name):
        return self.get_parameter(name).value

    def _read_positions(self, attempts=3):
        error = None
        for _ in range(attempts):
            try:
                return self.bus.read_positions()
            except BusError as exc:
                error = exc
                time.sleep(0.03)
        raise error

    def _inside_limits(self, raw):
        return [j for j, value in raw.items()
                if not (math.isfinite(value) and self.limits[j][0] <= value <= self.limits[j][1])]

    def _cartesian_to_raw(self, x, y, z):
        """Solve pan plus a conservative planar IK target for the gripper tip."""
        radius = math.hypot(x, y)
        if radius < 0.03:
            raise ValueError("target is too close to the pan axis")
        pan = pan_to_raw(x, y, self.pan_front_raw, self.pan_sign)
        # Target the wrist before the gripper tip.  The result is clamped only
        # by reachability; raw joint limits are checked separately below.
        horizontal = radius - self.shoulder_x_m
        vertical = z - self.shoulder_z_m
        reach = max(abs(ARM.l1 - ARM.l2) + 0.01,
                    min(ARM.l1 + ARM.l2 - 0.01, math.hypot(horizontal, vertical) - self.tool_offset_m))
        elev = pointing_pitch_deg(x, y, z, self.shoulder_x_m, self.shoulder_z_m,
                                  -70.0, 70.0, self.target_side)
        psi = elev if self.target_side > 0 else 180.0 - elev
        solution = solve_vertical_ik(psi, reach)
        if solution is None:
            raise ValueError("planar IK has no reachable solution")
        lift, elbow, wrist = solution
        return {
            "shoulder_pan": pan,
            "shoulder_lift": phi_to_raw(lift, self.lift_zero_raw, self.lift_sign),
            "elbow_flex": phi_to_raw(elbow, self.elbow_zero_raw, self.elbow_sign),
            "wrist_flex": phi_to_raw(wrist, self.wrist_zero_raw, self.wrist_sign),
        }

    def on_pose(self, msg):
        if msg.header.frame_id not in ("", "base_link"):
            self.get_logger().warn(f"ignored pose in frame {msg.header.frame_id!r}; expected base_link")
            return
        x, y, z = msg.pose.position.x, msg.pose.position.y, msg.pose.position.z
        if not all(math.isfinite(v) for v in (x, y, z)):
            self.get_logger().warn("ignored non-finite pose")
            return
        try:
            raw = self._cartesian_to_raw(x, y, z)
        except ValueError as error:
            self.get_logger().warn(f"IK rejected pose: {error}")
            return
        bad = self._inside_limits(raw)
        if bad:
            details = ", ".join(f"{j}={raw[j]:.0f}" for j in bad)
            self.get_logger().warn(f"IK pose outside safe raw limits: {details}; ignored")
            return
        self.target.update(raw)
        self.step.update(synced_steps({j: self.goal[j] for j in VERTICAL},
                                      {j: self.target[j] for j in VERTICAL}, self.max_step))
        self.get_logger().info("pose accepted: " + ", ".join(f"{j}={raw[j]:.0f}" for j in raw)
                               + (" [dry-run]" if self.dry_run else ""))

    def on_gripper(self, msg):
        raw = self.gripper_close_raw if msg.data else self.gripper_open_raw
        lo, hi = self.limits["gripper"]
        if not lo <= raw <= hi:
            self.get_logger().error(f"gripper target {raw:.0f} outside [{lo:.0f}, {hi:.0f}]")
            return
        self.target["gripper"] = raw
        self.get_logger().info(("close" if msg.data else "open") + f" gripper -> {raw:.0f}"
                               + (" [dry-run]" if self.dry_run else ""))

    def tick(self):
        try:
            self._read_positions()
        except BusError as error:
            self.get_logger().error(f"servo read failed; no new goal written: {error}")
            return
        for joint in JOINTS:
            self.goal[joint] = step_toward(self.goal[joint], self.target[joint], self.step[joint])
        if not self.dry_run:
            try:
                self.bus.write_goals({self.ids[j]: self.goal[j] for j in JOINTS})
            except BusError as error:
                self.get_logger().error(f"servo write failed: {error}")

    def destroy_node(self):
        try:
            if self.torque_on:
                self.bus.set_torque(False)
        finally:
            self.bus.close()
            super().destroy_node()


def main():
    rclpy.init()
    node = PickPlaceArmAdapter()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()
