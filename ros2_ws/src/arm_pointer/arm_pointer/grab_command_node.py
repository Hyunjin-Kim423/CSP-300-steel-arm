"""Receive a Grab command from the headset and say if the arm can reach it. THIS NODE NEVER MOVES THE ARM.

/robot/command (std_msgs/String, JSON): the object position (center of the box) in a ROS frame, for example quest_world.
This node changes it to base_link with TF, asks grab_logic.plan_grasp, then logs the result
and publishes it on /robot/status (std_msgs/String, JSON).
"""
import json
from pathlib import Path

import rclpy
from geometry_msgs.msg import PointStamped
from rclpy.executors import ExternalShutdownException
from rclpy.node import Node
from rclpy.time import Time
from std_msgs.msg import String
from tf2_geometry_msgs import do_transform_point
from tf2_ros import Buffer, TransformException, TransformListener

from arm_pointer.grab_logic import GraspConfig, parse_command, plan_grasp

DEFAULT_CALIB = "~/.cache/huggingface/lerobot/calibration/robots/so_follower/my_follower_arm.json"


class GrabCommandNode(Node):
    def __init__(self):
        super().__init__("grab_command_node")
        self.base_frame = self.declare_parameter("base_frame", "base_link").value
        self.cfg = self._make_config()
        self.buffer = Buffer()
        self.listener = TransformListener(self.buffer, self)
        self.pub = self.create_publisher(String, "robot/status", 10)
        self.create_subscription(String, "robot/command", self.on_command, 10)
        self.get_logger().info("Waiting for /robot/command. This node only checks, it never moves the arm.")

    def _make_config(self):
        p = self.declare_parameter
        margin = int(p("limit_margin_ticks", 60).value)
        calib_file = p("calibration_file", "").value or DEFAULT_CALIB
        # Joint limits are the calibrated range minus the margin (same as pointer_node).
        limits = {}
        try:
            calib = json.loads(Path(calib_file).expanduser().read_text())
            for joint in ("shoulder_pan", "shoulder_lift", "elbow_flex", "wrist_flex"):
                limits[joint] = (calib[joint]["range_min"] + margin, calib[joint]["range_max"] - margin)
        except (OSError, ValueError, KeyError) as e:
            self.get_logger().warn(f"joint limits NOT checked, cannot read calibration ({calib_file}): {e}")
            limits = {}
        return GraspConfig(
            shoulder_x=float(p("shoulder_x_m", 0.0304).value),
            shoulder_z=float(p("shoulder_z_m", 0.0).value),
            pan_front_raw=float(p("pan_front_raw", 1976).value),
            pan_sign=int(p("pan_sign", -1).value),
            min_radius=float(p("min_target_radius_m", 0.03).value),
            zero_raw=tuple(float(p(f"{n}_zero_raw", 2048).value) for n in ("lift", "elbow", "wrist")),
            signs=tuple(int(p(f"{n}_sign", 1).value) for n in ("lift", "elbow", "wrist")),
            hand_pitch_deg=float(p("hand_pitch_deg", -90.0).value),
            height_ratio=float(p("grasp_height_ratio", 0.5).value),
            sides=tuple(int(s) for s in p("sides", [1, -1]).value),
            limits=limits,
        )

    def on_command(self, msg: String):
        # An exception in a callback stops the whole node. A bad command must never do that.
        try:
            self.handle_command(msg.data)
        except Exception as e:  # noqa: BLE001
            self.get_logger().error(f"command failed with {type(e).__name__}: {e}")
            self.pub.publish(String(data=json.dumps({"status": "rejected", "reason": f"internal error: {e}"})))

    def handle_command(self, text: str):
        cmd, error = parse_command(text)
        if cmd is None:
            self.reply(None, "rejected", f"bad command: {error}")
            return
        base = self.to_base_frame(cmd)
        if isinstance(base, str):
            self.reply(cmd, "rejected", base)
            return
        # Use the same command, but with the base_link position.
        base_cmd = type(cmd)(cmd.action, cmd.object_id, cmd.class_name, self.base_frame,
                             base.x, base.y, base.z, cmd.width, cmd.height)
        plan = plan_grasp(base_cmd, self.cfg)
        extra = {"base_xyz": [round(base.x, 4), round(base.y, 4), round(base.z, 4)]}
        if plan.ok:
            extra.update(side="front" if plan.side > 0 else "back", pan_raw=round(plan.pan_raw),
                         joint_raw={j: round(v) for j, v in plan.joint_raw.items()},
                         tip_height=round(plan.tip_height, 4))
            self.reply(cmd, "reachable", "checked only, the arm was not moved", extra)
        else:
            self.reply(cmd, "rejected", plan.reason, extra)

    def to_base_frame(self, cmd):
        """Returns the point in base_link, or a reason (str) if it fails."""
        point = PointStamped()
        point.header.frame_id = cmd.frame
        point.point.x, point.point.y, point.point.z = cmd.x, cmd.y, cmd.z
        if cmd.frame == self.base_frame:
            return point.point
        try:
            # No waiting: the TF listener runs in this node's executor, so waiting here would block TF reception.
            tf = self.buffer.lookup_transform(self.base_frame, cmd.frame, Time())
        except TransformException as e:
            return f"no TF {self.base_frame} <- {cmd.frame}: {e}"
        return do_transform_point(point, tf).point

    def reply(self, cmd, status, reason, extra=None):
        out = {"status": status, "reason": reason}
        if cmd is not None:
            out.update(object_id=cmd.object_id, class_name=cmd.class_name)
        out.update(extra or {})
        text = f"{status}: {reason}" + (f" | {json.dumps(extra)}" if extra else "")
        # rclpy does not allow info() and warn() from the same line. So there are two lines.
        if status == "reachable":
            self.get_logger().info(text)
        else:
            self.get_logger().warn(text)
        self.pub.publish(String(data=json.dumps(out)))


def main(args=None):
    rclpy.init(args=args)
    node = GrabCommandNode()
    try:
        rclpy.spin(node)
    except (KeyboardInterrupt, ExternalShutdownException):
        pass
    finally:
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == "__main__":
    main()
