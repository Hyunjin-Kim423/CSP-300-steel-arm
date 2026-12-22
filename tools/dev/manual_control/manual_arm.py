#!/usr/bin/env python3
"""The app's arm node (dashboard modes 5 / 6): manual control AND the object menu's actions.

Manual control: wrist menu > Debug > Manual control.
Actions: the object menu (ActionMenu) sends /steelarm/action; "motion" plays tools/steelarm/motions/<id>.json
after turning toward the selected object, "point" points at it, then the arm goes back to where it was.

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
  /steelarm/action        (std_msgs/String, JSON, from the app's object menu)
      {"action": "wave", "kind": "motion", "object": "cup"}
        motion: turn toward the object (shoulder_pan), play motions/<action>.json, go back to the pose before
        point:  turn toward the object, lift / elbow at the object-mode ready pose, the wrist aims; hold, go back
        grab:   not yet (the teammate's pick-and-place)
      A new action while one runs replaces it (from where the arm is; it still goes back to the first pose).
  /object_target_point    (geometry_msgs/PointStamped, base_link, mirrored: object_target.py): the selected object.
    The motion's turn: every key pose's shoulder_pan moves by (object pan - first key pose's pan), so the motion
    keeps its own sideways movement. A motion file may set "facing_pan_raw" (the pan at which the recorded motion
    faces "forward", default: its first pose) or "turn": false (play as recorded).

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
from geometry_msgs.msg import PointStamped
from sensor_msgs.msg import JointState
from std_msgs.msg import String

PROJECT = Path(__file__).resolve().parents[2]
sys.path.insert(0, str(PROJECT / "ros2_ws/src/arm_pointer"))
from arm_pointer.feetech_bus import BusError, FeetechBus  # noqa: E402
from arm_pointer.mapping import pan_to_raw, phi_to_raw, raw_to_phi, wrist_aim_phi3  # noqa: E402  (read-only reuse)

JOINTS = ["shoulder_pan", "shoulder_lift", "elbow_flex", "wrist_flex", "wrist_roll", "gripper"]
CALIB = PROJECT / "local/calibration/my_follower_arm.json"
PARAMS = PROJECT / "ros2_ws/src/arm_pointer/config/params.yaml"
# Same layers as the dashboard's object modes (a later file wins): team values, object ready pose, this PC.
PARAM_FILES = [PARAMS, PROJECT / "ros2_ws/src/arm_pointer/config/params_object.yaml",
               PROJECT / "local/arm_object.yaml", PROJECT / "local/arm_local.yaml"]
MOTIONS = [Path(__file__).resolve().parent / "motions", PROJECT / "local/motions"]   # first match wins
TRAVEL_MIN_S = 1.5           # the way to the first pose and back takes at least this long
POINT_HOLD_S = 3.0           # how long "point" stays pointing
OBJECT_MAX_AGE_S = 600.0     # an older selected object is not used for turning
MARGIN = 60                  # ticks inside the calibrated range (same as the pointing node)
RATE_HZ = 50.0
STATE_HZ = 15.0
HEARTBEAT_S = 1.5
ACCELERATION = 30
TICKS_PER_DEG = 4096 / 360.0


def load_params():
    """pointer_node parameters from PARAM_FILES (a later file wins)."""
    p = {}
    try:
        import yaml
    except ImportError:
        return p
    for f in PARAM_FILES:
        try:
            if f.exists():
                p.update((yaml.safe_load(f.read_text()) or {}).get("pointer_node", {}).get("ros__parameters", {}) or {})
        except Exception:
            pass
    return p


class Run:
    """A timed list of moves (pose -> pose), sampled every tick: a motion, a pointing, the way back."""

    def __init__(self, name, start, moves):
        self.name, self.t0, self.segments = name, time.monotonic(), []
        pose, t = dict(start), 0.0
        for target, seconds, ease in moves:
            self.segments.append((t, max(seconds, 1e-3), pose, dict(target), ease))
            pose, t = dict(target), t + max(seconds, 1e-3)
        self.length = t

    def sample(self):
        """(pose, progress 0..1, done)"""
        t = time.monotonic() - self.t0
        for start_t, seconds, a, b, ease in self.segments:
            if t < start_t + seconds:
                s = max(0.0, (t - start_t) / seconds)
                e = 0.5 - 0.5 * math.cos(math.pi * s) if ease else s
                return {j: a[j] + (b[j] - a[j]) * e for j in JOINTS}, t / self.length, False
        return dict(self.segments[-1][3]), 1.0, True


def display_zero_and_sign():
    """For the app's angle display: raw value at 0 deg, and the sign (see params.yaml).
    pan: 0 = front, + = robot's left. lift / elbow / wrist: 0 = URDF "L" pose, + = tilts down. roll: 0 = 2048."""
    p = load_params()
    return {
        "shoulder_pan": (p.get("pan_front_raw", 1976), -p.get("pan_sign", -1)),
        "shoulder_lift": (p.get("lift_zero_raw", 2400), p.get("lift_sign", 1)),
        "elbow_flex": (p.get("elbow_zero_raw", 1840), p.get("elbow_sign", 1)),
        "wrist_flex": (p.get("wrist_zero_raw", 2070), p.get("wrist_sign", 1)),
        "wrist_roll": (2048, 1),
        "gripper": (None, 1),            # shown as % of its range
    }


class ManualArm(Node):
    def __init__(self, port, dry, max_speed, motion_speed):
        super().__init__("manual_arm")
        calib = json.loads(CALIB.read_text())
        self.ids = {j: calib[j]["id"] for j in JOINTS}
        self.limits = {j: (calib[j]["range_min"] + MARGIN, calib[j]["range_max"] - MARGIN) for j in JOINTS}
        self.zero = display_zero_and_sign()
        self.params = load_params()
        self.motion_speed = motion_speed
        self.run = None              # the action being played (Run)
        self.home = None             # the pose before the first action; every action goes back here
        self.object = None           # (x, y, z, time) of the selected object (mirrored, base_link)
        self.action_note = ""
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
        self.create_subscription(String, "/steelarm/action", self.on_action, 10)
        self.create_subscription(PointStamped, "/object_target_point", self.on_object, 10)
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
        if self.run is not None:
            return          # an action is playing: the panel waits
        if cmd.get("home"):
            self.target = {j: self.clamp(j, self.start[j]) for j in JOINTS}
            self.get_logger().info("home: back to the start pose")
        for j, v in (cmd.get("targets") or {}).items():
            if j in self.target and isinstance(v, (int, float)) and math.isfinite(v):
                self.target[j] = self.clamp(j, v)

    def tick(self):
        if self.stopping:
            return
        if self.run is not None:
            pose, progress, done = self.run.sample()
            self.goal = {j: self.clamp(j, pose[j]) for j in JOINTS}
            self.target = dict(self.goal)
            self.action_note = f"{self.run.name} {progress * 100:.0f}%"
            if done:
                self.get_logger().info(f"action done: {self.run.name}")
                self.run = None
                self.home = None
                self.action_note = ""
        elif self.following and time.monotonic() - self.last_cmd > HEARTBEAT_S:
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
            "action": self.action_note,
        }
        self.state_pub.publish(String(data=json.dumps(state)))

    # ---------- object menu actions

    def on_object(self, msg):
        p = msg.point
        if msg.header.frame_id in ("base_link", "") and all(math.isfinite(v) for v in (p.x, p.y, p.z)):
            self.object = (p.x, p.y, p.z, time.monotonic())

    def object_pan(self):
        """shoulder_pan raw that faces the selected object (as pointer_node in object mode), cut to the range;
        None without a recent object."""
        if self.object is None or time.monotonic() - self.object[3] > OBJECT_MAX_AGE_S:
            return None
        x, y = self.object[0], self.object[1]
        if math.hypot(x, y) < float(self.params.get("min_target_radius_m", 0.03)):
            return None
        raw = pan_to_raw(x, y, float(self.params.get("pan_front_raw", 1976)), int(self.params.get("pan_sign", -1)))
        return self.clamp("shoulder_pan", raw)

    def duration(self, a, b, wanted):
        """Seconds for a -> b: as wanted, but no joint faster than the motion speed."""
        biggest = max(abs(b[j] - a[j]) for j in JOINTS) / TICKS_PER_DEG
        return max(wanted, biggest / self.motion_speed)

    def on_action(self, msg):
        try:
            cmd = json.loads(msg.data)
        except ValueError:
            return
        name, kind = str(cmd.get("action", "")), str(cmd.get("kind", ""))
        if not name or self.stopping:
            return
        if self.home is None:
            self.home = dict(self.goal)
        start = dict(self.goal)
        if kind == "motion":
            moves = self.motion_moves(name, start)
        elif kind == "point":
            moves = self.point_moves(start)
        else:
            self.get_logger().warn(f"action {name} ({kind}): not available yet")
            moves = None
        if not moves:
            if self.run is None:
                self.home = None
            return
        # Back to the pose before the first action.
        last = moves[-1][0]
        moves.append((self.home, self.duration(last, self.home, TRAVEL_MIN_S), True))
        self.run = Run(name, start, moves)
        pan = self.object_pan()
        self.get_logger().info(f"action start: {name} ({kind}) for {cmd.get('object', '?')}, "
                               f"{'turning to pan ' + str(round(pan)) if pan is not None else 'no object: no turn'}, "
                               f"{self.run.length:.1f} s")

    def motion_moves(self, name, start):
        path = next((d / f"{name}.json" for d in MOTIONS if (d / f"{name}.json").exists()), None)
        if path is None:
            self.get_logger().warn(f"action {name}: no motion file tools/steelarm/motions/{name}.json")
            return None
        try:
            motion = json.loads(path.read_text())
            keys = [(float(k["seconds"]), {j: float(k["raw"][j]) for j in JOINTS}) for k in motion["keyframes"]]
        except (ValueError, KeyError, TypeError) as e:
            self.get_logger().warn(f"action {name}: bad motion file {path.name} ({e})")
            return None
        if not keys:
            return None
        # Turn toward the object: shift every pose's pan by the same amount (the motion keeps its own pan moves).
        pan = self.object_pan()
        delta = 0.0
        if pan is not None and motion.get("turn", True):
            delta = pan - float(motion.get("facing_pan_raw", keys[0][1]["shoulder_pan"]))
        linear = motion.get("interpolation") == "linear"
        moves, prev = [], start
        for i, (sec, pose) in enumerate(keys):
            pose = dict(pose)
            pose["shoulder_pan"] += delta
            pose = {j: self.clamp(j, pose[j]) for j in JOINTS}
            first = i == 0
            moves.append((pose, self.duration(prev, pose, max(sec, TRAVEL_MIN_S if first else 0.0)), first or not linear))
            prev = pose
        return moves

    def point_moves(self, start):
        """Face the object with the object-mode ready pose (params_object.yaml); the wrist aims at it."""
        pan = self.object_pan()
        if pan is None:
            self.get_logger().warn("action point: no selected object yet")
            return None
        p = self.params
        pose = dict(start)
        pose["shoulder_pan"] = pan
        for j in ("shoulder_lift", "elbow_flex", "wrist_flex"):
            v = p.get(f"ready_{j}_raw", -1)
            if v is not None and float(v) >= 0:
                pose[j] = float(v)
        zero = [float(p.get(f"{n}_zero_raw", 2048)) for n in ("lift", "elbow", "wrist")]
        sign = [int(p.get(f"{n}_sign", 1)) for n in ("lift", "elbow", "wrist")]
        phi1 = raw_to_phi(pose["shoulder_lift"], zero[0], sign[0])
        phi2 = raw_to_phi(pose["elbow_flex"], zero[1], sign[1])
        x, y, z, _ = self.object
        res = wrist_aim_phi3(x, y, z, phi1, phi2, float(p.get("shoulder_x_m", 0.0304)), float(p.get("shoulder_z_m", 0.0)),
                             float(p.get("ik_pitch_min_deg", -40.0)), float(p.get("ik_pitch_max_deg", 50.0)), 1)
        if res is not None:
            pose["wrist_flex"] = phi_to_raw(res[0], zero[2], sign[2])
        pose = {j: self.clamp(j, pose[j]) for j in JOINTS}
        go = self.duration(start, pose, TRAVEL_MIN_S)
        return [(pose, go, True), (pose, POINT_HOLD_S, True)]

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
    ap.add_argument("--max-speed", type=float, default=40.0, help="fastest joint speed in deg/s (manual panel)")
    ap.add_argument("--motion-speed", type=float, default=60.0, help="fastest joint speed in deg/s (menu actions)")
    args = ap.parse_args()
    rclpy.init()
    try:
        node = ManualArm(args.port, args.dry, args.max_speed, args.motion_speed)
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
