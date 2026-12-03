"""Decide if a Grab command from the headset can be done by the arm. No ROS, no hardware. So it is easy to test.

The command is JSON text on /robot/command (std_msgs/String). The position is the center of the object box,
in a ROS frame (for example quest_world). The node changes it to base_link before calling plan_grasp.
Example (meters):
  {"action":"Grab","object_id":7,"class_name":"cup","frame":"quest_world","x":0.1,"y":0.2,"z":0.3,"width":0.08,"height":0.1}
"""
import json
import math
from dataclasses import dataclass, field

from arm_pointer.mapping import (
    in_limits,
    pan_to_raw,
    phi_to_raw,
    solve_tip_ik,
    target_to_arm_plane,
)

# These joints come from the IK. The order is the same as the IK angles (phi1, phi2, phi3).
IK_JOINTS = ("shoulder_lift", "elbow_flex", "wrist_flex")


@dataclass(frozen=True)
class GrabCommand:
    action: str
    object_id: int
    class_name: str
    frame: str
    x: float
    y: float
    z: float
    width: float
    height: float


def _finite_number(value) -> bool:
    # bool is a number in Python, but "true" is not a position.
    return isinstance(value, (int, float)) and not isinstance(value, bool) and math.isfinite(value)


def parse_command(text: str):
    """Returns (GrabCommand, "") or (None, reason)."""
    try:
        data = json.loads(text)
    except (TypeError, ValueError):
        return None, "not valid JSON"
    if not isinstance(data, dict):
        return None, "JSON is not an object"
    for key in ("action", "class_name", "frame"):
        if not isinstance(data.get(key), str) or not data[key]:
            return None, f"'{key}' must be a non-empty string"
    object_id = data.get("object_id")
    if isinstance(object_id, bool) or not isinstance(object_id, int):
        return None, "'object_id' must be an integer"
    for key in ("x", "y", "z", "width", "height"):
        if not _finite_number(data.get(key)):
            return None, f"'{key}' must be a finite number"
    if data["width"] < 0 or data["height"] < 0:
        return None, "'width' and 'height' must not be negative"
    return GrabCommand(data["action"], object_id, data["class_name"], data["frame"],
                       float(data["x"]), float(data["y"]), float(data["z"]),
                       float(data["width"]), float(data["height"])), ""


@dataclass(frozen=True)
class GraspConfig:
    # Same meaning and same values as in pointer_node. Keep them equal.
    shoulder_x: float = 0.0304
    shoulder_z: float = 0.0
    pan_front_raw: float = 1976.0
    pan_sign: int = -1
    min_radius: float = 0.03
    zero_raw: tuple = (2400.0, 1840.0, 2070.0)    # lift, elbow, wrist
    signs: tuple = (1, 1, 1)
    # Direction of the hand in degrees above the horizontal front. -90 = straight down.
    hand_pitch_deg: float = -90.0
    # The fingertip goes to this part of the object height, from the bottom (0 = bottom, 1 = top).
    height_ratio: float = 0.5
    # Which side of the arm to try, in this order. +1 = arm front, -1 = behind the arm (user side).
    sides: tuple = (1, -1)
    # Joint limits in raw ticks, with the safety margin already taken off. None = not checked.
    limits: dict = field(default_factory=dict)


@dataclass(frozen=True)
class GraspPlan:
    ok: bool
    reason: str
    side: int = 0
    pan_raw: float = 0.0
    joint_raw: dict = field(default_factory=dict)
    tip_height: float = 0.0
    horizontal: float = 0.0
    vertical: float = 0.0


def _plan_side(x, y, tip_z, side, cfg):
    # Aim the arm plane at the target. For a target in front of the arm, the plane points the other way,
    # so we turn the point by 180 degrees (the pan limits then decide if the pan can do it).
    ax, ay = (x, y) if side < 0 else (-x, -y)
    pan_raw = pan_to_raw(ax, ay, cfg.pan_front_raw, cfg.pan_sign)
    if cfg.limits and not in_limits(pan_raw, *cfg.limits["shoulder_pan"]):
        return GraspPlan(False, f"pan raw {pan_raw:.0f} outside the limits", side, pan_raw)
    horizontal, vertical = target_to_arm_plane(x, y, tip_z, cfg.shoulder_x, cfg.shoulder_z, side)
    phis = solve_tip_ik(horizontal, vertical, cfg.hand_pitch_deg)
    if phis is None:
        return GraspPlan(False, f"out of reach (horizontal {horizontal * 100:+.0f} cm, vertical {vertical * 100:+.0f} cm)",
                         side, pan_raw, {}, tip_z, horizontal, vertical)
    raws = {j: phi_to_raw(p, z, s) for j, p, z, s in zip(IK_JOINTS, phis, cfg.zero_raw, cfg.signs)}
    if cfg.limits:
        for j, raw in raws.items():
            if not (math.isfinite(raw) and in_limits(raw, *cfg.limits[j])):
                return GraspPlan(False, f"{j} raw {raw:.0f} outside the limits", side, pan_raw, raws,
                                 tip_z, horizontal, vertical)
    return GraspPlan(True, "reachable", side, pan_raw, raws, tip_z, horizontal, vertical)


def plan_grasp(cmd: GrabCommand, cfg: GraspConfig) -> GraspPlan:
    """Can the arm grasp the object from above? cmd must be in base_link. It never moves anything.

    The result is the first side in cfg.sides that works. If none works, the reason lists every side.
    """
    if cmd.action != "Grab":
        return GraspPlan(False, f"action '{cmd.action}' is not supported")
    if math.hypot(cmd.x, cmd.y) < cfg.min_radius:
        return GraspPlan(False, "object is too close to the base axis")
    # cmd.z is the center of the object. The tip goes to height_ratio of the height, from the bottom.
    tip_z = cmd.z + (cfg.height_ratio - 0.5) * cmd.height
    tried = []
    for side in cfg.sides:
        plan = _plan_side(cmd.x, cmd.y, tip_z, side, cfg)
        if plan.ok:
            return plan
        tried.append(f"{'front' if side > 0 else 'back'}: {plan.reason}")
    return GraspPlan(False, "; ".join(tried), tip_height=tip_z)
