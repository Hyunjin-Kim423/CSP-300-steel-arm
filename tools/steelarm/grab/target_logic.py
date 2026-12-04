"""Check a "grab" from the app menu and say where the object is for the arm. No ROS, no hardware."""
import json
import math
import sys
from pathlib import Path

sys.path.insert(0, str(Path(__file__).resolve().parents[3] / "ros2_ws/src/arm_pointer"))
from arm_pointer.mapping import pan_to_raw

CLASSES = ("bottle",)
# the app sends the selected object 10 times a second, so an old one means it is lost
MAX_AGE_S = 1.0
# same values as params.yaml. pan_front_raw is not verified well yet
PAN_FRONT_RAW, PAN_SIGN = 1976.0, -1
# the taught grab place (grab_cap.py): pan raw, and distance of the tip from the pan axis
TAUGHT_PAN_RAW, TAUGHT_DIST_M = 1505.0, 0.344
# same limits as grab_cap.py
MAX_SHIFT_TICKS = 300
MIN_EXTRA_M, MAX_EXTRA_M = -0.07, 0.035


def parse_grab(text):
    """Object name if the message is a grab, or None."""
    try:
        data = json.loads(text)
        if data.get("kind") != "grab":
            return None
        return str(data.get("object", ""))
    except (TypeError, ValueError, AttributeError):
        return None


def check_target(name, base_xyz, age_s):
    """(ok, text). base_xyz is the selected object in base_link (meters), or None."""
    if name not in CLASSES:
        return False, f"'{name}' is not supported (only {', '.join(CLASSES)})"
    if base_xyz is None or age_s is None:
        return False, "no selected object position"
    if age_s > MAX_AGE_S:
        return False, f"selected object position is old ({age_s:.1f} s), it may be lost"
    x, y, z = base_xyz
    if not all(math.isfinite(v) for v in base_xyz):
        return False, "position is not a number"
    dist = math.hypot(x, y)
    # the arm front is -x of base_link, so turn the point by 180 degrees
    shift = pan_to_raw(-x, -y, PAN_FRONT_RAW, PAN_SIGN) - TAUGHT_PAN_RAW
    extra = dist - TAUGHT_DIST_M
    where = (f"x {x * 100:+.1f}  y {y * 100:+.1f}  z {z * 100:+.1f} cm, {dist * 100:.1f} cm from the pan axis, "
             f"pan {shift:+.0f} ticks and distance {extra * 100:+.1f} cm from the taught place")
    if abs(shift) > MAX_SHIFT_TICKS:
        return False, "too far to the side: " + where
    if not MIN_EXTRA_M <= extra <= MAX_EXTRA_M:
        return False, ("too far: " if extra > 0 else "too near: ") + where
    return True, where
