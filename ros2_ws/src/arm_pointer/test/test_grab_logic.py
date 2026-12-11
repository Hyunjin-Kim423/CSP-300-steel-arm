import json
import math

from arm_pointer.grab_logic import GrabCommand, GraspConfig, parse_command, plan_grasp
from arm_pointer.mapping import solve_tip_ik, tip_from_shoulder

# Calibrated range of my_follower_arm.json minus 60 ticks (same as pointer_node).
LIMITS = {
    "shoulder_pan": (753, 3208),
    "shoulder_lift": (1003, 3256),
    "elbow_flex": (908, 3025),
    "wrist_flex": (805, 3138),
}


def good_json(**changes):
    data = {"action": "Grab", "object_id": 7, "class_name": "cup", "frame": "quest_world",
            "x": 0.1, "y": 0.2, "z": 0.3, "width": 0.08, "height": 0.1}
    data.update(changes)
    return json.dumps(data)


def cmd(x, y, z, height=0.1, action="Grab"):
    return GrabCommand(action, 1, "cup", "base_link", x, y, z, 0.08, height)


# ---------- parse_command ----------

def test_parse_good_command():
    c, err = parse_command(good_json())
    assert err == "" and c.object_id == 7 and c.class_name == "cup" and c.frame == "quest_world"
    assert (c.x, c.y, c.z, c.width, c.height) == (0.1, 0.2, 0.3, 0.08, 0.1)


def test_parse_rejects_bad_json_and_wrong_shape():
    for text in ("", "not json", "[1, 2]", "null", "42"):
        c, err = parse_command(text)
        assert c is None and err


def test_parse_rejects_missing_or_wrong_type_fields():
    for key in ("action", "class_name", "frame", "object_id", "x", "y", "z", "width", "height"):
        data = json.loads(good_json())
        del data[key]
        assert parse_command(json.dumps(data))[0] is None, key
    for changes in ({"x": "0.1"}, {"object_id": 1.5}, {"object_id": True}, {"x": True}, {"action": ""}, {"class_name": 3}):
        assert parse_command(good_json(**changes))[0] is None, changes


def test_parse_rejects_nan_inf_and_negative_size():
    # Python json writes NaN and Infinity, and reads them back. A position must never be NaN.
    assert parse_command('{"action":"Grab","object_id":1,"class_name":"cup","frame":"f","x":NaN,"y":0,"z":0,"width":0,"height":0}')[0] is None
    assert parse_command('{"action":"Grab","object_id":1,"class_name":"cup","frame":"f","x":0,"y":Infinity,"z":0,"width":0,"height":0}')[0] is None
    assert parse_command(good_json(width=-0.1))[0] is None
    assert parse_command(good_json(height=-0.1))[0] is None


# ---------- plan_grasp ----------

def test_plan_rejects_other_actions():
    plan = plan_grasp(cmd(-0.15, 0.0, -0.1, action="Wave"), GraspConfig())
    assert not plan.ok and "not supported" in plan.reason


def test_plan_front_target_is_reachable_and_the_ik_matches():
    cfg = GraspConfig(limits=LIMITS)
    # 15 cm in front of the arm (-x), a cup 10 cm tall standing on the desk, so its center is 5 cm above the desk.
    plan = plan_grasp(cmd(-0.1804, 0.0, -0.08), cfg)
    assert plan.ok and plan.side == 1
    # The fingertip must really be where we asked (tip height = bottom + half the height = the center here).
    h, v = tip_from_shoulder(*solve_tip_ik(plan.horizontal, plan.vertical, -90.0))
    assert math.isclose(h, 0.15, abs_tol=1e-6) and math.isclose(v, plan.tip_height, abs_tol=1e-6)
    assert set(plan.joint_raw) == {"shoulder_lift", "elbow_flex", "wrist_flex"}


def test_plan_front_target_pan_points_the_other_way():
    cfg = GraspConfig(limits=LIMITS)
    # Straight in front of the arm (-x): the plane is at the pan front value.
    assert math.isclose(plan_grasp(cmd(-0.18, 0.0, -0.08), cfg).pan_raw, cfg.pan_front_raw)
    # A front target is aimed like its mirror point (turned 180 degrees around the pan axis).
    from arm_pointer.mapping import pan_to_raw

    plan = plan_grasp(cmd(-0.18, -0.05, -0.08), cfg)
    assert plan.ok and plan.side == 1
    assert math.isclose(plan.pan_raw, pan_to_raw(0.18, 0.05, cfg.pan_front_raw, cfg.pan_sign))
    # And it is NOT the raw value of the plain atan2(y, x) (that would be a turn of about 180 degrees, outside the range).
    assert not math.isclose(plan.pan_raw, pan_to_raw(-0.18, -0.05, cfg.pan_front_raw, cfg.pan_sign), abs_tol=100)


def test_plan_far_target_is_rejected_with_both_sides_in_the_reason():
    plan = plan_grasp(cmd(-0.9, 0.0, -0.08), GraspConfig(limits=LIMITS))
    assert not plan.ok and "front:" in plan.reason and "back:" in plan.reason and "out of reach" in plan.reason


def test_plan_too_close_to_the_base_axis():
    plan = plan_grasp(cmd(0.01, 0.01, -0.08), GraspConfig(limits=LIMITS))
    assert not plan.ok and "too close" in plan.reason


def test_plan_height_ratio_moves_the_tip_height():
    low = plan_grasp(cmd(-0.18, 0.0, -0.08, height=0.1), GraspConfig(limits=LIMITS, height_ratio=0.25))
    top = plan_grasp(cmd(-0.18, 0.0, -0.08, height=0.1), GraspConfig(limits=LIMITS, height_ratio=1.0))
    assert math.isclose(low.tip_height, -0.08 - 0.025) and math.isclose(top.tip_height, -0.08 + 0.05)


def test_plan_side_order_and_side_filter():
    only_back = plan_grasp(cmd(-0.18, 0.0, -0.08), GraspConfig(limits=LIMITS, sides=(-1,)))
    assert not only_back.ok and "front:" not in only_back.reason     # it never tried the front


def test_plan_pan_limit_is_checked():
    # A target at the side of the arm needs a pan the calibrated range does not have (range is about +-113 degrees).
    cfg = GraspConfig(limits=LIMITS, sides=(1,))
    plan = plan_grasp(cmd(0.18, 0.0, -0.08), cfg)     # behind the base, but we only try the front side: turn 180 degrees
    assert not plan.ok and "pan" in plan.reason


def test_plan_without_limits_still_checks_the_ik():
    assert plan_grasp(cmd(-0.18, 0.0, -0.08), GraspConfig(limits={})).ok
    assert not plan_grasp(cmd(-0.9, 0.0, -0.08), GraspConfig(limits={})).ok


def test_plan_never_returns_nan_joint_values():
    for x in (-0.3, -0.2, -0.1, 0.1, 0.2):
        plan = plan_grasp(cmd(x, 0.05, -0.08), GraspConfig(limits=LIMITS))
        if plan.ok:
            assert all(math.isfinite(v) for v in plan.joint_raw.values())
