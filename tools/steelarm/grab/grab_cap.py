"""Go to the "back" pose, go straight in to the cap, close, lift a little, put back, come out.
THIS MOVES THE ARM AND THE GRIPPER (torque ON). The camera is not used yet.

Poses come from teach_pose.py: taught_bottle_back.json and taught_bottle_grab.json
At the back pose the camera looks for the cap and the pan turns until the cap is at the taught
place in the picture. Then the cap size gives the distance, and the straight path is made longer
or shorter. Run "measure" one time first, with the bottle at the place that worked.
Start from the FOLDED REST pose and stay next to the arm.

Options:  dry     only print the path, never opens the port
          measure bottle at the working place: learn cap size vs distance (goes in about 7 cm only)
          look    go to the back pose, aim with the camera, print the distance, then come back
          nocam   do not use the camera (empty always does this)
         found   go where find_bottle.py saw the bottle (found.json: pan and distance), no cap camera
         short=-2.5 with found: cm to stop before the bottle. Minus goes deeper (-3 to 8)
                 -2.5 lifted the bottle (2026-12-04). short=4 only goes near, no closing
         left=0.2 with found: move the aim this many INCHES to the left, seen from behind the arm
         step    go about 2 cm, look again, fix distance and pan, and repeat while the whole cap is seen
                 "look step" does the same but does not do the last part and does not grab
          empty   no closing and no lift. Use it first WITHOUT the bottle
          lift=2  cm to lift (at most 8)     hold=3   seconds to stay up
          speed=30 (deg/s near the bottle, at most 30)
         travel=45 (deg/s for the moves away from the bottle, at most 45)       close=2250  gripper closing target
          high=3.4  raise the grab pose by this many cm (-3 to 6)
Ctrl+C once: put down, let go, come out the same way. Ctrl+C twice: torque off NOW.
"""
import json
import math
import os
import signal
import sys
import time
from pathlib import Path

import cv2

from cap_find import draw, find_cap

# taught poses and camera numbers are saved next to this file
HERE = Path(__file__).resolve().parent
sys.path.insert(0, str(HERE.parents[2] / "ros2_ws/src/arm_pointer"))
from arm_pointer.feetech_bus import BusError, FeetechBus
from arm_pointer.mapping import (deg_s_to_ticks_per_s, phi_to_raw, raw_to_phi, segment_pitches, solve_tip_ik,
                                 step_toward, synced_steps, tip_from_shoulder)

# Same model values as teach_pose.py (fitted 2026-11-16).
ZERO = {"shoulder_lift": 2052.0, "elbow_flex": 2131.0, "wrist_flex": 2032.0}
LIMIT_MARGIN = 60
REST_LIFT, REST_ELBOW, REST_TOLERANCE = 960, 3070, 250
MAX_SPEED_DEG_S = 30.0
MAX_TRAVEL_DEG_S = 45.0
# these moves are away from the bottle, so they can be faster
TRAVEL_MOVES = ("open gripper", "pan", "to back pose", "return arm", "return pan", "return gripper")
MAX_LIFT_CM = 8.0
RATE_HZ = 50
ACCELERATION = 20
STALL_TICKS = 300
STALL_SECONDS = 1.0
MAX_TEMP_C = 55
# distance between two points on the straight path
PATH_STEP_M = 0.01
# the motors stop short because of the weight. most extra ticks we give to fix it
MAX_TRIM = 120.0
# the cap stops the gripper near 2310. a bigger value means something thicker, like the label
CAP_MAX_RAW = 2420
# the real arm goes lower than the model. with this value the bottle was lifted (2026-12-03)
DEFAULT_HIGH_CM = 3.4
# camera correction of the pan
PROBE_TICKS = 40          # small test turn, to learn which way the picture moves
MAX_SHIFT_TICKS = 300     # most the pan may change from the taught pan (about 26 deg)
# if the cap is not in the picture, look at these pan changes one by one
SEARCH_TICKS = (120, -120, 240, -240)
X_TOLERANCE = 0.035       # close enough, as a part of the picture width (small turns do not show)
# how much nearer or farther than the taught place we can go (meters). reach ends near 39 cm from the base
MIN_EXTRA_M = -0.07
MAX_EXTRA_M = 0.05
DISTANCE_FILE = HERE / "cap_distance.json"
# step option
STEP_POINTS = 2           # path points (about 2 cm) between two looks
NEAR_M = 0.11             # nearer than this, the top of the cap goes out of the picture
MAX_JUMP_M = 0.03         # a bigger change than this from one look is a wrong reading
PAN_SLOPE = -0.0035       # picture x change for one pan tick (seen on the arm 2026-12-04)
MAX_STEP_PAN = 25         # most pan ticks changed after one look
# Gripper values measured 2026-11-30: open end 3372, closed end 2024, bottle cap touched at 2310.
OPEN_RAW = 3300
CLOSE_RAW = 2250
SETTLE_SECONDS = 1.0      # time for the gripper to squeeze before the lift

NAMES = ["shoulder_pan", "shoulder_lift", "elbow_flex", "wrist_flex", "wrist_roll", "gripper"]
ARM = ["shoulder_lift", "elbow_flex", "wrist_flex"]


class Stop(Exception):
    pass


class Blocked(Exception):
    pass


opts = {a.split("=")[0]: (a.split("=")[1] if "=" in a else True) for a in sys.argv[1:]}
dry = "dry" in opts
empty = "empty" in opts
use_found = "found" in opts
short_cm = float(opts.get("short", -2.5)) if use_found else 0.0
if not -3.0 <= short_cm <= 8.0:
    sys.exit("short must be between -3 and 8 cm. Nothing was moved.")
# the arm ended a bit to the right of the bottle (seen on the arm 2026-12-04)
left_in = float(opts.get("left", 0.2))
if not -1.0 <= left_in <= 1.0:
    sys.exit("left must be between -1 and 1 inch. Nothing was moved.")
# stopping before the bottle: closing would only catch air
empty = empty or short_cm > 0
look = "look" in opts
measure = "measure" in opts
use_cam = not empty and "nocam" not in opts and not use_found
step_mode = "step" in opts and use_cam and not measure
speed = min(float(opts.get("speed", 30.0)), MAX_SPEED_DEG_S)
travel = min(float(opts.get("travel", MAX_TRAVEL_DEG_S)), MAX_TRAVEL_DEG_S)
hold_s = float(opts.get("hold", 1.0))
lift_cm = float(opts.get("lift", 2.0))
if not (0.5 <= lift_cm <= MAX_LIFT_CM):
    sys.exit(f"lift must be between 0.5 and {MAX_LIFT_CM:g} cm.")
# The gripper closing target. A bigger number = less squeeze. The default is for the bottle cap.
close_raw = float(opts.get("close", CLOSE_RAW))


def load_pose(pose_name):
    raw = json.load(open(HERE / f"taught_{pose_name}.json"))["raw"]
    return {j: float(raw[j]) for j in ["shoulder_pan"] + ARM}


# tip position (forward, up) and hand angle from the model
def model_point(pose):
    phi = [raw_to_phi(pose[j], ZERO[j]) for j in ARM]
    horizontal, vertical = tip_from_shoulder(*phi)
    return horizontal, vertical, segment_pitches(*phi)[2]


def model_raw(point):
    phi = solve_tip_ik(*point)
    if phi is None:
        sys.exit(f"The model says a point of the path is out of reach: {point}. Nothing was moved.")
    return [phi_to_raw(p, ZERO[j]) for j, p in zip(ARM, phi)]


# points between a and b, not including a
def line(a, b):
    count = max(1, int(((b[0] - a[0]) ** 2 + (b[1] - a[1]) ** 2) ** 0.5 / PATH_STEP_M) + 1)
    return [tuple(a[k] + (b[k] - a[k]) * i / count for k in range(3)) for i in range(1, count + 1)]


back = load_pose("bottle_back")
grab = load_pose("bottle_grab")
# build() is called many times, so keep the taught pan before any camera shift
taught_grab_pan = grab["shoulder_pan"]
# where the cap was in the picture when the back pose was taught (x, y, width, height)
target_cap = json.load(open(HERE / "taught_bottle_back.json")).get("cap")
if use_cam and target_cap is None:
    sys.exit("taught_bottle_back.json has no cap position. Teach it again with the camera. Nothing was moved.")
high_cm = float(opts.get("high", DEFAULT_HIGH_CM))
if not (-3.0 <= high_cm <= 6.0):
    sys.exit("high must be between -3 and 6 cm. Nothing was moved.")
if high_cm:
    h, v, angle = model_point(grab)
    for j, low, up in zip(ARM, model_raw((h, v, angle)), model_raw((h, v + high_cm / 100.0, angle))):
        grab[j] += up - low
back_point = model_point(back)
grab_point = model_point(grab)

# the model can be a bit different from the taught raw, so fix both ends to the taught raw
start_error = [back[j] - r for j, r in zip(ARM, model_raw(back_point))]
end_error = [grab[j] - r for j, r in zip(ARM, model_raw(grab_point))]


# make the path for a bottle that is "extra" meters farther than the taught place
def build(extra):
    end_point = (grab_point[0] + extra, grab_point[1], grab_point[2])
    # first go forward and down to the cap height, then go straight and level.
    # going only down at the back place is outside the shoulder_lift range
    level_point = (back_point[0] + 0.05, end_point[1], end_point[2])
    points = [back_point] + line(back_point, level_point) + line(level_point, end_point)
    new_path = []
    for i, point in enumerate(points):
        t = i / (len(points) - 1)
        pose = {"shoulder_pan": back["shoulder_pan"] + (taught_grab_pan - back["shoulder_pan"]) * t}
        for j, r, e0, e1 in zip(ARM, model_raw(point), start_error, end_error):
            pose[j] = r + e0 * (1 - t) + e1 * t
        new_path.append(pose)
    new_grab = dict(new_path[-1])
    # lifted pose: only the change from the model is added
    up_point = (end_point[0], end_point[1] + lift_cm / 100.0, end_point[2])
    new_lifted = dict(new_grab)
    for j, low, up in zip(ARM, model_raw(end_point), model_raw(up_point)):
        new_lifted[j] = new_grab[j] + up - low
    return new_path, new_grab, new_lifted


path, grab, lifted = build(0.0)

distance = None
if use_cam and not measure:
    if not os.path.exists(DISTANCE_FILE):
        sys.exit("No cap_distance.json yet. Run with measure one time first. Nothing was moved.")
    distance = json.load(open(DISTANCE_FILE))

# The dashboard (modes 7 / 8) gives the calibration file and the port of the PC it runs on.
calib = json.load(open(os.path.expanduser(os.environ.get(
    "SO101_CALIB", "~/.cache/huggingface/lerobot/calibration/robots/so_follower/my_follower_arm.json"))))


# True if the whole path and the lift are reachable and inside the safe range
def fits(extra):
    try:
        check_path, _, check_lifted = build(extra)
    except SystemExit:
        return False
    for point in check_path + [check_lifted]:
        for j in ["shoulder_pan"] + ARM:
            if not calib[j]["range_min"] + LIMIT_MARGIN <= point[j] <= calib[j]["range_max"] - LIMIT_MARGIN:
                return False
    return True


if not fits(0.0):
    sys.exit("The taught path is out of reach or outside the safe range (check lift= and high=). Nothing was moved.")
# find how near and far we can go, in 5 mm steps, before any torque
reach = [0.0, 0.0]
for side, step, limit in ((0, -0.005, MIN_EXTRA_M), (1, 0.005, MAX_EXTRA_M)):
    while abs(reach[side] + step) <= abs(limit) + 1e-9 and fits(reach[side] + step):
        reach[side] += step
if distance is not None:
    print(f"Distance can change {reach[0] * 100:+.1f} ~ {reach[1] * 100:+.1f} cm from the taught place")

# use the place from find_bottle.py. everything is checked here, before any torque
if use_found:
    if not os.path.exists(HERE / "found.json"):
        sys.exit("No found.json. Run find_bottle.py first. Nothing was moved.")
    seen_at = json.load(open(HERE / "found.json"))
    age = time.time() - seen_at["time"]
    if age > 600:
        sys.exit(f"found.json is old ({age / 60:.0f} min). Run find_bottle.py again. Nothing was moved.")
    if not seen_at["sure"]:
        sys.exit("find_bottle.py was not sure about the distance. Nothing was moved.")
    # distance of the taught grab place from the base center (m)
    taught_m = model_point(grab)[0] + 0.0304
    extra = seen_at["inch"] * 0.0254 - taught_m
    if not reach[0] - 0.005 <= extra <= reach[1] + 0.005:
        sys.exit(f"The bottle at {seen_at['inch']:.1f} inch is " + ("too FAR" if extra > 0 else "too NEAR")
                 + f". The arm can grab {(taught_m + reach[0]) / 0.0254:.1f} ~ {(taught_m + reach[1]) / 0.0254:.1f} inch."
                 + " Nothing was moved.")
    extra = min(reach[1], max(reach[0], extra)) - short_cm / 100.0
    # going deeper can leave the reach, so check the real end point too
    if not fits(extra):
        sys.exit("The end point is out of reach (bottle too far for this short=). Nothing was moved.")
    # left is a smaller pan number
    left_ticks = math.atan2(left_in * 0.0254, seen_at["inch"] * 0.0254) * 4096 / (2 * math.pi)
    shift = seen_at["pan"] - left_ticks - back["shoulder_pan"]
    new_path, new_grab, new_lifted = build(extra)
    path, grab, lifted = new_path, new_grab, new_lifted
    for point in path + [grab, lifted]:
        point["shoulder_pan"] += shift
        if not calib["shoulder_pan"]["range_min"] + LIMIT_MARGIN <= point["shoulder_pan"] <= calib["shoulder_pan"]["range_max"] - LIMIT_MARGIN:
            sys.exit("The pan is outside the safe range. Nothing was moved.")
    print(f"FOUND bottle: {seen_at['inch']:.1f} inch, pan {seen_at['pan']:.0f}. Stop point {short_cm:g} cm before it (minus = deeper), {left_in:g} inch to the left ({left_ticks:.0f} ticks).")

print(f"Path: {len(path)} points")
for i in sorted(set(list(range(0, len(path), 5)) + [len(path) - 1])):
    p = path[i]
    forward, height, angle = model_point(p)
    print(f"  {i:3d}  from base {forward * 100 + 3.04:5.1f} cm  above desk {height * 100 + 11.94:5.1f} cm  hand {angle:4.0f} deg   "
          + "  ".join(f"{p[j]:.0f}" for j in ["shoulder_pan"] + ARM))
print("Lifted: " + "  ".join(f"{j}={lifted[j]:.0f}" for j in ARM))
grip_lo, grip_hi = calib["gripper"]["range_min"] + 30, calib["gripper"]["range_max"] - 30
if not (grip_lo <= close_raw <= grip_hi):
    sys.exit(f"close = {close_raw:.0f} is outside the safe range {grip_lo}..{grip_hi}. Nothing was moved.")
print(f"Gripper open {OPEN_RAW}, close {close_raw:.0f}. Speed {travel:g} deg/s (near the bottle {speed:g}), hold {hold_s:g} s.")
if dry:
    sys.exit(0)

ids = {j: calib[j]["id"] for j in NAMES}
bus = FeetechBus(os.environ.get("SO101_PORT", "/dev/so101_follower"), list(ids.values()))
bus.open()
cam = None
if use_cam:
    # same camera settings as cam_check.py
    cam = cv2.VideoCapture(0, cv2.CAP_V4L2)
    cam.set(cv2.CAP_PROP_FOURCC, cv2.VideoWriter_fourcc(*"MJPG"))
    cam.set(cv2.CAP_PROP_FRAME_WIDTH, 320)
    cam.set(cv2.CAP_PROP_FRAME_HEIGHT, 240)
    if not cam.read()[0]:
        bus.close()
        sys.exit("Cannot read the camera. Attach it, or use nocam. Nothing was moved.")
torque_on = False
state = {"closed": False, "lifted": False, "reached": None}
trim = {j: 0.0 for j in ARM}
signals = {"count": 0}


def on_signal(signum, frame):
    signals["count"] += 1
    if signals["count"] == 1:
        raise Stop()
    raise KeyboardInterrupt()


signal.signal(signal.SIGINT, on_signal)
signal.signal(signal.SIGTERM, on_signal)


def drop_old_bytes():
    # After a bus error, old bytes can stay in the input buffer and shift the next answers.
    bus._port.ser.reset_input_buffer()


def read_byte(motor_id, addr):
    value, result, _ = bus._ph.read1ByteTxRx(bus._port, motor_id, addr)
    if result != 0:
        raise BusError(f"read of motor {motor_id} addr {addr} failed")
    return value


def read_pose():
    # A single missing answer should not stop the arm. Try again a few times.
    for attempt in range(3):
        try:
            pos = bus.read_positions()
            return {j: float(pos[ids[j]]) for j in NAMES}
        except BusError:
            if attempt == 2:
                raise
            drop_old_bytes()
            time.sleep(0.02)


def send(goal):
    bus.write_goals({ids[j]: goal[j] for j in NAMES})


def move(goal, end, joints, label):
    """Move the goal toward end at the speed limit. The joints move together and arrive at the same time."""
    max_step = deg_s_to_ticks_per_s(travel if label in TRAVEL_MOVES else speed) / RATE_HZ
    blocked_since = None
    while any(abs(end[j] - goal[j]) > 0.5 for j in joints):
        steps = synced_steps({j: goal[j] for j in joints}, {j: end[j] for j in joints}, max_step)
        for j in joints:
            goal[j] = step_toward(goal[j], end[j], steps[j])
        send(goal)
        pos = read_pose()
        if any(abs(goal[j] - pos[j]) > STALL_TICKS for j in joints):
            blocked_since = blocked_since or time.monotonic()
            if time.monotonic() - blocked_since > STALL_SECONDS:
                raise Blocked(f"a joint cannot follow its goal while '{label}'")
        else:
            blocked_since = None
        time.sleep(1.0 / RATE_HZ)


def hold(goal, seconds):
    end_at = time.monotonic() + seconds
    while time.monotonic() < end_at:
        send(goal)
        time.sleep(1.0 / RATE_HZ)


def torque_values():
    # The torque register is 0 or 1. Any other number is a broken answer, so read again.
    for attempt in range(4):
        drop_old_bytes()
        values = {j: read_byte(ids[j], 40) for j in NAMES}
        if all(v in (0, 1) for v in values.values()):
            return values
        time.sleep(0.2)
    raise BusError(f"torque register gives strange values: {values}")


# look at several pictures and use the middle value, so one bad picture does not matter
def see_cap(goal):
    hold(goal, 0.5)
    seen = []
    # the first pictures can be old ones from the buffer
    for _ in range(6):
        cam.read()
    for _ in range(5):
        ok, img = cam.read()
        found = find_cap(img) if ok else None
        if found:
            seen.append(found)
    send(goal)
    # keep the last picture with the box, to check what was found
    if ok:
        cv2.imwrite(str(HERE / "cap_aim.jpg"), draw(img, found))
    if len(seen) < 3:
        return None
    return [sorted(v[k] for v in seen)[len(seen) // 2] for k in range(4)]


def turn_pan(goal, pan):
    move(goal, {**goal, "shoulder_pan": pan}, ["shoulder_pan"], "camera pan")


# turn the pan until the cap is at the taught x. returns the change from the taught pan, or None
def aim(goal):
    base = back["shoulder_pan"]
    start_shift = 0
    first = see_cap(goal)
    if first is None:
        print("CAMERA: no cap yet, looking left and right...", flush=True)
        for start_shift in SEARCH_TICKS:
            turn_pan(goal, base + start_shift)
            first = see_cap(goal)
            if first is not None:
                break
    if first is None:
        print("CAMERA: no cap in the picture.", flush=True)
        return None
    print(f"CAMERA: cap x {first[0]:.3f} (target {target_cap[0]:.3f}), width {first[2]:.3f} (target {target_cap[2]:.3f})", flush=True)

    # already in the middle, so no turn is needed
    if abs(first[0] - target_cap[0]) <= X_TOLERANCE:
        print(f"CAMERA: already centered, pan changed {start_shift:+.0f} ticks.", flush=True)
        return float(start_shift)

    # turn a little and see how much the cap moves for one tick
    probe = PROBE_TICKS if first[0] < 0.5 else -PROBE_TICKS
    turn_pan(goal, base + start_shift + probe)
    second = see_cap(goal)
    if second is None:
        probe = -probe
        turn_pan(goal, base + start_shift + probe)
        second = see_cap(goal)
    if second is None or abs(second[0] - first[0]) < 0.04:
        print("CAMERA: cannot see the cap move with the pan.", flush=True)
        return None
    slope = (second[0] - first[0]) / probe

    shift, found = start_shift + probe, second
    last_shift, last_x = start_shift, first[0]
    for _ in range(10):
        # measure the ratio again from the last turn, because it changes with the distance
        if abs(shift - last_shift) >= 8:
            new_slope = (found[0] - last_x) / (shift - last_shift)
            if new_slope * slope > 0 and abs(found[0] - last_x) >= 0.02:
                slope = new_slope
        last_shift, last_x = shift, found[0]
        error = found[0] - target_cap[0]
        if abs(error) <= X_TOLERANCE:
            break
        shift -= 0.7 * error / slope
        if abs(shift) > MAX_SHIFT_TICKS:
            print("CAMERA: the bottle is too far to the side.", flush=True)
            return None
        turn_pan(goal, base + shift)
        found = see_cap(goal)
        if found is None:
            print("CAMERA: lost the cap.", flush=True)
            return None
        print(f"  pan {shift:+.0f}  cap x {found[0]:.3f}  width {found[2]:.3f}", flush=True)
    else:
        print("CAMERA: could not center the cap.", flush=True)
        return None

    print(f"CAMERA: pan changed {shift:+.0f} ticks, cap x {found[0]:.3f}, width {found[2]:.3f}", flush=True)
    return shift


# the width is only right when the whole cap is inside the picture
def whole_cap(goal):
    found = see_cap(goal)
    if found is None:
        return None
    x, y, w, h = found
    if x - w / 2 < 0.01 or x + w / 2 > 0.99 or y - h / 2 < 0.01 or y + h / 2 > 0.99:
        print("CAMERA: a part of the cap is outside the picture.", flush=True)
        return None
    return found


# move forward a few cm and see how the cap grows. 1/width gets smaller in a straight line
def learn_distance(goal):
    samples = []
    seen = []
    for i in range(len(path)):
        forward = model_point(path[i])[0] - back_point[0]
        if forward > 0.075:
            break
        follow(goal, [i], "measure")
        if i % 2 == 0:
            found = whole_cap(goal)
            if found:
                samples.append((forward, 1.0 / found[2]))
                seen.append((found[2], found[0]))
                print(f"  forward {forward * 100:4.1f} cm  width {found[2]:.3f}", flush=True)
    if len(samples) < 3 or samples[-1][0] - samples[0][0] < 0.035:
        print("MEASURE: not enough good pictures. Nothing saved.", flush=True)
        return
    # least squares line: 1/width = a - k * forward
    n = len(samples)
    mx = sum(x for x, _ in samples) / n
    my = sum(y for _, y in samples) / n
    k = -sum((x - mx) * (y - my) for x, y in samples) / sum((x - mx) ** 2 for x, _ in samples)
    if k <= 0:
        print("MEASURE: the cap did not get bigger. Nothing saved.", flush=True)
        return
    d0 = (my + k * mx) / k
    if not 0.08 <= d0 <= 0.35:
        print(f"MEASURE: strange distance {d0 * 100:.1f} cm. Nothing saved.", flush=True)
        return
    # line: cap x = a + xw * width. it tells where the cap should be when we are nearer
    mw = sum(w for w, _ in seen) / n
    mc = sum(x for _, x in seen) / n
    xw = sum((w - mw) * (x - mc) for w, x in seen) / sum((w - mw) ** 2 for w, _ in seen)
    with open(DISTANCE_FILE, "w") as f:
        json.dump({"k": k, "d0": d0, "xw": xw}, f)
    print(f"MEASURE: saved. camera to cap at the taught place = {d0 * 100:.1f} cm", flush=True)


# make the path again for this distance and turn it to this pan. False if the pan is not safe
def use_path(extra, shift):
    new_path, new_grab, new_lifted = build(extra)
    path[:] = new_path
    grab.update(new_grab)
    lifted.update(new_lifted)
    for point in path + [grab, lifted]:
        point["shoulder_pan"] += shift
    lo, hi = calib["shoulder_pan"]["range_min"] + LIMIT_MARGIN, calib["shoulder_pan"]["range_max"] - LIMIT_MARGIN
    return all(lo <= point["shoulder_pan"] <= hi for point in path)


# how far we went forward from the back pose at path point i (meters)
def went(i):
    return model_point(path[i])[0] - back_point[0]


# keep the distance inside what the arm can do, or stop
def check_reach(extra):
    if not reach[0] - 0.005 <= extra <= reach[1] + 0.005:
        print("CAMERA: too " + ("FAR, the arm cannot reach." if extra > 0 else "NEAR."), flush=True)
        raise Stop()
    return min(reach[1], max(reach[0], extra))


# go a little, look, fix the path. returns the last path point we reached
def step_in(goal, extra, shift):
    i = 0
    if "xw" not in distance:
        print("STEP: no xw in cap_distance.json (run measure again). Only the distance is fixed.", flush=True)
    for _ in range(8):
        ahead = i + STEP_POINTS
        if ahead >= len(path) - 1 or distance["d0"] + extra - went(ahead) < NEAR_M:
            break
        follow(goal, range(i + 1, ahead + 1), "step in")
        i = ahead
        found = whole_cap(goal)
        if found is None:
            print("STEP: going on with the last distance.", flush=True)
            break
        f = went(i)
        x, w = found[0], found[2]
        new_extra = 1.0 / (distance["k"] * w) + f - distance["d0"]
        if abs(new_extra - extra) > MAX_JUMP_M:
            print(f"STEP: strange reading ({new_extra * 100:+.1f} cm), not used.", flush=True)
            continue
        extra = check_reach(new_extra)
        error = 0.0
        if "xw" in distance:
            error = x - (target_cap[0] + distance["xw"] * (w - target_cap[2]))
            if abs(error) > X_TOLERANCE:
                shift += min(MAX_STEP_PAN, max(-MAX_STEP_PAN, -0.5 * error / PAN_SLOPE))
                if abs(shift) > MAX_SHIFT_TICKS:
                    print("CAMERA: the bottle is too far to the side.", flush=True)
                    raise Stop()
        print(f"STEP: went {f * 100:.1f} cm  width {w:.3f}  distance {extra * 100:+.1f} cm  "
              f"x error {error:+.3f}  pan {shift:+.0f}", flush=True)
        if not use_path(extra, shift):
            print("The new pan is outside the safe range.", flush=True)
            raise Stop()
        # the new path has other points, so take the one nearest to where we are
        i = min(range(len(path)), key=lambda n: abs(went(n) - f))
        follow(goal, [i], "step fix")
    return i


# go through the path points. "reached" remembers where we are, so we can come back
def follow(goal, indexes, label):
    for i in indexes:
        state["reached"] = i
        move(goal, {**goal, "shoulder_pan": path[i]["shoulder_pan"], **trimmed(path[i])}, ["shoulder_pan"] + ARM, label)
        correct(goal, path[i])


# target plus the extra ticks, kept inside the safe range
def trimmed(target):
    out = {}
    for j in ARM:
        lo, hi = calib[j]["range_min"] + LIMIT_MARGIN, calib[j]["range_max"] - LIMIT_MARGIN
        out[j] = min(hi, max(lo, target[j] + trim[j]))
    return out


# look how far each joint is from the target and add a part of it to the goal
def correct(goal, target):
    hold(goal, 0.08)
    pos = read_pose()
    for j in ARM:
        trim[j] = min(MAX_TRIM, max(-MAX_TRIM, trim[j] + 0.4 * (target[j] - pos[j])))
    move(goal, {**goal, **trimmed(target)}, ARM, "correct")


# stay on one target until the correction has settled
def settle(goal, target):
    for _ in range(6):
        correct(goal, target)


try:
    # Checks before any torque.
    if any(torque_values().values()):
        sys.exit("Some torque is already ON. Not taking over an unknown state. Nothing was moved.")
    hot = {j: read_byte(ids[j], 63) for j in NAMES}
    if max(hot.values()) > MAX_TEMP_C:
        sys.exit(f"A motor is hot: {hot}. Nothing was moved.")
    start = read_pose()
    if abs(start["shoulder_lift"] - REST_LIFT) > REST_TOLERANCE or abs(start["elbow_flex"] - REST_ELBOW) > REST_TOLERANCE:
        sys.exit("The arm is not at the folded rest pose (lift ~960, elbow ~3070). Fold it first. Nothing was moved.")
    print("Start pose: " + ", ".join(f"{j}={start[j]:.0f}" for j in NAMES))

    for n in range(3, 0, -1):
        print(f"Torque ON in {n} s. Bottle in place, hand ready. Ctrl+C = cancel.", flush=True)
        time.sleep(1)

    goal = dict(start)
    bus.set_acceleration(ACCELERATION)
    # First the goal is the present pose, then the torque. So the arm does not jump.
    send(goal)
    bus.set_torque(True)
    torque_on = True
    print("Opening the gripper...", flush=True)
    move(goal, {**goal, "gripper": float(OPEN_RAW)}, ["gripper"], "open gripper")
    print("Turning the pan...", flush=True)
    move(goal, {**goal, "shoulder_pan": path[0]["shoulder_pan"] if use_found else back["shoulder_pan"]}, ["shoulder_pan"], "pan")
    print("Going to the back pose...", flush=True)
    move(goal, {**goal, **{j: back[j] for j in ARM}}, ARM, "to back pose")
    # fix the sag here too, so the camera looks the same way as when it was taught
    state["reached"] = 0
    settle(goal, path[0])
    # next path point to go to
    next_point = 0
    if use_cam:
        shift = aim(goal)
        if shift is None:
            raise Stop()
        if measure:
            for point in path:
                point["shoulder_pan"] += shift
            learn_distance(goal)
            raise Stop()
        found = whole_cap(goal)
        if found is None:
            raise Stop()
        extra = 1.0 / (distance["k"] * found[2]) - distance["d0"]
        print(f"CAMERA: width {found[2]:.3f} -> bottle is {extra * 100:+.1f} cm from the taught distance", flush=True)
        extra = check_reach(extra)
        # turn the whole path to the new direction
        if not use_path(extra, shift):
            print("The new pan is outside the safe range.", flush=True)
            raise Stop()
        if step_mode:
            next_point = step_in(goal, extra, shift) + 1
    if look:
        raise Stop()
    print("At the back pose. Going straight in 1 s. Ctrl+C = stop.", flush=True)
    hold(goal, 1.0)
    follow(goal, range(next_point, len(path)), "go in")
    settle(goal, grab)
    now = read_pose()
    print("AT GRAB POSE. error: " + ", ".join(f"{j}={now[j] - grab[j]:+.0f}" for j in ["shoulder_pan"] + ARM)
          + "   extra: " + ", ".join(f"{j}={trim[j]:+.0f}" for j in ARM))
    hold(goal, 3.0 if empty else 1.0)

    if not empty:
        state["closed"] = True
        move(goal, {**goal, "gripper": close_raw}, ["gripper"], "close gripper")
        hold(goal, SETTLE_SECONDS)
        got = read_pose()["gripper"]
        print(f"Gripper closed. Present gripper raw {got:.0f} (target {close_raw:.0f}). "
              "If it is at the target, nothing was between the jaws.", flush=True)
        if got > CAP_MAX_RAW:
            print("This is too thick for the cap. Not lifting, letting go.", flush=True)
            raise Stop()

        print(f"Lifting {lift_cm:g} cm...", flush=True)
        state["lifted"] = True
        move(goal, {**goal, **trimmed(lifted)}, ARM, "lift")
        print(f"Holding {hold_s:g} s...", flush=True)
        hold(goal, hold_s)
        print("Putting it down...", flush=True)
        move(goal, {**goal, **trimmed(grab)}, ARM, "put down")
        state["lifted"] = False
except Stop:
    print("\nStop: putting the bottle down (if it is up), letting go and going back.", flush=True)
except Blocked as e:
    print(f"\nBLOCKED: {e}. Putting the bottle down (if it is up), letting go and going back.", flush=True)
except KeyboardInterrupt:
    print("\nSecond Ctrl+C: torque off NOW (the arm may drop).", flush=True)
    torque_on = False
except BusError as e:
    print(f"\nBus error: {e}. Putting the bottle down (if it is up), letting go and going back if possible.", flush=True)

try:
    if torque_on:
        # Down first if the bottle is up, then let go, then go back: lift/elbow/wrist, pan, gripper.
        if state["lifted"]:
            move(goal, {**goal, **trimmed(grab)}, ARM, "put down")
        if state["closed"]:
            move(goal, {**goal, "gripper": float(OPEN_RAW)}, ["gripper"], "let go")
            hold(goal, 1.0)
        # come out on the same path, then go to the start pose
        if state["reached"] is not None:
            follow(goal, range(state["reached"], -1, -1), "come out")
        move(goal, {**goal, **{j: start[j] for j in ARM}}, ARM, "return arm")
        move(goal, {**goal, "shoulder_pan": start["shoulder_pan"]}, ["shoulder_pan"], "return pan")
        move(goal, {**goal, "gripper": start["gripper"]}, ["gripper"], "return gripper")
        print("Back at the start pose.", flush=True)
except (Stop, KeyboardInterrupt):
    print("\nCtrl+C again: torque off NOW (the arm may drop).", flush=True)
except (Blocked, BusError) as e:
    print(f"\nReturn problem: {e}. Cutting the torque.", flush=True)
finally:
    # Torque off, then read it back. Try again if it is still on.
    final = {}
    for attempt in range(5):
        try:
            bus.set_torque(False)
            final = torque_values()
            if not any(final.values()):
                break
        except BusError as e:
            print(f"torque off, try {attempt + 1}: {e}", flush=True)
        time.sleep(0.3)
    if final and not any(final.values()):
        print("Torque is OFF on all 6 motors (read back).", flush=True)
    else:
        print(f"WARNING: torque may still be ON: {final}. Hold the arm and check it!", flush=True)
    bus.close()
    if cam is not None:
        cam.release()
