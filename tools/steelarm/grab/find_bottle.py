#!/usr/bin/env python3
"""The arm looks for a bottle by itself. THIS MOVES THE ARM (torque ON).

The elbow and wrist go to the taught observe pose (camera high, looking forward) and the pan turns
left and right. The shoulder lift does not move. Teach the pose with: python3 teach_pose.py observe
When YOLO sees a bottle, the pan turns until the bottle is in the middle. It does not reach or grab.
Start from the FOLDED REST pose and stay next to the arm.

Options:  dry       only print the plan, never opens the port
          wrist=3000  other wrist_flex for the look pose. A BIGGER number points the gripper LOWER
          speed=60  deg/s, at most 60
          sweep=500 most pan ticks to each side of the front (500 = about 44 deg)
          hold=1    seconds to stay when the bottle is in the middle
          at=12     tape distance (INCHES) from the base center to the bottle. Saved with the box in distance_log.csv
Ctrl+C once: go back and torque off. Ctrl+C twice: torque off NOW.
"""
import json
import os
import signal
import sys
import time
from pathlib import Path

import cv2
from ultralytics import YOLO

HERE = Path(__file__).resolve().parent
sys.path.insert(0, str(HERE.parents[2] / "ros2_ws/src/arm_pointer"))
from arm_pointer.feetech_bus import BusError, FeetechBus
from arm_pointer.mapping import deg_s_to_ticks_per_s, step_toward, synced_steps

MODEL = HERE.parents[2] / "CSP-SteelArm/yolov8n-seg.pt"
# the camera picture is 320 wide, a bigger input makes a near bottle too big (2026-12-04)
INPUT_SIZE = 320
MIN_CONF = 0.5
CALIB = "~/.cache/huggingface/lerobot/calibration/robots/so_follower/my_follower_arm.json"
NAMES = ["shoulder_pan", "shoulder_lift", "elbow_flex", "wrist_flex", "wrist_roll", "gripper"]
REST_LIFT, REST_ELBOW, REST_TOLERANCE = 960, 3070, 250
# the wrist goes here first (hand about level), so the hand does not swing far behind the base
MID_WRIST = 2044.0
PAN_FRONT = 1976.0
LIMIT_MARGIN = 60
SWEEP_STEP = 200          # pan ticks between two looks (about 18 deg, the camera sees more than that)
CENTER_X = 0.516          # picture x of a bottle in front of the gripper (taught cap place)
X_TOLERANCE = 0.05
PAN_SLOPE = -0.0025       # picture x change for one pan tick (seen on the arm 2026-12-04)
MAX_CENTER_STEP = 80
RATE_HZ = 50
ACCELERATION = 20
STALL_TICKS = 300
STALL_SECONDS = 1.0
MAX_TEMP_C = 55

opts = {a.split("=")[0]: (a.split("=")[1] if "=" in a else True) for a in sys.argv[1:]}
speed = min(float(opts.get("speed", 60.0)), 60.0)
sweep = min(abs(float(opts.get("sweep", 500))), 700.0)
hold_s = float(opts.get("hold", 1.0))
at_in = float(opts["at"]) if "at" in opts else None
# left, top, right, bottom of the last bottle seen (part of the picture)
last_box = [0.0, 0.0, 0.0, 0.0]


class Stop(Exception):
    pass


calib = json.load(open(os.path.expanduser(CALIB)))
pan_lo = max(PAN_FRONT - sweep, calib["shoulder_pan"]["range_min"] + LIMIT_MARGIN)
pan_hi = min(PAN_FRONT + sweep, calib["shoulder_pan"]["range_max"] - LIMIT_MARGIN)


def safe(joint, value):
    return min(calib[joint]["range_max"] - LIMIT_MARGIN, max(calib[joint]["range_min"] + LIMIT_MARGIN, value))


# the taught pose, kept inside the safe range
taught = json.load(open(HERE / "taught_observe.json"))["raw"]
look_elbow = safe("elbow_flex", float(taught["elbow_flex"]))
# bigger raw = the hand points lower
look_wrist = safe("wrist_flex", float(opts.get("wrist", taught["wrist_flex"])))

# front first, then one side, then the other
side = range(1, int(sweep // SWEEP_STEP) + 1)
pans = [PAN_FRONT] + [PAN_FRONT + k * SWEEP_STEP for k in side] + [PAN_FRONT - k * SWEEP_STEP for k in side]
pans = [p for p in pans if pan_lo <= p <= pan_hi]
print(f"Wrist to {MID_WRIST:.0f}, then elbow {look_elbow:.0f} wrist {look_wrist:.0f}, then look at pan: " + " ".join(f"{p:.0f}" for p in pans))
print(f"Pan stays inside {pan_lo:.0f}..{pan_hi:.0f}. Speed {speed:g} deg/s.")
if "dry" in opts:
    sys.exit(0)

# load the model and run it once before any torque, the first run is slow
model = YOLO(str(MODEL))
cam = cv2.VideoCapture(0, cv2.CAP_V4L2)
cam.set(cv2.CAP_PROP_FOURCC, cv2.VideoWriter_fourcc(*"MJPG"))
cam.set(cv2.CAP_PROP_FRAME_WIDTH, 320)
cam.set(cv2.CAP_PROP_FRAME_HEIGHT, 240)
ok, img = cam.read()
if not ok:
    sys.exit("Cannot read the camera. Nothing was moved.")
model.predict(img, imgsz=INPUT_SIZE, verbose=False)

ids = {j: calib[j]["id"] for j in NAMES}
bus = FeetechBus("/dev/so101_follower", list(ids.values()))
bus.open()
torque_on = False
signals = {"count": 0}


def on_signal(signum, frame):
    signals["count"] += 1
    if signals["count"] == 1:
        raise Stop()
    raise KeyboardInterrupt()


signal.signal(signal.SIGINT, on_signal)
signal.signal(signal.SIGTERM, on_signal)


def drop_old_bytes():
    bus._port.ser.reset_input_buffer()


def read_byte(motor_id, addr):
    value, result, _ = bus._ph.read1ByteTxRx(bus._port, motor_id, addr)
    if result != 0:
        raise BusError(f"read of motor {motor_id} addr {addr} failed")
    return value


def read_pose():
    # one missing answer should not stop the arm, try a few times
    for attempt in range(3):
        try:
            pos = bus.read_positions()
            return {j: float(pos[ids[j]]) for j in NAMES}
        except BusError:
            if attempt == 2:
                raise
            drop_old_bytes()
            time.sleep(0.02)


def torque_values():
    for attempt in range(4):
        drop_old_bytes()
        values = {j: read_byte(ids[j], 40) for j in NAMES}
        if all(v in (0, 1) for v in values.values()):
            return values
        time.sleep(0.2)
    raise BusError(f"torque register gives strange values: {values}")


def move(goal, end):
    """Move the joints in end at the speed limit. They arrive at the same time."""
    max_step = deg_s_to_ticks_per_s(speed) / RATE_HZ
    blocked_since = None
    while any(abs(end[j] - goal[j]) > 0.5 for j in end):
        steps = synced_steps({j: goal[j] for j in end}, end, max_step)
        for j in end:
            goal[j] = step_toward(goal[j], end[j], steps[j])
        bus.write_goals({ids[j]: goal[j] for j in NAMES})
        pos = read_pose()
        if any(abs(goal[j] - pos[j]) > STALL_TICKS for j in end):
            blocked_since = blocked_since or time.monotonic()
            if time.monotonic() - blocked_since > STALL_SECONDS:
                print("BLOCKED: a joint cannot follow its goal.", flush=True)
                raise Stop()
        else:
            blocked_since = None
        time.sleep(1.0 / RATE_HZ)


def see(near_x=None):
    """(x, confidence) of one bottle, or None. With near_x, take the bottle closest to it."""
    time.sleep(0.2)
    # skip old pictures from the buffer
    for _ in range(5):
        ok, img = cam.read()
    if not ok:
        return None
    result = model.predict(img, conf=MIN_CONF, imgsz=INPUT_SIZE, verbose=False)[0]
    found = [((float(b.xyxyn[0][0]) + float(b.xyxyn[0][2])) / 2, float(b.conf), [float(v) for v in b.xyxyn[0]])
             for b in result.boxes if result.names[int(b.cls)] == "bottle"]
    cv2.imwrite(str(HERE / "find_bottle.jpg"), result.plot())
    if not found:
        return None
    if near_x is None:
        if len(found) > 1:
            print(f"{len(found)} bottles in the picture, taking the surest one.", flush=True)
        best = max(found, key=lambda f: f[1])
    else:
        best = min(found, key=lambda f: abs(f[0] - near_x))
    last_box[:] = best[2]
    return best


def center(goal, x):
    """Turn the pan until the bottle is at CENTER_X. True if it worked."""
    slope = PAN_SLOPE
    for _ in range(10):
        error = x - CENTER_X
        if abs(error) <= X_TOLERANCE:
            return True
        change = min(MAX_CENTER_STEP, max(-MAX_CENTER_STEP, -0.7 * error / slope))
        new_pan = min(pan_hi, max(pan_lo, goal["shoulder_pan"] + change))
        moved = new_pan - goal["shoulder_pan"]
        if abs(moved) < 1:
            print("The bottle is farther to the side than the pan may go.", flush=True)
            return False
        move(goal, {"shoulder_pan": new_pan})
        found = see(x + slope * moved)
        if found is None:
            print("Lost the bottle.", flush=True)
            return False
        # measure how much the picture really moved for one tick
        real = (found[0] - x) / moved
        if abs(moved) >= 15 and real * slope > 0:
            slope = real
        x = found[0]
        print(f"  pan {goal['shoulder_pan']:.0f}  bottle x {x:.3f}  conf {found[1]:.2f}", flush=True)
    return abs(x - CENTER_X) <= X_TOLERANCE


# print where the bottle is in the picture, and save it when the tape distance is given
def report(goal):
    left, top, right, bottom = last_box
    # an edge of the box on the edge of the picture: a part of the bottle is outside
    cut = [name for name, hit in (("top", top < 0.01), ("bottom", bottom > 0.99)) if hit]
    print(f"BOX top {top:.3f}  bottom {bottom:.3f}  width {right - left:.3f}  cut: {','.join(cut) or 'no'}", flush=True)
    formula = HERE / "bottle_distance.json"
    if formula.exists() and right > left:
        c = json.load(open(formula))
        inch = c["a"] + c["b"] / (right - left)
        # outside the measured range, or a box cut at the side, the number can be wrong
        sure = c["min_in"] <= inch <= c["max_in"] and left > 0.01 and right < 0.99
        print(f"DISTANCE about {inch:.1f} inch ({inch * 2.54:.0f} cm) from the base center"
              + ("" if sure else "  (NOT SURE: outside the measured range)"), flush=True)
        # grab_cap.py reads this with its "found" option
        with open(HERE / "found.json", "w") as f:
            json.dump({"pan": goal["shoulder_pan"], "inch": inch, "sure": sure, "time": time.time()}, f)
    if at_in is None:
        return
    path = HERE / "distance_log.csv"
    new = not path.exists()
    pos = read_pose()
    with open(path, "a") as f:
        if new:
            f.write("tape_in,top,bottom,width,pan,elbow,wrist\n")
        f.write(f"{at_in:g},{top:.4f},{bottom:.4f},{right - left:.4f},{goal['shoulder_pan']:.0f},"
                f"{pos['elbow_flex']:.0f},{pos['wrist_flex']:.0f}\n")
    print(f"saved to {path.name}", flush=True)


start = None
goal = None
(HERE / "found.json").unlink(missing_ok=True)
try:
    if any(torque_values().values()):
        sys.exit("Some torque is already ON. Nothing was moved.")
    hot = {j: read_byte(ids[j], 63) for j in NAMES}
    if max(hot.values()) > MAX_TEMP_C:
        sys.exit(f"A motor is hot: {hot}. Nothing was moved.")
    start = read_pose()
    if abs(start["shoulder_lift"] - REST_LIFT) > REST_TOLERANCE or abs(start["elbow_flex"] - REST_ELBOW) > REST_TOLERANCE:
        sys.exit("The arm is not at the folded rest pose (lift ~960, elbow ~3070). Nothing was moved.")
    for n in range(3, 0, -1):
        print(f"Torque ON in {n} s. Keep the area around the arm free. Ctrl+C = cancel.", flush=True)
        time.sleep(1)

    goal = dict(start)
    bus.set_acceleration(ACCELERATION)
    # first the goal is the present pose, then the torque, so the arm does not jump
    bus.write_goals({ids[j]: goal[j] for j in NAMES})
    bus.set_torque(True)
    torque_on = True
    print("Raising the wrist...", flush=True)
    move(goal, {"wrist_flex": MID_WRIST})
    print("Going to the observe pose...", flush=True)
    move(goal, {"elbow_flex": look_elbow, "wrist_flex": look_wrist})

    for pan in pans:
        move(goal, {"shoulder_pan": pan})
        found = see()
        if found is None:
            print(f"pan {pan:.0f}: no bottle", flush=True)
            continue
        print(f"pan {pan:.0f}: bottle x {found[0]:.3f}  conf {found[1]:.2f}", flush=True)
        if center(goal, found[0]):
            print(f"FOUND. pan raw {goal['shoulder_pan']:.0f}", flush=True)
            report(goal)
            time.sleep(hold_s)
        break
    else:
        print("No bottle at any pan.", flush=True)
except Stop:
    print("Stop: going back.", flush=True)
except BusError as e:
    print(f"Bus error: {e}. Going back if possible.", flush=True)
except KeyboardInterrupt:
    print("Second Ctrl+C: torque off NOW.", flush=True)
    torque_on = False

try:
    if torque_on:
        # the same way back
        move(goal, {"shoulder_pan": start["shoulder_pan"]})
        move(goal, {"elbow_flex": start["elbow_flex"], "wrist_flex": MID_WRIST})
        move(goal, {"wrist_flex": start["wrist_flex"]})
        print("Back at the start pose.", flush=True)
except (Stop, KeyboardInterrupt):
    print("Torque off now.", flush=True)
except BusError as e:
    print(f"Return problem: {e}. Cutting the torque.", flush=True)
finally:
    # torque off, then read it back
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
    cam.release()
