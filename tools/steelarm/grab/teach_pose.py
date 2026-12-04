"""Teach a pose by hand (NO TORQUE, the arm never moves by itself). READ-ONLY.

Hold the arm still for 2 s and the raw values of all 6 motors are saved to taught_<name>.json,
with the green cap position in the arm camera. Press Ctrl+C right after SAVED.

Run:  python3 teach_pose.py bottle_grab      (gripper on the cap)
      python3 teach_pose.py bottle_back      (about 15 cm straight back, same height)
"""
import json
import os
import sys
import time
from pathlib import Path

import cv2

from cap_find import find_cap, text

HERE = Path(__file__).resolve().parent
sys.path.insert(0, str(HERE.parents[2] / "ros2_ws/src/arm_pointer"))
from arm_pointer.feetech_bus import FeetechBus
from arm_pointer.mapping import raw_to_phi, tip_from_shoulder, segment_pitches

NAMES = ["shoulder_pan", "shoulder_lift", "elbow_flex", "wrist_flex", "wrist_roll", "gripper"]
ZERO = {"shoulder_lift": 2052, "elbow_flex": 2131, "wrist_flex": 2032}
SHOULDER_HEIGHT_CM = 11.94
PAN_TO_SHOULDER_CM = 3.04
STILL_TICKS = 6
STILL_SECONDS = 2.0
NEW_POSE_TICKS = 25

name = sys.argv[1] if len(sys.argv) > 1 else "pose"
path = HERE / f"taught_{name}.json"
calib = json.load(open(os.path.expanduser("~/.cache/huggingface/lerobot/calibration/robots/so_follower/my_follower_arm.json")))
ids = [calib[j]["id"] for j in NAMES]

print(f"Hold the pose still for {STILL_SECONDS:g} s to save it as '{name}'. Torque is off.", flush=True)
bus = FeetechBus("/dev/so101_follower", ids)
bus.open()

# arm camera, same settings as cam_check.py
cam = cv2.VideoCapture(0, cv2.CAP_V4L2)
cam.set(cv2.CAP_PROP_FOURCC, cv2.VideoWriter_fourcc(*"MJPG"))
cam.set(cv2.CAP_PROP_FRAME_WIDTH, 320)
cam.set(cv2.CAP_PROP_FRAME_HEIGHT, 240)
if not cam.isOpened():
    print("NO CAMERA: poses are saved without the cap position", flush=True)

last_pos = None
still_since = None
last_saved = None
start = time.monotonic()
try:
    while time.monotonic() - start < 600:
        try:
            pos = bus.read_positions()
        except Exception:
            # One missing answer is not a problem here. Try again.
            time.sleep(0.05)
            continue
        now = {j: pos[i] for j, i in zip(NAMES, ids)}
        if last_pos is not None and max(abs(now[j] - last_pos[j]) for j in NAMES) <= STILL_TICKS:
            still_since = still_since or time.monotonic()
        else:
            still_since = None
            last_pos = now
        if still_since and time.monotonic() - still_since >= STILL_SECONDS:
            if last_saved is None or max(abs(now[j] - last_saved[j]) for j in NAMES) >= NEW_POSE_TICKS:
                phi = [raw_to_phi(now[j], ZERO[j]) for j in ZERO]
                horiz, vert = tip_from_shoulder(*phi)
                dist_cm = horiz * 100 + PAN_TO_SHOULDER_CM
                height_cm = SHOULDER_HEIGHT_CM + vert * 100
                hand_pitch = segment_pitches(*phi)[2]
                # read some frames first, so we do not get an old one from the buffer
                found = None
                if cam.isOpened():
                    for _ in range(8):
                        ok, img = cam.read()
                    if ok:
                        found = find_cap(img)
                        cv2.imwrite(str(HERE / f"taught_{name}.jpg"), img)
                with open(path, "w") as f:
                    json.dump({"name": name, "raw": now, "model_dist_cm": round(dist_cm, 1),
                               "model_height_cm": round(height_cm, 1), "hand_pitch_deg": round(hand_pitch), "cap": found}, f, indent=1)
                last_saved = now
                print("SAVED  " + "  ".join(f"{j}={now[j]}" for j in NAMES)
                      + f"\n       model: {dist_cm:.1f} cm from base center, {height_cm:.1f} cm above desk, hand {hand_pitch:.0f} deg"
                      + f"\n       camera: {text(found)}", flush=True)
        time.sleep(0.1)
    print("\nTime is over (10 min).")
except KeyboardInterrupt:
    print("\nStopped.")
finally:
    bus.close()
    cam.release()
    if last_saved:
        print(f"Saved pose is in {path}")
