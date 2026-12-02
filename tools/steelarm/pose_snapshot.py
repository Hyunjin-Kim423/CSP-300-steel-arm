#!/usr/bin/env python3
"""READ-ONLY: pose snapshots for checking the joint zero values (params.yaml *_zero_raw) against photos.

Nothing is written to the motors (torque is not touched). Do not run it while the arm program uses the port.
1. Motor power on. Torque OFF is easiest (pose the arm by hand); power-cycle the arm if a joint is stiff.
2. Pose the arm. Take a SIDE photo: camera level with the shoulder, looking straight at the robot's left or right
   side (the arm's plane square to the camera), the whole arm and the desk edge in the picture.
3. Press Enter right when you take the photo. Each snapshot gets a number: name the photo with it (or say the order).
   Type q + Enter to finish. Use 3-5 different poses (arm up, reaching forward, elbow bent hard, wrist bent).

Output: local/logs/pose_snapshots_<time>.log  (raw values, the joint angles and the part directions the model
expects from the current zero values; compare those with the photo).

Run (no conda env, from the repo folder):  python3 tools/steelarm/pose_snapshot.py
"""
import glob
import json
import math
import os
import select
import sys
import time
from datetime import datetime
from pathlib import Path

PROJECT = Path(__file__).resolve().parents[2]
sys.path.insert(0, str(PROJECT / "ros2_ws/src/arm_pointer"))
from arm_pointer.feetech_bus import COMM_SUCCESS, PacketHandler, PortHandler  # noqa: E402
from arm_pointer.mapping import ARM, raw_to_phi, segment_pitches  # noqa: E402

JOINTS = ["shoulder_pan", "shoulder_lift", "elbow_flex", "wrist_flex", "wrist_roll", "gripper"]
ADDR_PRESENT_POSITION = 56
CALIB = PROJECT / "local/calibration/my_follower_arm.json"
PARAMS = PROJECT / "ros2_ws/src/arm_pointer/config/params.yaml"
LOG = PROJECT / "local/logs" / f"pose_snapshots_{datetime.now():%Y%m%d_%H%M%S}.log"


def find_port():
    for pattern in ("/dev/serial/by-id/*1a86*", "/dev/ttyACM*", "/dev/ttyUSB*"):
        hits = sorted(glob.glob(pattern))
        if hits:
            return hits[0]
    return None


def main():
    import yaml
    p = yaml.safe_load(PARAMS.read_text())["pointer_node"]["ros__parameters"]
    zero = {j: p.get(f"{n}_zero_raw", 2048) for j, n in
            (("shoulder_lift", "lift"), ("elbow_flex", "elbow"), ("wrist_flex", "wrist"))}
    sign = {j: p.get(f"{n}_sign", 1) for j, n in
            (("shoulder_lift", "lift"), ("elbow_flex", "elbow"), ("wrist_flex", "wrist"))}
    ids = {j: json.loads(CALIB.read_text())[j]["id"] for j in JOINTS}

    port = os.environ.get("PORT") or find_port()
    if not port:
        print("!!! no serial port (usbipd attach --wsl --hardware-id 1a86:55d3)")
        return 1
    ph, pt = PacketHandler(0), PortHandler(port)
    if not pt.openPort() or not pt.setBaudRate(1_000_000):
        print(f"!!! cannot open {port} (is the arm program running?)")
        return 1

    LOG.parent.mkdir(parents=True, exist_ok=True)
    log = open(LOG, "w")
    log.write(f"date: {datetime.now()}   READ-ONLY pose snapshots\n")
    log.write(f"zero_raw {zero}  sign {sign}\n")
    log.write(f"model (mapping.py PlanarArm): l1 {ARM.l1} a1 {ARM.a1}, l2 {ARM.l2} a2 {ARM.a2}, hand {ARM.hand} a3 {ARM.a3}\n")
    log.write("part directions: degrees above the horizontal front (90 = straight up, - = pointing down)\n")
    log.flush()

    print("\nPose the arm, take a side photo, press Enter at the same moment. q + Enter to finish.\n")
    pos, n = {}, 0
    try:
        while True:
            for j in JOINTS:
                v, res, _ = ph.read2ByteTxRx(pt, ids[j], ADDR_PRESENT_POSITION)
                if res == COMM_SUCCESS:
                    pos[j] = v
            print("\r" + "  ".join(f"{j[:9]}={pos.get(j, '?')}" for j in JOINTS) + "   ", end="", flush=True)
            if select.select([sys.stdin], [], [], 0)[0]:
                line = sys.stdin.readline().strip().lower()
                if line == "q":
                    break
                if any(j not in pos for j in zero):
                    print("\n!!! not all joints answered, try again")
                    continue
                n += 1
                phi = {j: raw_to_phi(pos[j], zero[j], sign[j]) for j in zero}
                up, fore, hand = segment_pitches(phi["shoulder_lift"], phi["elbow_flex"], phi["wrist_flex"])
                text = (f"#{n}  {datetime.now():%H:%M:%S}\n"
                        f"  raw   " + "  ".join(f"{j}={pos[j]}" for j in JOINTS) + "\n"
                        f"  angle lift={phi['shoulder_lift']:.1f}  elbow={phi['elbow_flex']:.1f}  "
                        f"wrist={phi['wrist_flex']:.1f}  (deg, + = down)\n"
                        f"  model upper arm {up:.1f}  forearm {fore:.1f}  hand {hand:.1f}  (deg above horizontal front)\n")
                log.write(text)
                log.flush()
                print("\n" + text)
            time.sleep(0.1)
    finally:
        pt.closePort()
        log.close()
    print(f"\nsaved {n} snapshot(s): {LOG}")
    return 0


if __name__ == "__main__":
    sys.exit(main())
