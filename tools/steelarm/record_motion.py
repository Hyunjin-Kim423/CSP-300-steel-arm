#!/usr/bin/env python3
"""READ-ONLY: records a motion (key poses) by posing the arm by hand -> tools/steelarm/motions/<name>.json

Nothing is written to the motors. Play it with play_motion.py.
Do NOT run while the dashboard (start_steelarm.bat) is running: only one program can use the arm at a time.

1. Motor power on, torque OFF (if a joint is stiff: unplug the motor power for 5 s).
2. Start from the arm's rest pose. Pose the arm by hand, key pose by key pose:
     Enter        save the current pose (reached 1.0 s after the previous one)
     2 + Enter    save it, reached in 2 seconds (any number of seconds, e.g. 0.6)
     u + Enter    remove the last saved pose
     s + Enter    save the file and quit          q + Enter   quit without saving
   The live values are shown while you pose. The gripper is recorded too.

Run (no conda env, from the repo folder):  python3 tools/steelarm/record_motion.py wave
"""
import glob
import json
import os
import select
import shutil
import sys
import time
from datetime import datetime
from pathlib import Path

HERE = Path(__file__).resolve().parent
PROJECT = HERE.parents[1]
LOCAL = PROJECT / "local"
sys.path.insert(0, str(PROJECT / "ros2_ws/src/arm_pointer"))
from arm_pointer.feetech_bus import COMM_SUCCESS, PacketHandler, PortHandler  # noqa: E402

JOINTS = ["shoulder_pan", "shoulder_lift", "elbow_flex", "wrist_flex", "wrist_roll", "gripper"]
ADDR_TORQUE_ENABLE, ADDR_PRESENT_POSITION = 40, 56
MARGIN = 60          # same as limit_margin_ticks in params.yaml
CALIB = LOCAL / "calibration/my_follower_arm.json"
MOTIONS = HERE / "motions"   # tools/steelarm/motions (committed: the app menu plays them)
DEFAULT_SECONDS = 1.0
SHORT = {"shoulder_pan": "pan", "shoulder_lift": "lift", "elbow_flex": "elbow", "wrist_flex": "wrist",
         "wrist_roll": "roll", "gripper": "grip"}


def find_port():
    for pattern in ("/dev/serial/by-id/*1a86*", "/dev/ttyACM*", "/dev/ttyUSB*"):
        hits = sorted(glob.glob(pattern))
        if hits:
            return hits[0]
    return None


def main():
    if len(sys.argv) < 2 or sys.argv[1].startswith("-"):
        print(__doc__)
        return 1
    name = sys.argv[1]
    out = MOTIONS / f"{name}.json"
    calib = json.loads(CALIB.read_text())
    ids = {j: calib[j]["id"] for j in JOINTS}
    port = os.environ.get("PORT") or find_port()
    if not port:
        print("!!! no serial port (usbipd attach --wsl --hardware-id 1a86:55d3)")
        return 1
    ph, pt = PacketHandler(0), PortHandler(port)
    if not pt.openPort() or not pt.setBaudRate(1_000_000):
        print(f"!!! cannot open {port} (is the dashboard running? quit it first)")
        return 1

    def read(j, addr, size=2):
        f = ph.read2ByteTxRx if size == 2 else ph.read1ByteTxRx
        v, res, _ = f(pt, ids[j], addr)
        return v if res == COMM_SUCCESS else None

    if all(read(j, ADDR_PRESENT_POSITION) is None for j in JOINTS):
        print("!!! no motor answers: motor power off or the emergency stop pressed?")
        return 1
    stiff = [j for j in JOINTS if read(j, ADDR_TORQUE_ENABLE, 1)]
    if stiff:
        print(f"!!! torque is ON for {', '.join(stiff)}: unplug the motor power for 5 s and run again.")
        return 1

    print(__doc__.split("\n\n")[2])
    print(f"\nRecording '{name}'. The first saved pose should be the rest pose the motion starts from.\n")
    keys = []
    pos = {}
    while True:
        for j in JOINTS:
            v = read(j, ADDR_PRESENT_POSITION)
            if v is not None:
                pos[j] = v
        # Near the end of its range (the folded rest pose usually is): fine to record; when played, that joint stays
        # MARGIN ticks (~5 deg) away from the end, like the pointing node does.
        warn = [j for j in JOINTS if j in pos and not (calib[j]["range_min"] + MARGIN <= pos[j] <= calib[j]["range_max"] - MARGIN)]
        line = " ".join(f"{SHORT[j]}={pos.get(j, '?')}" for j in JOINTS)
        if warn:
            line += "  end:" + ",".join(SHORT[j] for j in warn)
        # One screen line only: a longer line wraps, and the next update then starts a new line each time.
        width = shutil.get_terminal_size((100, 20)).columns - 1
        print(("\r" + f"[{len(keys)}] {line}")[:width + 1].ljust(width + 1), end="", flush=True)
        if select.select([sys.stdin], [], [], 0)[0]:
            cmd = sys.stdin.readline().strip().lower()
            print()
            if cmd == "q":
                print("quit, nothing saved")
                return 0
            if cmd == "s":
                break
            if cmd == "u":
                if keys:
                    keys.pop()
                    print(f"  removed the last pose ({len(keys)} left)")
                continue
            try:
                seconds = float(cmd) if cmd else DEFAULT_SECONDS
            except ValueError:
                print("  ? Enter / a number of seconds / u / s / q")
                continue
            if len(pos) < len(JOINTS):
                print("  !! not saved: some motors did not answer")
                continue
            keys.append({"seconds": round(max(0.2, seconds), 2), "raw": dict(pos)})
            print(f"  pose {len(keys)} saved (reached in {keys[-1]['seconds']} s): " +
                  ", ".join(f"{j}={pos[j]}" for j in JOINTS))
            if warn:
                print(f"  (near the end of the range: {', '.join(warn)}; played {MARGIN} ticks (~5 deg) away from the end)")
        time.sleep(0.05)
    pt.closePort()

    if len(keys) < 2:
        print("!!! need at least 2 poses; nothing saved")
        return 1
    MOTIONS.mkdir(parents=True, exist_ok=True)
    if out.exists():
        backup = out.with_name(f"{name}_{datetime.now():%Y%m%d_%H%M%S}.bak.json")
        out.rename(backup)
        print(f"old file kept as {backup.name}")
    out.write_text(json.dumps({
        "name": name,
        "recorded": f"{datetime.now():%Y-%m-%d %H:%M}",
        "note": "Key poses in raw motor values (0..4095). 'seconds' = time to reach this pose from the previous one. "
                "Played by tools/steelarm/play_motion.py; edit the numbers freely.",
        "keyframes": keys,
    }, indent=2))
    print(f"saved: {out}  ({len(keys)} poses)\nplay:  python3 tools/steelarm/play_motion.py {name} --slow")
    return 0


if __name__ == "__main__":
    try:
        sys.exit(main())
    except KeyboardInterrupt:
        print("\ncancelled, nothing saved")
        sys.exit(130)
