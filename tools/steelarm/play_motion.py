#!/usr/bin/env python3
"""Plays a motion recorded by record_motion.py (tools/steelarm/motions/<name>.json) on the arm.

Do NOT run while the dashboard (start_steelarm.bat) is running: only one program can use the arm at a time.
Keep the area around the arm clear. Hold your hand near the emergency stop the first time.

What it does: torque on at the current pose -> moves to the first key pose -> through the key poses
(smooth in and out of each) -> back to the pose it started from -> torque off.
Every joint stays inside its calibrated range (with the same margin as the pointing node), and no joint moves
faster than --max-speed. Ctrl+C: returns to the start pose, then torque off (Ctrl+C again: torque off now).

Run (no conda env, from the repo folder):
  python3 tools/steelarm/play_motion.py wave --slow       first try: half speed
  python3 tools/steelarm/play_motion.py wave              as recorded
  python3 tools/steelarm/play_motion.py wave --loop 3     the motion 3 times
  python3 tools/steelarm/play_motion.py wave --dry        only print the plan (torque stays off)
"""
import argparse
import glob
import json
import math
import os
import sys
import time
from datetime import datetime
from pathlib import Path

HERE = Path(__file__).resolve().parent
PROJECT = HERE.parents[1]
LOCAL = PROJECT / "local"
sys.path.insert(0, str(PROJECT / "ros2_ws/src/arm_pointer"))
from arm_pointer.feetech_bus import BusError, FeetechBus  # noqa: E402

JOINTS = ["shoulder_pan", "shoulder_lift", "elbow_flex", "wrist_flex", "wrist_roll", "gripper"]
MARGIN = 60              # ticks inside the calibrated range (same as limit_margin_ticks in params.yaml)
RATE_HZ = 50.0
ACCELERATION = 40        # servo acceleration register (0-254, lower = softer); the goals are already smooth
TICKS_PER_DEG = 4096 / 360.0
TRAVEL_MIN_S = 1.5       # the way to the first pose and back to the start takes at least this long
CALIB = LOCAL / "calibration/my_follower_arm.json"
MOTIONS = HERE / "motions"   # tools/steelarm/motions (committed: the app menu plays them)
LOG = LOCAL / "logs" / f"play_motion_{datetime.now():%Y%m%d_%H%M%S}.log"
_log = None


def log(msg=""):
    print(msg)
    if _log:
        _log.write(msg + "\n")
        _log.flush()


def find_port():
    for pattern in ("/dev/serial/by-id/*1a86*", "/dev/ttyACM*", "/dev/ttyUSB*"):
        hits = sorted(glob.glob(pattern))
        if hits:
            return hits[0]
    return None


class Player:
    def __init__(self, bus, ids, limits, max_speed):
        self.bus, self.ids, self.limits, self.max_speed = bus, ids, limits, max_speed
        self.current = None
        self.fails = 0

    def clamp(self, pose):
        return {j: min(max(pose[j], self.limits[j][0]), self.limits[j][1]) for j in JOINTS}

    def duration(self, a, b, wanted):
        """Seconds for a -> b: as wanted, but never faster than max_speed on any joint."""
        biggest = max(abs(b[j] - a[j]) for j in JOINTS) / TICKS_PER_DEG
        return max(wanted, biggest / self.max_speed)

    def send(self, pose):
        try:
            self.bus.write_goals({self.ids[j]: pose[j] for j in JOINTS})
            self.fails = 0
        except BusError as e:
            self.fails += 1
            self.bus.recover()
            if self.fails >= 10:
                raise BusError(f"10 writes in a row failed ({e})")
        self.current = pose

    def move(self, target, seconds, ease=True):
        """From the current pose to target in `seconds`: eased in and out, or at a constant speed (ease=False,
        for generated motions with many close key poses, which must flow through them without stopping)."""
        start, target = dict(self.current), self.clamp(target)
        steps = max(1, int(round(seconds * RATE_HZ)))
        t0 = time.monotonic()
        for k in range(1, steps + 1):
            s = k / steps
            e = 0.5 - 0.5 * math.cos(math.pi * s) if ease else s   # eased: 0 -> 1, slow at both ends
            self.send({j: round(start[j] + (target[j] - start[j]) * e) for j in JOINTS})
            sleep = t0 + k / RATE_HZ - time.monotonic()
            if sleep > 0:
                time.sleep(sleep)


def torque_off(bus):
    for attempt in range(3):
        try:
            bus.recover()
            bus.set_torque(False)
            log("Torque disabled.")
            return True
        except BusError as e:
            log(f"torque off failed ({e}), retrying ...")
            time.sleep(0.2)
    log("!!! torque off failed: hold the arm and unplug the motor power.")
    return False


def main():
    global _log
    ap = argparse.ArgumentParser(description="Play a recorded arm motion.")
    ap.add_argument("name", help="motion name (tools/steelarm/motions/<name>.json)")
    ap.add_argument("--slow", action="store_true", help="half speed (recommended for the first try)")
    ap.add_argument("--loop", type=int, default=1, help="play the key poses this many times")
    ap.add_argument("--max-speed", type=float, default=60.0, help="fastest joint speed in deg/s (default 60)")
    ap.add_argument("--dry", action="store_true", help="only print the plan; never turns the torque on")
    ap.add_argument("--yes", action="store_true", help="do not ask before turning the torque on")
    args = ap.parse_args()

    LOG.parent.mkdir(parents=True, exist_ok=True)
    _log = open(LOG, "w")
    path = MOTIONS / f"{args.name}.json"
    if not path.exists():
        log(f"!!! {path} not found. Record it: python3 tools/steelarm/record_motion.py {args.name}")
        return 1
    motion = json.loads(path.read_text())
    calib = json.loads(CALIB.read_text())
    ids = {j: calib[j]["id"] for j in JOINTS}
    limits = {j: (calib[j]["range_min"] + MARGIN, calib[j]["range_max"] - MARGIN) for j in JOINTS}
    scale = 2.0 if args.slow else 1.0
    linear = motion.get("interpolation") == "linear"   # generated motions (make_wave_motion.py): no easing per pose
    keys = [(k["seconds"] * scale, k["raw"]) for k in motion["keyframes"]] * max(1, args.loop)

    port = os.environ.get("PORT") or find_port()
    if not port:
        log("!!! no serial port (usbipd attach --wsl --hardware-id 1a86:55d3)")
        return 1
    bus = FeetechBus(port, [ids[j] for j in JOINTS])
    try:
        bus.open()
        raw = bus.read_positions()
    except BusError as e:
        log(f"!!! {e}: is the dashboard running (quit it first), or the motor power off / emergency stop pressed?")
        return 1
    player = Player(bus, ids, limits, args.max_speed / scale)
    start = {j: raw[ids[j]] for j in JOINTS}
    player.current = dict(start)

    # The plan, with the real durations (speed limit) and any clamped joint.
    log(f"motion '{args.name}' ({len(motion['keyframes'])} poses x {args.loop}), {'half speed' if args.slow else 'recorded speed'}, "
        f"max {args.max_speed / scale:.0f} deg/s\nstart pose: " + ", ".join(f"{j}={start[j]}" for j in JOINTS))
    prev, total, wanted, slowed = start, 0.0, 0.0, 0
    for i, (sec, pose) in enumerate(keys):
        clamped = player.clamp(pose)
        want = max(sec, TRAVEL_MIN_S if i == 0 else 0.0)
        d = player.duration(prev, clamped, want)
        cut = [j for j in JOINTS if clamped[j] != pose[j]]
        if len(keys) <= 24 or i == 0 or cut:      # generated motions have many poses: list only the notable ones
            log(f"  {i + 1:3d}. {d:4.1f} s" + (f"  (clamped to the range: {', '.join(cut)})" if cut else ""))
        if i > 0:
            wanted += want
            slowed += d > want + 1e-6
        prev, total = clamped, total + d
    if len(keys) > 24:
        body = total - player.duration(start, player.clamp(keys[0][1]), max(keys[0][0], TRAVEL_MIN_S))
        log(f"  ... poses 2-{len(keys)}: {body:.1f} s (wanted {wanted:.1f} s"
            + (f"; {slowed} steps slowed down by --max-speed {args.max_speed:.0f} deg/s" if slowed else "") + ")")
    back = player.duration(prev, start, TRAVEL_MIN_S)
    log(f"  back to the start pose {back:.1f} s   total about {total + back:.0f} s")
    if args.dry:
        log("dry run: nothing moved")
        return 0
    if not args.yes and input("\nTorque ON and play? Area clear? [y/N] ").strip().lower() != "y":
        log("cancelled")
        return 0

    try:
        bus.set_acceleration(ACCELERATION)
        bus.write_goals({ids[j]: start[j] for j in JOINTS})   # hold where it is: no jump at torque on
        bus.set_torque(True)
        log("Torque ENABLED.")
    except BusError as e:
        log(f"!!! could not turn the torque on: {e}")
        torque_off(bus)
        return 1

    code = 0
    try:
        for i, (sec, pose) in enumerate(keys):
            target = player.clamp(pose)
            first = i % len(motion["keyframes"]) == 0      # the way to the first pose (also at each --loop) is eased
            player.move(target, player.duration(player.current, target, max(sec, TRAVEL_MIN_S if i == 0 else 0.0)),
                        ease=first or not linear)
        time.sleep(0.3)
        log("motion done, returning to the start pose ...")
    except KeyboardInterrupt:
        log("\nCtrl+C: returning to the start pose (Ctrl+C again: torque off now) ...")
        bus.recover()
        code = 130
    except BusError as e:
        log(f"!!! {e}: stopping")
        bus.recover()
        code = 1
    try:
        player.move(start, player.duration(player.current, start, TRAVEL_MIN_S))
        time.sleep(0.3)
    except (KeyboardInterrupt, BusError):
        log("return interrupted")
    torque_off(bus)
    bus.close()
    log(f"log: {LOG.relative_to(PROJECT)}")
    return code


if __name__ == "__main__":
    sys.exit(main())
