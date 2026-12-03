#!/usr/bin/env python3
"""Makes an "arm wave" motion for play_motion.py: the elbow and the wrist (by default) bend and stretch on a
sine wave, one after the other, so a wave seems to run along the arm. The other joints hold still.

Around a base pose (default: the raised pose of motions/greet.json, which was posed by hand, so it is known to
be safe). Each moving joint swings `--amount` of its calibrated range in total (peak to peak, half up, half down);
the wrist follows the elbow `--lag` of a period later. The swing fades in and out at both ends (no jerk).
The result is many key poses (RATE per second) played without easing between them.

  python3 tools/steelarm/make_wave_motion.py                     3 s, period 1 s, 33 % of the range
  python3 tools/steelarm/make_wave_motion.py --seconds 4 --period 1.5 --amount 0.2
  python3 tools/steelarm/make_wave_motion.py --joints shoulder_lift,elbow_flex,wrist_flex   with the shoulder (shaky)
Then:  python3 tools/steelarm/play_motion.py arm_wave --dry
"""
import argparse
import json
import math
from datetime import datetime
from pathlib import Path

PROJECT = Path(__file__).resolve().parents[2]
LOCAL = PROJECT / "local"
HERE = Path(__file__).resolve().parent
CALIB = LOCAL / "calibration/my_follower_arm.json"
MOTIONS = HERE / "motions"   # tools/steelarm/motions (committed: the app menu plays them)
JOINTS = ["shoulder_pan", "shoulder_lift", "elbow_flex", "wrist_flex", "wrist_roll", "gripper"]
DEFAULT_MOVING = "elbow_flex,wrist_flex"   # in wave order: the first leads, each next one follows (shoulder_lift was too shaky)
MARGIN = 60
RATE = 25                                    # key poses per second
TICKS_PER_DEG = 4096 / 360.0


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("--name", default="wave")
    ap.add_argument("--seconds", type=float, default=3.0, help="length of the wave")
    ap.add_argument("--period", type=float, default=1.0, help="seconds per wave")
    ap.add_argument("--amount", type=float, default=0.33, help="swing of each joint, as a part of its range (peak to peak)")
    ap.add_argument("--lag", type=float, default=0.25, help="how much later each joint follows the one before, in periods")
    ap.add_argument("--joints", default=DEFAULT_MOVING, help="moving joints in wave order, comma separated")
    ap.add_argument("--fade", type=float, default=0.4, help="seconds to fade the swing in and out")
    ap.add_argument("--base", default="greet:2", help="base pose: <motion>:<pose number>")
    args = ap.parse_args()
    MOVING = [j.strip() for j in args.joints.split(",") if j.strip()]
    unknown = [j for j in MOVING if j not in JOINTS]
    if unknown:
        raise SystemExit(f"unknown joint(s): {', '.join(unknown)} (use {', '.join(JOINTS)})")

    calib = json.loads(CALIB.read_text())
    motion, number = args.base.split(":")
    base = dict(json.loads((MOTIONS / f"{motion}.json").read_text())["keyframes"][int(number) - 1]["raw"])

    notes = []
    for j in JOINTS:   # held joints too (a folded gripper sits at the end of its range): keep them inside the margin
        lo, hi = calib[j]["range_min"] + MARGIN, calib[j]["range_max"] - MARGIN
        if not lo <= base[j] <= hi:
            base[j] = min(max(base[j], lo), hi)
    amp = {}
    for k, j in enumerate(MOVING):
        lo, hi = calib[j]["range_min"] + MARGIN, calib[j]["range_max"] - MARGIN
        a = args.amount * (calib[j]["range_max"] - calib[j]["range_min"]) / 2
        a = min(a, (hi - lo) / 2)
        center = min(max(base[j], lo + a), hi - a)   # move the center inward if the swing would leave the range
        if round(center) != base[j]:
            notes.append(f"{j} center moved {base[j]} -> {round(center)} to keep the swing inside the range")
        base[j] = round(center)
        amp[j] = a

    n = int(round(args.seconds * RATE))
    keys = [{"seconds": 2.0, "raw": dict(base)}]      # first: go to the base pose (2 s from the start pose)
    peak = {j: 0.0 for j in MOVING}
    prev = dict(base)
    for i in range(1, n + 1):
        t = i / RATE
        env = 1.0
        if args.fade > 0:
            env = min(1.0, t / args.fade, (args.seconds - t) / args.fade)
            env = max(0.0, env)
            env = env * env * (3 - 2 * env)            # smoothstep: the swing starts and ends softly
        pose = dict(base)
        for k, j in enumerate(MOVING):
            phase = 2 * math.pi * (t / args.period - k * args.lag)
            pose[j] = round(base[j] + amp[j] * env * math.sin(phase))
            peak[j] = max(peak[j], abs(pose[j] - prev[j]) * RATE / TICKS_PER_DEG)
        keys.append({"seconds": round(1 / RATE, 3), "raw": pose})
        prev = pose
    keys[-1]["raw"] = dict(base)                      # end exactly at the base pose

    MOTIONS.mkdir(parents=True, exist_ok=True)
    out = MOTIONS / f"{args.name}.json"
    out.write_text(json.dumps({
        "name": args.name,
        "recorded": f"made {datetime.now():%Y-%m-%d %H:%M} by make_wave_motion.py",
        "note": f"{' -> '.join(MOVING)} sine wave: {args.seconds} s, period {args.period} s, {args.amount:.0%} of the range "
                f"peak to peak, each joint {args.lag} period after the one before, base pose {args.base}",
        "interpolation": "linear",
        "keyframes": keys,
    }, indent=1))
    print(f"saved {out} ({len(keys)} poses)")
    for j in MOVING:
        print(f"  {j:13s} center {base[j]}  swing +-{amp[j]:.0f} ticks (+-{amp[j] / TICKS_PER_DEG:.0f} deg)  "
              f"fastest {peak[j]:.0f} deg/s")
    for note in notes:
        print("  note:", note)


if __name__ == "__main__":
    main()
