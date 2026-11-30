"""Small, one-joint SO-101 servo response probe.

Dry-run by default. With --execute it moves only the selected joint by a small
raw-tick offset, samples its actual position, returns to the starting position,
then disables torque. It is for diagnosing a lagging joint before running a
whole-arm trajectory.
"""
import argparse
import json
import sys
import time
from pathlib import Path

ROOT = Path(__file__).resolve().parents[2]
sys.path.insert(0, str(ROOT / "ros2_ws/src/arm_pointer"))
from arm_pointer.feetech_bus import BusError, FeetechBus

JOINTS = ["shoulder_pan", "shoulder_lift", "elbow_flex", "wrist_flex", "wrist_roll", "gripper"]
LIMITS = Path(__file__).with_name("stand_pose_limits_2026-11-13.json")


def main():
    p = argparse.ArgumentParser(description=__doc__)
    p.add_argument("--joint", choices=JOINTS, default="elbow_flex")
    p.add_argument("--delta", type=int, default=30, help="raw ticks; default is about 2.6 degrees")
    p.add_argument("--seconds", type=float, default=1.5)
    p.add_argument("--port", default="/dev/ttyACM0")
    p.add_argument("--execute", action="store_true")
    args = p.parse_args()
    if not 1 <= abs(args.delta) <= 100:
        p.error("--delta must be 1..100 raw ticks")

    calib = json.loads(LIMITS.read_text())
    ids = {joint: calib[joint]["id"] for joint in JOINTS}
    bus = FeetechBus(args.port, [ids[joint] for joint in JOINTS])
    bus.open()
    torque_enabled = False
    try:
        raw = bus.read_positions()
        start = float(raw[ids[args.joint]])
        lo, hi = calib[args.joint]["range_min"] + 80, calib[args.joint]["range_max"] - 80
        target = start + args.delta
        if not lo <= target <= hi:
            target = start - args.delta
        if not lo <= target <= hi:
            raise RuntimeError(f"{args.joint} start={start:.0f} has no safe {args.delta}-tick probe inside [{lo}, {hi}]")
        print(f"{args.joint}: start={start:.0f}, probe target={target:.0f}, safe range=[{lo}, {hi}]")
        if not args.execute:
            print("DRY RUN: no torque or position writes. Add --execute to run this small probe.")
            return

        # First hold every servo exactly where it was; then enable torque and
        # change only the selected joint.
        bus.configure_position_mode()
        bus.write_goals({ids[joint]: raw[ids[joint]] for joint in JOINTS})
        bus.set_acceleration(10)
        bus.set_torque(True)
        torque_enabled = True
        bus.write_goals({ids[args.joint]: target})
        print("torque ON; probing. Ctrl+C will still run the finally return path.")
        samples = []
        end = time.monotonic() + args.seconds
        while time.monotonic() < end:
            pos = float(bus.read_positions()[ids[args.joint]])
            samples.append(pos)
            print(f"  position={pos:.0f}, target-current={target - pos:+.0f}")
            time.sleep(0.1)
        travelled = max(abs(pos - start) for pos in samples)
        print(f"response: travelled {travelled:.0f} ticks of requested {abs(target - start):.0f} ticks")
        bus.write_goals({ids[args.joint]: start})
        time.sleep(0.5)
    except BusError as error:
        print(f"BUS ERROR: {error}")
        raise
    finally:
        try:
            if torque_enabled:
                bus.set_torque(False)
                print("torque OFF")
        finally:
            bus.close()


if __name__ == "__main__":
    main()
