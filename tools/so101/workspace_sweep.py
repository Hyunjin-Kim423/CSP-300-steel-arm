"""Slowly verify one manually captured workspace interval on the SO-101.

Dry-run by default.  With ``--execute``, one selected joint moves from its
current pose to endpoint A, then B, and finally back to the exact pose found
at startup.  All other joints are commanded to hold their startup positions.
"""
import argparse
import json
import sys
import time
from pathlib import Path

ROOT = Path(__file__).resolve().parents[2]
sys.path.insert(0, str(ROOT / "ros2_ws/src/arm_pointer"))
from arm_pointer.feetech_bus import BusError, FeetechBus
from arm_pointer.mapping import deg_s_to_ticks_per_s, step_toward

JOINTS = ["shoulder_pan", "shoulder_lift", "elbow_flex", "wrist_flex", "wrist_roll", "gripper"]
LIMITS = Path(__file__).with_name("stand_pose_limits_2026-11-13.json")
WORKSPACE = Path(__file__).with_name("arm_workspace_limits.json")
RATE_HZ = 50.0
MAX_LAG = 150


def read_positions_with_retry(bus, attempts=3):
    """Ignore a single transient Feetech status-packet loss."""
    last_error = None
    for attempt in range(attempts):
        try:
            return bus.read_positions()
        except BusError as error:
            last_error = error
            if attempt + 1 < attempts:
                time.sleep(0.03)
    raise last_error


def load_endpoints(profile, joint, limits, allow_unanchored=False):
    saved = json.loads(WORKSPACE.read_text())
    try:
        profile_data = saved["profiles"][profile]
        samples = profile_data["samples"][joint]
        a, b = int(samples["a"]), int(samples["b"])
    except (KeyError, TypeError, ValueError) as error:
        raise RuntimeError(f"{profile!r} has no complete A/B pair for {joint}") from error
    lo, hi = limits[joint]["range_min"], limits[joint]["range_max"]
    if not lo <= a <= hi or not lo <= b <= hi or a == b:
        raise RuntimeError(f"{joint} endpoints A={a}, B={b} are not a usable pair inside hardware range {lo}..{hi}")
    anchors = profile_data.get("anchors", {}).get(joint, {})
    if {"a", "b"} <= anchors.keys():
        # If the other axes changed materially between captured endpoints,
        # this is a coupled pose transition, not an independent joint sweep.
        changed = [name for name in JOINTS if name != joint
                   and abs(anchors["a"][name] - anchors["b"][name]) > 50]
        if changed:
            raise RuntimeError(
                f"{joint} A/B were captured with different companion joints ({', '.join(changed)}). "
                "Use a coupled pose trajectory, not a one-joint sweep."
            )
    elif not allow_unanchored:
        raise RuntimeError(
            f"{joint} endpoints have no companion-pose snapshots. "
            "Re-record both ends with the current tool before sweeping."
        )
    else:
        print("NOTICE: using existing endpoints without companion-pose snapshots by explicit request")
    return a, b


def move_stage(bus, ids, start, joint, target, speed, label):
    """Move only joint toward target; all other joint goals remain at start."""
    step = deg_s_to_ticks_per_s(speed) / RATE_HZ
    goal = float(read_positions_with_retry(bus)[ids[joint]])
    next_tick = time.monotonic()
    report = 0.0
    while round(goal) != target:
        goal = step_toward(goal, target, step)
        goals = {ids[name]: int(round(start[name] if name != joint else goal)) for name in JOINTS}
        bus.write_goals(goals)
        current = float(read_positions_with_retry(bus)[ids[joint]])
        if abs(goal - current) > MAX_LAG:
            raise RuntimeError(f"{joint} lagged {goal - current:+.0f} ticks during {label}; aborting")
        now = time.monotonic()
        if now >= report:
            report = now + 1.0
            print(f"[{label}] goal={goal:.0f} current={current:.0f} remaining={target - current:+.0f}")
        next_tick += 1.0 / RATE_HZ
        time.sleep(max(0.0, next_tick - time.monotonic()))
    # Keep torque on briefly so the observed endpoint is stable.
    time.sleep(0.75)


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--joint", choices=JOINTS, required=True)
    parser.add_argument("--profile", default="upright")
    parser.add_argument("--speed", type=float, default=5.0, help="degrees/s; default 5")
    parser.add_argument("--port", default="/dev/ttyACM0")
    parser.add_argument("--execute", action="store_true")
    parser.add_argument("--allow-unanchored", action="store_true",
                        help="test existing A/B values that were recorded before companion-pose snapshots existed")
    args = parser.parse_args()
    if not 0 < args.speed <= 15:
        parser.error("--speed must be in (0, 15]")

    limits = json.loads(LIMITS.read_text())
    a, b = load_endpoints(args.profile, args.joint, limits, args.allow_unanchored)
    ids = {name: limits[name]["id"] for name in JOINTS}
    bus = FeetechBus(args.port, [ids[name] for name in JOINTS])
    bus.open()
    torque_on = False
    start = None
    try:
        raw = read_positions_with_retry(bus)
        start = {name: float(raw[ids[name]]) for name in JOINTS}
        tick_s = deg_s_to_ticks_per_s(args.speed)
        print(f"{args.joint}: A={a}, B={b}, current={start[args.joint]:.0f}, speed={args.speed:.1f} deg/s")
        print(f"estimated A->B time: {abs(b - a) / tick_s:.1f} s; then returns to current start")
        if not args.execute:
            print("DRY RUN: no torque or position writes. Add --execute to sweep this one joint.")
            return

        bus.configure_position_mode()
        bus.set_acceleration(10)
        bus.write_goals({ids[name]: int(round(start[name])) for name in JOINTS})
        bus.set_torque(True)
        torque_on = True
        print("torque ON. Ctrl+C returns to the startup pose, then turns torque off.")
        move_stage(bus, ids, start, args.joint, a, args.speed, "to A")
        move_stage(bus, ids, start, args.joint, b, args.speed, "A to B")
        move_stage(bus, ids, start, args.joint, int(round(start[args.joint])), args.speed, "return")
        print("sweep complete; startup pose restored")
    except KeyboardInterrupt:
        print("interrupted; returning to startup pose")
        if start is not None and torque_on:
            try:
                move_stage(bus, ids, start, args.joint, int(round(start[args.joint])), args.speed, "return")
            except Exception as error:
                print(f"return failed: {error}")
    except Exception as error:
        print(f"sweep aborted: {error}; returning to startup pose")
        if start is not None and torque_on:
            try:
                move_stage(bus, ids, start, args.joint, int(round(start[args.joint])), args.speed, "return")
            except Exception as return_error:
                print(f"return failed: {return_error}")
        # The failure and the attempted recovery were already reported above.
        # Do not print a Python traceback that could be mistaken for a failed
        # torque-off/return action.
        return
    finally:
        if torque_on:
            bus.set_torque(False)
            print("torque OFF")
        bus.close()


if __name__ == "__main__":
    main()
