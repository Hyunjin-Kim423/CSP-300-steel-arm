#!/usr/bin/env python3
"""Compare the settings stored in the motors with the calibration file. READ ONLY, nothing moves.

Run this before any torque-on test. On 2026-11-16 the motors and the file were different,
so the same raw number was another pose.
Run:  python3 check_motors.py
"""
import json
import os
import sys
from pathlib import Path

sys.path.insert(0, str(Path(__file__).resolve().parents[3] / "ros2_ws/src/arm_pointer"))
from arm_pointer.feetech_bus import FeetechBus

CALIB = "~/.cache/huggingface/lerobot/calibration/robots/so_follower/my_follower_arm.json"
NAMES = ["shoulder_pan", "shoulder_lift", "elbow_flex", "wrist_flex", "wrist_roll", "gripper"]
# STS3215 addresses
ADDR_MIN, ADDR_MAX, ADDR_OFFSET, ADDR_TORQUE, ADDR_TEMP = 9, 11, 31, 40, 63


def main():
    calib = json.load(open(os.path.expanduser(CALIB)))
    bus = FeetechBus("/dev/so101_follower", [calib[j]["id"] for j in NAMES])
    bus.open()

    def read(size, motor_id, addr):
        call = bus._ph.read1ByteTxRx if size == 1 else bus._ph.read2ByteTxRx
        value, result, _ = call(bus._port, motor_id, addr)
        if result != 0:
            sys.exit(f"cannot read motor {motor_id} address {addr}. Is the arm power on?")
        return value

    bad = []
    try:
        positions = bus.read_positions()
        for name in NAMES:
            i = calib[name]["id"]
            offset = read(2, i, ADDR_OFFSET)
            # the sign is in bit 11
            offset = -(offset & 0x7FF) if offset & 0x800 else offset
            got = {"homing_offset": offset, "range_min": read(2, i, ADDR_MIN), "range_max": read(2, i, ADDR_MAX)}
            diff = [f"{k} motor {v} file {calib[name][k]}" for k, v in got.items() if v != calib[name][k]]
            bad += diff
            print(f"{name:14s} raw {positions[i]:4d}  torque {read(1, i, ADDR_TORQUE)}  temp {read(1, i, ADDR_TEMP)} C  "
                  + ("same as file" if not diff else "DIFFERENT: " + ", ".join(diff)))
    finally:
        bus.close()
    print("OK: the motors match the calibration file." if not bad else
          "STOP: do not turn on torque until this is fixed.")
    sys.exit(1 if bad else 0)


if __name__ == "__main__":
    main()
