#!/usr/bin/env python3
"""Do the arm's motors answer? Read-only: pings motor IDs 1..6 once and exits.

Used by the dashboard while the arm program is not running (the USB port can be there while the motors are off,
e.g. motor power unplugged or the emergency stop pressed).

  python3 motor_check.py --port /dev/ttyACM0      prints "answer: 1 2 3 4 5 6" (exit 0) or "answer: none" (exit 2)
"""
import argparse
import sys
from pathlib import Path

PROJECT = Path(__file__).resolve().parents[2]
sys.path.insert(0, str(PROJECT / "ros2_ws/src/arm_pointer"))
from arm_pointer.feetech_bus import COMM_SUCCESS, PacketHandler, PortHandler  # noqa: E402

IDS = [1, 2, 3, 4, 5, 6]   # SO-101: shoulder_pan .. gripper


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("--port", required=True)
    args = ap.parse_args()
    port = PortHandler(args.port)
    if not port.openPort():
        print("cannot open the port")
        return 3
    try:
        if not port.setBaudRate(1_000_000):
            print("cannot set the baud rate")
            return 3
        ph = PacketHandler(0)
        ok = []
        for i in IDS:
            _, result, _ = ph.ping(port, i)
            if result == COMM_SUCCESS:
                ok.append(i)
        print("answer: " + (" ".join(map(str, ok)) if ok else "none"))
        return 0 if len(ok) == len(IDS) else 2
    finally:
        port.closePort()


if __name__ == "__main__":
    sys.exit(main())
