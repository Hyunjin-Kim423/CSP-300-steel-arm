#!/usr/bin/env python3
"""Show what YOLO sees in the arm camera. It never opens the arm port, so nothing moves.

Use it to find a place where the camera can see the bottle well enough: move the arm by hand
(torque off) and watch the lines. The last picture is saved to yolo_view.jpg.
Run:  python3 yolo_view.py              live camera (WSL), Ctrl+C to stop
      python3 yolo_view.py picture.jpg  one saved picture
"""
import sys
import time
from pathlib import Path

import cv2
from ultralytics import YOLO

HERE = Path(__file__).resolve().parent
MODEL = HERE.parents[2] / "CSP-SteelArm/yolov8n-seg.pt"
# low on purpose, so we can see how sure the model is
MIN_CONF = 0.05
# the camera picture is 320 wide. with the default 640 a near bottle looks too big (0.06 -> 0.95, 2026-12-04)
INPUT_SIZE = 320


def look(model, img):
    result = model.predict(img, conf=MIN_CONF, imgsz=INPUT_SIZE, verbose=False, retina_masks=True)[0]
    img_h, img_w = img.shape[:2]
    lines = []
    for box in result.boxes:
        if result.names[int(box.cls)] != "bottle":
            continue
        left, top, right, bottom = box.xyxyn[0].tolist()
        # a box on the picture edge means a part of the bottle is outside
        cut = [side for side, hit in (("left", left < 0.01), ("top", top < 0.01),
                                      ("right", right > 0.99), ("bottom", bottom > 0.99)) if hit]
        lines.append(f"bottle {float(box.conf):.2f}  center x {(left + right) / 2:.3f}  "
                     f"width {right - left:.3f}  height {bottom - top:.3f}  cut: {','.join(cut) or 'no'}")
    cv2.imwrite(str(HERE / "yolo_view.jpg"), result.plot())
    return lines or ["no bottle"]


def main():
    model = YOLO(str(MODEL))
    if len(sys.argv) > 1:
        img = cv2.imread(sys.argv[1])
        if img is None:
            sys.exit("cannot read " + sys.argv[1])
        print("\n".join(look(model, img)))
        return

    # same camera settings as cam_check.py
    cam = cv2.VideoCapture(0, cv2.CAP_V4L2)
    cam.set(cv2.CAP_PROP_FOURCC, cv2.VideoWriter_fourcc(*"MJPG"))
    cam.set(cv2.CAP_PROP_FRAME_WIDTH, 320)
    cam.set(cv2.CAP_PROP_FRAME_HEIGHT, 240)
    if not cam.isOpened():
        sys.exit("cannot open the camera")
    print("Ctrl+C to stop", flush=True)
    try:
        while True:
            # read a few frames, so we do not get an old one from the buffer
            for _ in range(5):
                ok, img = cam.read()
            if ok:
                print("  |  ".join(look(model, img)), flush=True)
            time.sleep(1.0)
    except KeyboardInterrupt:
        pass
    finally:
        cam.release()


if __name__ == "__main__":
    main()
