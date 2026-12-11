#!/usr/bin/env python3
# Find the green bottle cap in the arm camera. It does not move the arm.
# usage: python3 cap_find.py                  (live camera, WSL)
#        python3 cap_find.py picture.jpg      (one saved picture)
import sys
import time

import cv2
import numpy as np

# cap color range in HSV (OpenCV hue is 0~179). The cap is blue-green
LOW = np.array([75, 120, 60])
HIGH = np.array([100, 255, 255])

# ignore blobs smaller than this part of the picture
MIN_AREA = 0.003


# return (center x, center y, width, height) of the cap, or None.
# all values are a ratio of the picture size, so resolution does not matter
def find_cap(img):
    hsv = cv2.cvtColor(img, cv2.COLOR_BGR2HSV)
    mask = cv2.inRange(hsv, LOW, HIGH)

    # remove small dots, then fill small holes
    kernel = np.ones((5, 5), np.uint8)
    mask = cv2.morphologyEx(mask, cv2.MORPH_OPEN, kernel)
    mask = cv2.morphologyEx(mask, cv2.MORPH_CLOSE, kernel)

    contours, _ = cv2.findContours(mask, cv2.RETR_EXTERNAL, cv2.CHAIN_APPROX_SIMPLE)
    if not contours:
        return None

    # the biggest blob is the cap
    biggest = max(contours, key=cv2.contourArea)
    img_h, img_w = img.shape[:2]
    if cv2.contourArea(biggest) < MIN_AREA * img_w * img_h:
        return None

    x, y, w, h = cv2.boundingRect(biggest)
    return (x + w / 2) / img_w, (y + h / 2) / img_h, w / img_w, h / img_h


def draw(img, found):
    if found is not None:
        img_h, img_w = img.shape[:2]
        cx, cy, w, h = found
        left, top = int((cx - w / 2) * img_w), int((cy - h / 2) * img_h)
        right, bottom = int((cx + w / 2) * img_w), int((cy + h / 2) * img_h)
        cv2.rectangle(img, (left, top), (right, bottom), (0, 0, 255), 2)
        cv2.circle(img, (int(cx * img_w), int(cy * img_h)), 4, (0, 0, 255), -1)
    return img


def text(found):
    if found is None:
        return "no cap"
    return "x {:.3f}  y {:.3f}  width {:.3f}  height {:.3f}".format(*found)


def main():
    if len(sys.argv) > 1:
        img = cv2.imread(sys.argv[1])
        if img is None:
            sys.exit("cannot read " + sys.argv[1])
        found = find_cap(img)
        print(text(found))
        cv2.imwrite("cap_found.jpg", draw(img, found))
        return

    # same camera settings as cam_check.py
    cap = cv2.VideoCapture(0, cv2.CAP_V4L2)
    cap.set(cv2.CAP_PROP_FOURCC, cv2.VideoWriter_fourcc(*"MJPG"))
    cap.set(cv2.CAP_PROP_FRAME_WIDTH, 320)
    cap.set(cv2.CAP_PROP_FRAME_HEIGHT, 240)
    if not cap.isOpened():
        sys.exit("cannot open the camera")

    print("Ctrl+C to stop")
    last_print = 0
    try:
        while True:
            ok, img = cap.read()
            if not ok:
                time.sleep(0.1)
                continue
            # print and save two times a second
            if time.time() - last_print >= 0.5:
                found = find_cap(img)
                print(text(found), flush=True)
                cv2.imwrite("cap_found.jpg", draw(img, found))
                last_print = time.time()
    except KeyboardInterrupt:
        pass
    finally:
        cap.release()


if __name__ == "__main__":
    main()
