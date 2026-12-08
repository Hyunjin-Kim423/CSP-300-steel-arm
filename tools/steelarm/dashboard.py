#!/usr/bin/env python3
"""SteelArm launcher + dashboard: starts everything in ONE terminal and shows the state of each part.

Every program writes to its own log file (local/logs/session_<date>/<name>.log). The screen shows only a status table.
When something fails, its row shows the log file and the line number to look at.

Started by start_steelarm.bat (or tools/steelarm/steelarm.sh). Keys: [Y] start the arm (real modes), [Q] / Ctrl+C quit.
On quit the arm goes back to its start pose and turns torque off FIRST, then the rest stops.
"""
import json
import math
import os
import re
import select
import shutil
import signal
import subprocess
import sys
import termios
import threading
import time
import tty
from collections import deque
from datetime import datetime
from pathlib import Path

TOOLS = Path(__file__).resolve().parent
REPO = TOOLS.parents[1]
UNITY_DIR = REPO / "CSP-SteelArm"          # yolov8n-seg.pt lives here (the YOLO launch uses a relative path)
OBJECT_NODE = TOOLS / "object_target.py"
RECORD_RANGES = TOOLS / "record_ranges.py"
MOTOR_CHECK = TOOLS / "motor_check.py"
MANUAL_NODE = TOOLS / "manual_arm.py"
GRAB_LISTENER = TOOLS / "grab" / "grab_listener.py"
TAUGHT_GRAB = TOOLS / "grab" / "taught_bottle_grab.json"  # the taught grab place (pan raw + distance from the base)   # modes 7 / 8: runs grab/grab_cap.py on Grab (it opens the arm port)
CAMERA_DEV = "/dev/video0"                            # the arm camera (grab_cap.py opens camera 0)
# Arm settings, loaded in this order (a later file wins; each file holds only what it changes):
#   1. ros2_ws/src/arm_pointer/config/params.yaml          TEAM: all values (head mode uses only this)
#   2. ros2_ws/src/arm_pointer/config/params_object.yaml   TEAM: object modes only (desk-side ready pose)
#   3. local/arm_object.yaml    THIS PC only: object modes (record_pose.py without --shared)
#   4. local/arm_local.yaml     THIS PC only: every mode (try a value here before changing a team file)
# The source files are used directly (not the installed copy), so an edit counts at the next start.
ARM_CONFIG = REPO / "ros2_ws" / "src" / "arm_pointer" / "config"
PARAMS = ARM_CONFIG / "params.yaml"
PARAMS_OBJECT = ARM_CONFIG / "params_object.yaml"
LOCAL = REPO / "local"                     # machine-specific files and logs (git-ignored)
LOCAL_OBJECT = LOCAL / "arm_object.yaml"
LOCAL_ARM = LOCAL / "arm_local.yaml"
CALIB = LOCAL / "calibration" / "my_follower_arm.json"   # made from the motors by record_ranges.py --from-limits
USB_ID = "1a86:55d3"
MOTOR_CHECK_EVERY = 4.0
CALIB_RETRY_S = 10.0        # seconds between tries to read the calibration from the motors while it is missing     # seconds between motor pings while the arm program is not running

# Programs this launcher starts. One still running when a new session starts was left over by an earlier session
# (e.g. its window was closed): it holds port 10000 or the arm's serial port, so the new one fails.
LEFTOVER_PATTERNS = ("ros_tcp_endpoint", "yolo_bringup", "/yolo_ros/", "steelarm_calibration", "apriltag_node",
                     "image_proc/rectify_node", "arm_pointer", "object_target.py", "motor_check.py", "manual_arm.py",
                     "grab_listener.py", "grab_cap.py",
                     "tools/steelarm/dashboard.py")

MODES = {
    "1": ("head", False, "Follow the headset"),
    "2": ("object", False, "Point at the selected object"),
    "3": ("head", True, "Check only: follow the headset, DRY RUN (arm never moves)"),
    "4": ("object", True, "Check only: point at objects, DRY RUN (arm never moves)"),
    "5": ("manual", False, "App control: object menu actions (motions, point) + manual panel (wrist menu > Debug)"),
    "6": ("manual", True, "Check only: app control, DRY RUN (arm never moves; the app menus still work)"),
    "7": ("grab", False, "Grab demo: Grab on a bottle in the app menu -> the arm camera aims and picks it up (DY's grab/)"),
    "8": ("grab_look", False, "Grab check: like 7, but the arm only goes to the back pose and looks (moves the arm, no grab)"),
}

# ---------------------------------------------------------------- terminal helpers
GREEN, RED, YELLOW, GRAY, BOLD, RESET = "\033[32m", "\033[31m", "\033[33m", "\033[90m", "\033[1m", "\033[0m"
TAG = {"OK": GREEN + " OK " + RESET, "FAIL": RED + "FAIL" + RESET, "WAIT": YELLOW + "WAIT" + RESET,
       "TODO": YELLOW + " >> " + RESET, "--": GRAY + " -- " + RESET}
ERROR_RE = re.compile(r"Traceback|\[ERROR\]|\bFATAL\b|Error:|Exception:|process has died")


def now():
    return time.monotonic()


# ---------------------------------------------------------------- one managed program
class Proc:
    """A program started in its own process group, writing to its own log file.

    The log is read as it grows, so the dashboard can parse progress lines and remember where errors are.
    """

    def __init__(self, name, cmd, logdir, cwd=None, parse=None):
        self.name, self.cmd, self.cwd, self.parse = name, cmd, cwd, parse
        self.log = logdir / f"{name}.log"
        self.p = None
        self.offset = 0
        self.lineno = 0
        self.errors = []          # (line number, text): first line of each error
        self.started = None

    def start(self):
        env = dict(os.environ, PYTHONUNBUFFERED="1", RCUTILS_COLORIZED_OUTPUT="0", RCUTILS_LOGGING_BUFFERED_STREAM="0")
        # A restart appends to the same log: read only what this run writes (no old LOCKED line parsed again).
        if self.log.exists():
            data = self.log.read_bytes()
            self.offset, self.lineno = len(data), data.count(b"\n")
        f = open(self.log, "ab")
        f.write(f"$ {' '.join(map(str, self.cmd))}\n".encode())
        f.flush()
        self.p = subprocess.Popen(list(map(str, self.cmd)), stdout=f, stderr=subprocess.STDOUT, stdin=subprocess.DEVNULL,
                                  cwd=self.cwd, env=env, start_new_session=True)
        self.started = now()

    @property
    def running(self):
        return self.p is not None and self.p.poll() is None

    @property
    def exit_code(self):
        return None if self.p is None else self.p.poll()

    def read_new(self):
        if not self.log.exists():
            return
        try:
            with open(self.log, "rb") as f:
                f.seek(self.offset)
                data = f.read()
        except OSError:
            # The Windows drive (/mnt/c) sometimes fails a read for a moment (Errno 61): try again next time.
            return
        if not data:
            return
        # Only complete lines; keep a partial last line for next time.
        cut = data.rfind(b"\n") + 1
        self.offset += cut
        for raw in data[:cut].splitlines():
            self.lineno += 1
            line = raw.decode("utf-8", "replace")
            if ERROR_RE.search(line) and "do not appear to be synchronized" not in line:
                # A traceback is one error: keep its first line, but show the final "XxxError: ..." text.
                last = self.errors[-1] if self.errors else None
                in_tb = last and self.lineno - last[0] <= 40 and "Traceback" in last[1] and "process has died" not in line
                if in_tb and re.match(r"^\S*(Error|Exception)\b", line.split("] ")[-1]):
                    self.errors[-1] = (last[0], "Traceback ... " + line.strip()[-120:])
                elif not (in_tb and "Traceback" not in line):
                    self.errors.append((self.lineno, line.strip()[-140:]))
            if self.parse:
                self.parse(line)

    def where(self, err=None):
        err = err or (self.errors[0] if self.errors else None)
        rel = self.log.relative_to(REPO)
        return f"{rel} : line {err[0]}" if err else f"{rel}"

    def stop(self, sig=signal.SIGINT):
        if self.running:
            try:
                os.killpg(self.p.pid, sig)
            except ProcessLookupError:
                pass


# ---------------------------------------------------------------- ROS monitor (rates and targets)
class RosMonitor:
    def __init__(self):
        import rclpy
        from geometry_msgs.msg import PointStamped, PoseStamped
        from rclpy.qos import qos_profile_sensor_data
        from sensor_msgs.msg import CameraInfo
        rclpy.init()
        self.rclpy = rclpy
        self.node = rclpy.create_node("steelarm_dashboard")
        self.times = {k: deque(maxlen=200) for k in ("head", "camera", "yolo")}
        self.target = None          # (x, y, z, time)
        self.object = None
        self.joints = None          # (names, degrees, time) from /joint_states (arm_pointer)
        self.tag_seen = 0           # apriltag: camera frames with a detection / frames processed
        self.tag_frames = 0
        self.tag_last = None        # time of the last frame with a detection
        n = self.node
        # Status for the app HUD (std_msgs/String with JSON). The app only displays it.
        from std_msgs.msg import String
        self.String = String
        self.status_pub = n.create_publisher(String, "/steelarm/status", 10)
        # Commands from the app (std_msgs/String with JSON, e.g. {"cmd": "rescan_tag"}); handled by the dashboard loop.
        self.commands = deque(maxlen=10)
        n.create_subscription(String, "/steelarm/command", self._on_command, 10)
        # TF, to send where the robot base is after LOCK (robot gizmo in the app).
        from tf2_ros import Buffer, TransformListener
        self.tf = Buffer()
        self.tf_listener = TransformListener(self.tf, n)
        n.create_subscription(PoseStamped, "/quest/head/pose", lambda m: self.times["head"].append(now()), qos_profile_sensor_data)
        n.create_subscription(CameraInfo, "/quest/camera/camera_info", lambda m: self.times["camera"].append(now()), qos_profile_sensor_data)
        n.create_subscription(PointStamped, "/target_point", lambda m: setattr(self, "target", (m.point.x, m.point.y, m.point.z, now())), 10)
        n.create_subscription(PointStamped, "/object_target_point", lambda m: setattr(self, "object", (m.point.x, m.point.y, m.point.z, now())), 10)
        from sensor_msgs.msg import JointState
        n.create_subscription(JointState, "/joint_states", self._on_joints, 10)
        try:
            from apriltag_msgs.msg import AprilTagDetectionArray
            n.create_subscription(AprilTagDetectionArray, "/detections", self._on_tags, qos_profile_sensor_data)
        except Exception:
            pass
        try:
            from yolo_msgs.msg import DetectionArray
            n.create_subscription(DetectionArray, "/yolo/detections", lambda m: self.times["yolo"].append(now()), qos_profile_sensor_data)
        except Exception:
            pass
        threading.Thread(target=self._spin, daemon=True).start()

    def _on_joints(self, m):
        self.joints = (list(m.name), [math.degrees(p) for p in m.position], now())

    def _on_command(self, m):
        try:
            cmd = json.loads(m.data).get("cmd")
        except Exception:
            cmd = None
        if cmd:
            self.commands.append(cmd)

    def _on_tags(self, m):
        self.tag_frames += 1
        if len(m.detections) > 0:
            self.tag_seen += 1
            self.tag_last = now()

    def _spin(self):
        try:
            self.rclpy.spin(self.node)
        except Exception:
            pass

    def robot_pose(self):
        """base_link in quest_world as (position, x axis, z axis), or None before LOCK."""
        from rclpy.time import Time
        try:
            t = self.tf.lookup_transform("quest_world", "base_link", Time())
        except Exception:
            return None
        tr, q = t.transform.translation, t.transform.rotation

        def rot(v):
            x, y, z, w = q.x, q.y, q.z, q.w
            vx, vy, vz = v
            tx, ty, tz = 2 * (y * vz - z * vy), 2 * (z * vx - x * vz), 2 * (x * vy - y * vx)
            return [vx + w * tx + (y * tz - z * ty), vy + w * ty + (z * tx - x * tz), vz + w * tz + (x * ty - y * tx)]
        return [tr.x, tr.y, tr.z], rot((1.0, 0.0, 0.0)), rot((0.0, 0.0, 1.0))

    def publish_status(self, payload):
        self.status_pub.publish(self.String(data=json.dumps(payload)))

    def rate(self, key, window=3.0):
        t = now()
        recent = [x for x in self.times[key] if t - x < window]
        return len(recent) / window if len(recent) > 1 else 0.0

    def close(self):
        try:
            self.node.destroy_node()
            self.rclpy.try_shutdown()
        except Exception:
            pass


# ---------------------------------------------------------------- the dashboard
class Dashboard:
    def __init__(self, mode_key):
        self.kind, self.dry, self.mode_text = MODES[mode_key]
        self.t0 = now()
        stamp = datetime.now().strftime("%Y%m%d_%H%M%S")
        self.logdir = LOCAL / "logs" / f"session_{stamp}"
        self.logdir.mkdir(parents=True, exist_ok=True)
        self.events = deque(maxlen=4)
        self.port = None
        self.usb_note = "looking for the arm"
        self.calib_note = ""
        self.calib_tried_port = None
        self.calib_tried_at = 0.0
        self.adb = {"state": "--", "note": "checking"}
        self.quest_serial = ""
        self.motors = {"state": "--", "note": "waiting for the arm USB port"}
        self.port_lock = threading.Lock()   # the motor ping and the arm program never use the serial port together
        self.terminal_gone = False
        self.adb_done_serials = set()
        self.lock = {"state": "WAIT", "note": "waiting for camera frames", "last_progress": None,
                     "progress": "", "rejected": 0, "disagree": False, "spread": ""}   # details for the app
        self.arm = {"note": "", "torque": False, "last": ""}
        self.object_note = ""
        self.manual_note = "open the app: wrist menu > Debug > Manual control"
        self.grab_note = "select a bottle in the app, then Grab in its menu"
        self.grab_guide = ""
        self.ar_seen = 0.0          # time of the last selected-object point used for the AR check
        self.ar_offset = None       # (cm farther, deg left) of the last AR check        # grab_cap.py's last word about the bottle (position, grabbed or not)
        self.quit = False
        self.arm_requested = False
        self.rescanning = False
        self.stopping = False
        self.procs = {}
        self.ros = None
        self.aim_up = os.environ.get("AIM_UP")

    @property
    def no_lock(self):
        """Modes whose arm program needs no LOCK: the app's manual panel / menu, or the arm camera (grab)."""
        return self.kind in ("manual", "grab", "grab_look")

    @property
    def grab_mode(self):
        return self.kind in ("grab", "grab_look")

    # ---------- events
    def event(self, text):
        self.events.appendleft(f"{datetime.now():%H:%M:%S}  {text}")

    # ---------- program parsers
    def parse_lock(self, line):
        m = re.search(r"collecting samples (\d+)/(\d+)", line)
        if "LOCKED" in line:
            spread = re.search(r"spread ([\d.]+) cm / ([\d.]+) deg", line)
            self.lock.update(state="OK", note="LOCKED" + (f" (spread {spread.group(1)} cm / {spread.group(2)} deg)" if spread else ""),
                             spread=f"{spread.group(1)}cm / {spread.group(2)}" if spread else "", disagree=False)
            self.event("LOCKED: headset and robot coordinates aligned")
        elif m:
            rejected = re.search(r"\((\d+) tilted", line)
            self.lock.update(state="TODO", note=f"collecting {m.group(1)}/{m.group(2)}: keep looking at the tag, hold still",
                             last_progress=now(), progress=f"{m.group(1)}/{m.group(2)}",
                             rejected=int(rejected.group(1)) if rejected else 0, disagree=False)
        elif "samples disagree" in line:
            agree = re.search(r"(\d+)/(\d+) agree", line)   # the app's gauge shows how many samples agree
            self.lock.update(state="TODO", note="samples disagree: hold the headset still", last_progress=now(), disagree=True,
                             progress=f"{agree.group(1)}/{agree.group(2)}" if agree else self.lock["progress"])

    def taught_grab_place(self):
        """(distance from the base in m, direction in deg in base_link) of the taught grab place, or None."""
        try:
            taught = json.loads(TAUGHT_GRAB.read_text())
            front, sign = 1976.0, -1
            try:
                import yaml
                p = yaml.safe_load(PARAMS.read_text())["pointer_node"]["ros__parameters"]
                front, sign = float(p.get("pan_front_raw", front)), int(p.get("pan_sign", sign))
            except Exception:
                pass
            # The hand faces the target whose MIRRORED point gives this pan (object_target.py); so the target
            # direction is the pan direction - 180 deg.
            pan_deg = (float(taught["raw"]["shoulder_pan"]) - front) / sign * 360.0 / 4096.0
            return float(taught["model_dist_cm"]) / 100.0, pan_deg - 180.0
        except Exception:
            return None

    def grab_ar_check(self):
        """Modes 7 / 8: when a bottle is selected in the app (and LOCKED), compare the AR position with the taught
        grab place, before any Grab. A coarse check (the AR point is on the object's surface, plus the LOCK error);
        the arm camera fixes the last cm."""
        o = self.ros.object if self.ros else None
        if not o or o[3] <= self.ar_seen:
            return
        new_selection = o[3] - self.ar_seen > 1.5   # object_target repeats the point for 1 s after a selection
        self.ar_seen = o[3]
        if not new_selection:
            return
        place = self.taught_grab_place()
        if place is None:
            return
        x, y = -o[0], -o[1]          # /object_target_point is mirrored (-x, -y, z)
        far_cm = (math.hypot(x, y) - place[0]) * 100.0
        left_deg = (math.degrees(math.atan2(y, x)) - place[1] + 180.0) % 360.0 - 180.0
        self.ar_offset = (far_cm, left_deg)
        side = f"{abs(left_deg):.0f} deg {'left' if left_deg > 0 else 'right'}" if abs(left_deg) >= 3 else "centered"
        inside = -7.0 <= far_cm <= 3.5 and abs(left_deg) <= 26.0
        self.event(f"AR check: bottle {far_cm:+.1f} cm {'farther' if far_cm > 0 else 'nearer'}, {side} "
                   f"(seen from behind the arm) -> {'inside' if inside else 'OUTSIDE'} the grab range "
                   f"(-7..+3.5 cm, +-26 deg)")

    def parse_grab_guide(self, line):
        """grab_cap.py's camera and gripper lines -> what to do with the bottle (modes 7 / 8)."""
        guide = None
        m = re.search(r"bottle is ([+-]?[\d.]+) cm from the taught distance", line)
        if m:
            off = float(m.group(1))       # + = farther from the arm than the taught place
            if self.ar_offset is not None:    # AR estimate vs camera estimate, for the analysis
                f = LOCAL / "logs" / "grab_ar_vs_camera.csv"
                new = not f.exists()
                with open(f, "a") as out:
                    if new:
                        out.write("time,ar_farther_cm,ar_left_deg,camera_farther_cm\n")
                    out.write(f"{datetime.now():%Y-%m-%d %H:%M:%S},{self.ar_offset[0]:.1f},{self.ar_offset[1]:.1f},{off:.1f}\n")
            guide = (f"bottle position OK ({off:+.1f} cm)" if abs(off) <= 1.0 else
                     f"move the bottle {abs(off):.1f} cm {'CLOSER to' if off > 0 else 'AWAY from'} the arm "
                     f"(now {off:+.1f} cm; it reaches -7 to +3.5 cm)")
        elif "too FAR" in line:
            guide = "too far: the arm cannot reach -> move the bottle closer to the arm"
        elif "too NEAR" in line:
            guide = "too near -> move the bottle away from the arm"
        elif "too far to the side" in line:
            guide = "too far to the side -> put the bottle at the taught place, in front of the arm camera"
        elif re.search(r"no cap in the picture|lost the cap|could not center the cap|part of the cap is outside", line):
            guide = "camera cannot see the whole cap -> bottle at the taught place, cap facing the camera, enough light"
        m = re.search(r"Present gripper raw (\d+) \(target (\d+)\)", line)
        if m:
            got, goal = int(m.group(1)), int(m.group(2))
            guide = ("GRABBED NOTHING (gripper closed fully) -> check the bottle position with mode 8"
                     if abs(got - goal) <= 20 else f"gripper is holding something (raw {got}, target {goal})")
        if guide:
            self.grab_note = self.grab_guide = guide
            self.event(guide)

    def parse_arm(self, line):
        if self.grab_mode:
            for key, note in (("Grab received", "grab running: stay next to the arm (Q stops)"),
                              ("waiting for the next Grab", "done: select a bottle, then Grab again"),
                              ("waiting for Grab", "select a bottle in the app, then Grab in its menu")):
                if key in line:
                    if key == "Grab received":
                        self.grab_guide = ""
                    elif self.grab_guide:          # keep what the last try said about the bottle
                        note = f"{note}  | last try: {self.grab_guide}"
                    self.grab_note = note
                    self.event(note)
            if "can be picked up now" in line or "Cannot read the camera" in line or "Nothing was moved" in line:
                self.event(line.split("] ")[-1][:110])
            self.parse_grab_guide(line)
        m = re.search(r"action (start|done): (.*)", line)
        if m:
            self.event(f"action {m.group(1)}: {m.group(2)[:90]}")
        elif "not available yet" in line or "no motion file" in line or "no selected object" in line:
            self.event(line.split("] ")[-1][:110])
        if "manual panel connected" in line:
            self.manual_note = "panel connected: the arm follows the app's manual panel"
            self.event("manual panel connected")
        elif "no message from the manual panel" in line:
            self.manual_note = "open the app: wrist menu > Debug > Manual control (arm holds its pose)"
        if "Torque ENABLED" in line:
            self.arm["torque"] = True
            self.event("arm torque ON")
        elif "Torque disabled" in line:
            self.arm["torque"] = False
            self.event("arm torque OFF")
        elif "ready pose reached" in line:
            self.event("arm reached the ready pose")
        elif "outside" in line and "ignored" in line:
            self.arm["last"] = "target is outside the pan range (ignored)"
        m = re.search(r"\] (\[dry-run\] )?(idle|track|hold|return): (.*)", line)
        if m:
            self.arm["last"] = f"{m.group(2)}: {m.group(3)}"[:90]
        m = re.search(r"target x=.*", line)
        if m:
            self.arm["last"] = m.group(0)[:90]

    def parse_object(self, line):
        m = re.search(r"object at (.*)", line)
        if m:
            self.object_note = m.group(1)[:95]
        elif "stopped" in line:
            self.object_note = "no object selected (deselected or lost)"
        elif "no base_link" in line:
            self.object_note = "waiting for LOCK"

    # ---------- Windows-side helpers (run in background threads)
    def usb_loop(self):
        tried = 0.0
        while not self.quit:
            port = self.find_port()
            if port:
                if port != self.port:
                    self.event(f"arm USB port: {port}")
                self.port, self.usb_note = port, os.path.realpath(port)
                # Retry every CALIB_RETRY_S while it is missing (e.g. the motor power was off at the first try).
                if not CALIB.exists() and (self.calib_tried_port != port or now() - self.calib_tried_at > CALIB_RETRY_S):
                    self.make_calibration(port)
                self.check_motors(port)
            else:
                self.port = None
                self.motors = {"state": "--", "note": "waiting for the arm USB port"}
                if not shutil.which("usbipd.exe"):
                    self.usb_note = "no port, and usbipd.exe is not reachable: in PowerShell run  usbipd attach --wsl --hardware-id " + USB_ID
                elif now() - tried > 8:
                    tried = now()
                    self.usb_note = "attaching with usbipd ..."
                    try:
                        r = subprocess.run(["usbipd.exe", "attach", "--wsl", "--hardware-id", USB_ID],
                                           capture_output=True, text=True, timeout=30)
                        out = (r.stdout + r.stderr).strip().splitlines()
                        self.usb_note = ("usbipd: " + out[-1][:80]) if out else "usbipd attach done, waiting for the port"
                        if r.returncode != 0:
                            self.usb_note += "  (arm USB plugged in? first time: 'usbipd bind' as admin)"
                    except Exception as e:
                        self.usb_note = f"usbipd error: {e}"[:90]
            time.sleep(1.0)

    def check_motors(self, port):
        """Ping the motors (read-only) while the arm program is not running: USB can be there with the motors off."""
        arm = self.procs.get("arm")
        if arm and arm.running:
            self.motors = {"state": "OK", "note": "in use by the arm program"}
            return
        if self.stopping or now() - getattr(self, "_last_motor_check", -99.0) < MOTOR_CHECK_EVERY:
            return
        self._last_motor_check = now()
        with self.port_lock:
            arm = self.procs.get("arm")
            if arm and arm.running:
                return
            try:
                r = subprocess.run(["python3", MOTOR_CHECK, "--port", port], capture_output=True, text=True, timeout=10)
                out = (r.stdout.strip().splitlines() or [r.stderr.strip()[-80:] or "no output"])[-1]
            except Exception as e:
                self.motors = {"state": "FAIL", "note": f"motor check failed: {e}"[:90]}
                return
        before = self.motors["state"]
        if r.returncode == 0:
            self.motors = {"state": "OK", "note": "all 6 motors answer"}
        elif "none" in out:
            self.motors = {"state": "FAIL", "note": "no motor answers: motor power off or the emergency stop pressed?"}
        else:
            self.motors = {"state": "FAIL", "note": f"only some motors answer ({out}): check the motor cables"}
        if self.motors["state"] != before and before != "--":
            self.event(f"motors: {self.motors['note']}")

    def make_calibration(self, port):
        """First run on a PC: read the arm's calibration from the motors (read-only) into local/calibration/."""
        self.calib_tried_port = port
        self.calib_tried_at = now()
        self.calib_note = "reading the arm calibration from the motors ..."
        self.event("no arm calibration on this PC: reading it from the motors (read-only)")
        try:
            r = subprocess.run(["python3", RECORD_RANGES, "--from-limits", "--port", port],
                               capture_output=True, text=True, timeout=30)
            if r.returncode == 0 and CALIB.exists():
                self.calib_note = ""
                self.event("arm calibration saved: local/calibration/my_follower_arm.json")
            else:
                last = [l for l in (r.stdout + r.stderr).splitlines() if l.startswith("!!!")]
                self.calib_note = (last[-1][4:] if last else "failed") + f" -> fix it (motor power, cables); retrying every {CALIB_RETRY_S:.0f} s"
        except Exception as e:
            self.calib_note = f"calibration read failed: {e}"[:90]

    @staticmethod
    def usb_hwid(port):
        """vendor:product of the USB device behind a tty (the id 'usbipd attach --hardware-id' uses), e.g. 1a86:55d3."""
        try:
            name = os.path.basename(os.path.realpath(port))
            iface = os.path.realpath(f"/sys/class/tty/{name}/device")
            for d in (iface, os.path.dirname(iface)):
                v, p = os.path.join(d, "idVendor"), os.path.join(d, "idProduct")
                if os.path.exists(v) and os.path.exists(p):
                    return f"{open(v).read().strip()}:{open(p).read().strip()}"
        except Exception:
            pass
        return USB_ID if port and "1a86" in port else ""

    @staticmethod
    def usb_serial(port):
        """USB serial number of the chip behind a tty (sysfs), e.g. 5A7C122241. Empty if unknown."""
        try:
            name = os.path.basename(os.path.realpath(port))
            iface = os.path.realpath(f"/sys/class/tty/{name}/device")
            for d in (iface, os.path.dirname(iface)):
                f = os.path.join(d, "serial")
                if os.path.exists(f):
                    return open(f).read().strip()
        except Exception:
            pass
        m = re.search(r"_([0-9A-Za-z]+)-if\d+", port or "")
        return m.group(1) if m else ""

    @staticmethod
    def find_port():
        import glob
        for pattern in ("/dev/serial/by-id/*1a86*", "/dev/ttyACM*", "/dev/ttyUSB*"):
            hits = sorted(glob.glob(pattern))
            if hits:
                return hits[0]
        return None

    def adb_loop(self):
        while not self.quit:
            if not shutil.which("adb.exe"):
                self.adb = {"state": "FAIL", "note": "adb.exe not reachable from WSL (add platform-tools to the Windows PATH)"}
                time.sleep(5)
                continue
            try:
                r = subprocess.run(["adb.exe", "devices"], capture_output=True, text=True, timeout=10)
                devs = [l.split()[0] for l in r.stdout.splitlines()[1:] if l.strip().endswith("device")]
                bad = [l for l in r.stdout.splitlines()[1:] if "unauthorized" in l]
                if not devs:
                    self.adb = {"state": "TODO", "note": "headset not found: connect the USB cable" +
                                (" and allow USB debugging in the headset" if bad else "")}
                else:
                    serial = devs[0]
                    self.quest_serial = serial
                    rev = subprocess.run(["adb.exe", "reverse", "--list"], capture_output=True, text=True, timeout=10).stdout
                    if "tcp:10000" not in rev:
                        subprocess.run(["adb.exe", "reverse", "tcp:10000", "tcp:10000"], capture_output=True, timeout=10)
                        self.event("adb reverse tcp:10000 set")
                    if serial not in self.adb_done_serials:
                        # Keep the headset awake when it is not worn: if it sleeps, Quest can recenter and the LOCK breaks.
                        subprocess.run(["adb.exe", "shell", "setprop", "debug.oculus.guardian_pause", "1"], capture_output=True, timeout=10)
                        subprocess.run(["adb.exe", "shell", "am", "broadcast", "-a", "com.oculus.vrpowermanager.prox_close"],
                                       capture_output=True, timeout=10)
                        self.adb_done_serials.add(serial)
                        self.event("headset: reverse port + stay-awake set")
                    self.adb = {"state": "OK", "note": f"{serial}: port 10000 reversed, stays awake"}
            except Exception as e:
                self.adb = {"state": "FAIL", "note": f"adb error: {e}"[:90]}
            time.sleep(5)

    # ---------- starting programs
    def add(self, name, cmd, cwd=None, parse=None):
        p = Proc(name, cmd, self.logdir, cwd=cwd, parse=parse)
        p.start()
        self.procs[name] = p
        self.event(f"started {name}")
        return p

    def start_programs(self):
        self.add("endpoint", ["ros2", "run", "ros_tcp_endpoint", "default_server_endpoint", "--ros-args", "-p", "ROS_IP:=0.0.0.0"])
        time.sleep(2)
        self.add("yolo", ["ros2", "launch", "yolo_bringup", "yolo.launch.py", "model:=yolov8n-seg.pt", "retina_masks:=True",
                          "threshold:=0.3", "input_image_topic:=/quest/camera/image_raw",
                          "use_debug:=False"], cwd=UNITY_DIR)   # debug_node only draws images, and crashes (cv_bridge)
        self.start_head_target()
        # manual: the menu actions turn toward the selected object; grab: the AR position check (needs LOCK)
        if self.kind in ("object", "manual", "grab", "grab_look"):
            self.add("object_target", ["python3", OBJECT_NODE], parse=self.parse_object)

    def start_head_target(self):
        self.add("head_target", ["ros2", "launch", "steelarm_calibration", "head_target.launch.py", "alignment:=tag_once"],
                 parse=self.parse_lock)

    def rescan_tag(self):
        """AprilTag LOCK again (app: Connection > Re-scan AprilTag, or [R] here). Restarts head_target (tag_align_once
        locks once and stops). The old alignment stays in TF until the new LOCK replaces it."""
        if self.rescanning or self.stopping:
            return
        self.rescanning = True
        self.event("re-scan AprilTag: restarting head_target, look at the tag")

        def work():
            try:
                old = self.procs.get("head_target")
                if old:
                    old.stop(signal.SIGINT)
                    end = now() + 6
                    while old.running and now() < end:
                        time.sleep(0.2)
                    old.stop(signal.SIGKILL)
                self.lock.update(state="WAIT", note="re-scan: waiting for camera frames", last_progress=None,
                                 progress="", rejected=0, disagree=False, spread="")
                if self.ros:
                    self.ros.tag_seen = self.ros.tag_frames = 0
                    self.ros.tag_last = None
                if not self.stopping:
                    self.start_head_target()
            finally:
                self.rescanning = False

        threading.Thread(target=work, daemon=True).start()

    def arm_cmd(self):
        if self.kind == "manual":   # tools/steelarm/manual_arm.py instead of arm_pointer (one program uses the arm)
            return ["python3", MANUAL_NODE, "--port", self.port] + (["--dry"] if self.dry else [])
        if self.grab_mode:          # DY's grab listener; its grab_cap.py opens the port given here
            return ["env", f"SO101_PORT={self.port}", f"SO101_CALIB={CALIB}", "python3", GRAB_LISTENER] + \
                   (["look"] if self.kind == "grab_look" else [])
        cmd = ["ros2", "run", "arm_pointer", "pointer_node", "--ros-args", "--params-file", PARAMS]
        if self.kind == "object":
            cmd += ["--params-file", PARAMS_OBJECT]
            if LOCAL_OBJECT.exists():
                cmd += ["--params-file", LOCAL_OBJECT]
            cmd += ["-r", "target_point:=/object_target_point", "-p", "target_side:=1"]
        if LOCAL_ARM.exists():
            cmd += ["--params-file", LOCAL_ARM]
        if self.kind == "object" and self.aim_up:
            cmd += ["-p", f"wrist_zero_raw:={round(2070 - float(self.aim_up) * 4096 / 360)}"]
        cmd += ["-p", f"port:={self.port}", "-p", f"dry_run:={'true' if self.dry else 'false'}", "-p", "vertical_ik:=true",
                "-p", f"calibration_file:={CALIB}"]
        return cmd

    # ---------- checks used by the rows and by [Y]
    def files_state(self):
        missing = []
        if not CALIB.exists():
            missing.append("arm calibration (" + (self.calib_note or "made automatically when the arm USB is found") + ")")
        if not PARAMS.exists():
            missing.append("arm_pointer/config/params.yaml")
        if self.kind == "object" and not PARAMS_OBJECT.exists():
            missing.append("arm_pointer/config/params_object.yaml")
        return missing

    def target_state(self):
        """(state, note, ok_for_arm)"""
        if self.grab_mode:          # the app only says "grab"; the arm camera finds the bottle
            arm = self.procs.get("arm")
            if not (arm and arm.running):
                return "--", "starts with the arm (arm folded at rest, torque off)", True
            return "TODO", self.grab_note, True
        if self.kind == "manual":   # no target and no LOCK needed: the app's manual panel sends the joints
            arm = self.procs.get("arm")
            if not (arm and arm.running):
                return "--", "starts with the arm", True
            return ("OK" if self.manual_note.startswith("panel connected") else "TODO"), self.manual_note, True
        if self.lock["state"] != "OK":
            return "--", "waiting for LOCK", False
        if self.kind == "head":
            t = self.ros.target if self.ros else None
            if not t or now() - t[3] > 1.0:
                return "WAIT", "no /target_point yet (is the head pose streaming?)", False
            dist, bearing = math.hypot(t[0], t[1]), math.degrees(math.atan2(t[1], t[0]))
            note = f"headset {dist:.2f} m away, {bearing:+.0f} deg from straight ahead, height {t[2]:+.2f} m"
            if abs(bearing) > 40 or dist > 1.5:
                return "FAIL", note + "  -> not 'in front of the tag'? stale LOCK: restart", False
            return "OK", note, True
        o = self.ros.object if self.ros else None
        if not o or now() - o[3] > 1.0:
            return "TODO", "select an object with the trigger" + (f"  (last: {self.object_note})" if self.object_note else ""), True
        return "OK", self.object_note or "object selected", True

    # ---------- arm start / stop
    def try_start_arm(self, auto=False):
        if "arm" in self.procs and self.procs["arm"].running:
            return
        reasons = []
        if not self.port:
            reasons.append("no arm USB port")
        if self.files_state():
            reasons.append("missing files")
        if self.motors["state"] == "FAIL":
            reasons.append(self.motors["note"])
        if self.grab_mode and not os.path.exists(CAMERA_DEV):
            reasons.append(f"no arm camera ({CAMERA_DEV}): attach it to WSL with usbipd")
        if not self.dry and not self.no_lock:
            if self.lock["state"] != "OK":
                reasons.append("not LOCKED yet")
            ts, tnote, ok = self.target_state()
            if not ok and self.lock["state"] == "OK":
                reasons.append(tnote)
        if reasons:
            if not auto:
                self.event("cannot start the arm: " + "; ".join(reasons))
            return
        cmd = self.arm_cmd()
        files = [Path(c).name if "/local/" not in str(c) else "local/" + Path(c).name
                 for i, c in enumerate(cmd) if i and cmd[i - 1] == "--params-file"]
        self.event("arm settings (later wins): " + " -> ".join(files))
        with self.port_lock:     # waits for a motor ping in progress (< 1 s)
            self.add("arm", cmd, parse=self.parse_arm)

    def shutdown(self):
        if self.stopping:
            return
        self.stopping = True
        arm = self.procs.get("arm")
        if arm and arm.running:
            self.event("stopping the arm first: it returns to the start pose, then torque off ...")
            arm.stop(signal.SIGINT)
            end = now() + 25
            while arm.running and now() < end:
                arm.read_new()
                self.draw()
                time.sleep(0.2)
            if arm.running:
                arm.stop(signal.SIGTERM)
        for p in self.procs.values():
            p.stop(signal.SIGINT)
        end = now() + 6
        while any(p.running for p in self.procs.values()) and now() < end:
            time.sleep(0.2)
        for p in self.procs.values():
            p.stop(signal.SIGKILL)
        self.quit = True

    # ---------- screen
    def rows(self):
        R = []
        missing = self.files_state()
        R.append(("Arm USB", "OK" if self.port else "TODO", self.port and f"{self.port.split('/')[-1]} -> {self.usb_note}" or self.usb_note))
        R.append(("Motors", self.motors["state"], self.motors["note"]))
        R.append(("Headset (adb)", self.adb["state"], self.adb["note"]))
        extras = [n for f, n in ((LOCAL_OBJECT, "local/arm_object.yaml"), (LOCAL_ARM, "local/arm_local.yaml"))
                  if f.exists() and (self.kind == "object" or f is LOCAL_ARM)]
        R.append(("Arm settings", "FAIL" if missing else "OK", "missing: " + ", ".join(missing) if missing else
                  "arm_pointer/config/params.yaml" + (" + params_object.yaml" if self.kind == "object" else "") +
                  (" + " + " + ".join(extras) if extras else "") +
                  (f" + AIM_UP {self.aim_up} deg" if self.aim_up else "")))
        R.append(self.proc_row("ROS endpoint", "endpoint", "running"))
        head, cam = (self.ros.rate("head"), self.ros.rate("camera")) if self.ros else (0, 0)
        if head > 2:
            R.append(("App stream", "OK", f"head pose {head:.0f} Hz, camera {cam:.1f} Hz"))
        else:
            R.append(("App stream", "TODO", "start the app on the headset (nothing received yet)" if now() - self.t0 > 5 else "waiting"))
        yolo = self.ros.rate("yolo") if self.ros else 0
        R.append(self.proc_row("YOLO", "yolo", f"running, results {yolo:.1f} Hz" if yolo else "running (no results yet: needs camera frames)"))
        # LOCK
        hp = self.procs.get("head_target")
        if self.rescanning:
            R.append(("LOCK", "TODO", "re-scan: restarting head_target ..."))
        elif hp and not hp.running:
            R.append(self.proc_row("LOCK", "head_target", ""))
        else:
            st, note = self.lock["state"], self.lock["note"]
            if st != "OK" and head > 2 and cam > 0:
                st = "TODO"
                if self.lock["last_progress"] is None:
                    note = "look at the AprilTag from the front, 0.4-0.5 m"
                    if now() - self.t0 > 40:
                        note += "  (no detection yet: is the tag covered, e.g. by a cable? enough light?)"
            R.append(("LOCK", st, note))
        if self.grab_mode:
            cam = os.path.exists(CAMERA_DEV)
            R.append(("Arm camera", "OK" if cam else "TODO", f"{CAMERA_DEV} found" if cam else
                      "not in WSL: PowerShell  usbipd list  ->  usbipd attach --wsl --busid <camera busid>"))
        ts, tnote, _ = self.target_state()
        R.append(({"head": "Target", "object": "Object", "grab": "Grab", "grab_look": "Grab"}.get(self.kind, "Manual"), ts, tnote))
        # arm
        arm = self.procs.get("arm")
        if arm and arm.running:
            what = "DRY RUN (never moves)" if self.dry else ("torque ON" if self.arm["torque"] else "starting")
            R.append(("Arm", "OK", f"{what}  {self.arm['last']}"))
        elif arm and not arm.running and arm.exit_code not in (0, None) and not self.stopping:
            R.append(self.proc_row("Arm", "arm", ""))
        elif self.dry:
            R.append(("Arm", "WAIT", "dry run starts when the arm USB port is found"))
        else:
            ready = self.port and not missing and (self.lock["state"] == "OK" or self.no_lock)
            R.append(("Arm", "TODO" if ready else "--", "press [Y] to enable torque and start" if ready else
                      "waits for USB + files" + ("" if self.no_lock else " + LOCK")))
        return R

    def proc_row(self, label, name, ok_note):
        p = self.procs.get(name)
        if p is None:
            return (label, "--", "not started")
        if p.running:
            # Running, but a node inside a launch may have died: ros2 launch reports it in the log.
            died = [e for e in p.errors if "process has died" in e[1]]
            if died:
                first = p.errors[0]
                return (label, "FAIL", f"a node died -> {p.where(first)}")
            return (label, "OK", ok_note)
        first = p.errors[0] if p.errors else None
        return (label, "FAIL", f"exited (code {p.exit_code}) -> {p.where(first)}")

    def hangup(self):
        """The terminal window was closed: still stop everything properly (arm first), just without a screen."""
        self.terminal_gone = True
        self.shutdown()

    def draw(self):
        for p in self.procs.values():
            p.read_new()
        if self.terminal_gone:
            return
        if self.dry and not self.stopping and "arm" not in self.procs and self.port and not self.files_state():
            self.try_start_arm(auto=True)
        mode = f"{self.mode_text}"
        out = [f"{BOLD}SteelArm{RESET}  mode {self.kind}{' (dry run)' if self.dry else ''}: {mode}"
               f"{' ' * 4}{datetime.now():%H:%M:%S}", "-" * 100]
        rows = self.rows()
        for label, st, note in rows:
            out.append(f" {label:<14} [{TAG.get(st, st)}]  {note}")
        out.append("-" * 100)
        errs = [(p, e) for p in self.procs.values() for e in p.errors[-2:]]
        self.send_status(rows, errs)
        if errs:
            out.append(" Recent errors (file : line):")
            for p, e in errs[-4:]:
                out.append(f"   {p.where(e)}   {GRAY}{e[1][:70]}{RESET}")
        out.append(" Events:")
        out += [f"   {e}" for e in self.events]
        out.append("-" * 100)
        keys = ("[R] re-scan tag   [Q] / Ctrl+C quit" if self.dry else
                "[Y] start the arm   [R] re-scan tag   [Q] / Ctrl+C quit (the arm folds first)")
        out.append(f" {keys}      logs: {self.logdir.relative_to(REPO)}/")
        sys.stdout.write("\033[H\033[2J" + "\n".join(out) + "\n")
        sys.stdout.flush()

    def send_status(self, rows, errs):
        """The same table, for the app HUD (2 Hz, from draw)."""
        if not self.ros or now() - getattr(self, "_last_status", 0) < 0.5:
            return
        self._last_status = now()
        payload = {"mode": f"{self.kind}{' (dry run)' if self.dry else ''}",
                   "rows": [{"label": l, "state": st, "note": str(n)} for l, st, n in rows],
                   "errors": [f"{p.where(e)}  {e[1][:60]}" for p, e in errs[-3:]],
                   "has_robot": False}
        # Values for the app's wrist menu (Connection / Debug tabs).
        payload.update(quest_serial=self.quest_serial if self.adb["state"] == "OK" else "",
                       arm_hwid=self.usb_hwid(self.port) if self.port else "",
                       tag_seen=self.ros.tag_seen, tag_frames=self.ros.tag_frames,
                       lock_state=self.lock["state"], lock_note=self.lock["note"],
                       lock_progress=self.lock["progress"], lock_rejected=self.lock["rejected"],
                       lock_disagree=self.lock["disagree"], lock_spread=self.lock["spread"],
                       tag_age=round(now() - self.ros.tag_last, 1) if self.ros.tag_last else -1.0)
        j = self.ros.joints
        if j:
            payload.update(joint_names=j[0], joints_deg=[round(d, 1) for d in j[1]], joints_age=round(now() - j[2], 1))
        else:
            payload.update(joints_age=-1.0)
        o = self.ros.object
        if o and now() - o[3] < 2.0:
            payload.update(object_base=[round(v, 3) for v in o[:3]])
        pose = self.ros.robot_pose() if self.lock["state"] == "OK" else None
        if pose:
            payload.update(has_robot=True, robot_p=pose[0], robot_ax=pose[1], robot_az=pose[2])
        try:
            self.ros.publish_status(payload)
        except Exception:
            pass

    # ---------- main loop
    def run(self):
        threading.Thread(target=self.usb_loop, daemon=True).start()
        threading.Thread(target=self.adb_loop, daemon=True).start()
        self.ros = RosMonitor()
        self.start_programs()
        fd = sys.stdin.fileno()
        old = termios.tcgetattr(fd)
        tty.setcbreak(fd)
        try:
            while not self.quit:
                if self.grab_mode:
                    self.grab_ar_check()
                while self.ros.commands:
                    if self.ros.commands.popleft() == "rescan_tag":
                        self.rescan_tag()
                self.draw()
                if self.terminal_gone:
                    break
                if select.select([sys.stdin], [], [], 0.5)[0]:
                    k = sys.stdin.read(1).lower()
                    if k == "y" and not self.dry:
                        self.try_start_arm()
                    elif k == "r":
                        self.rescan_tag()
                    elif k == "q":
                        self.shutdown()
        except KeyboardInterrupt:
            self.shutdown()
        finally:
            if not self.stopping:
                self.shutdown()
            try:
                termios.tcsetattr(fd, termios.TCSADRAIN, old)
            except Exception:
                pass            # the terminal is gone
            self.ros.close()
            if not self.terminal_gone:
                self.summary()

    def summary(self):
        print("\nStopped. Logs:", self.logdir)
        for p in self.procs.values():
            p.read_new()
            if p.errors:
                print(f"  {p.name}: first error at {p.where(p.errors[0])}")


def find_leftovers():
    """Programs of this launcher that are still running (from an earlier session): [(pid, command line)]."""
    mine = {os.getpid(), os.getppid()}
    hits = []
    for d in os.listdir("/proc"):
        if not d.isdigit() or int(d) in mine:
            continue
        try:
            cmd = open(f"/proc/{d}/cmdline", "rb").read().replace(b"\0", b" ").decode("utf-8", "replace").strip()
        except OSError:
            continue
        if cmd and any(p in cmd for p in LEFTOVER_PATTERNS):
            hits.append((int(d), cmd))
    return hits


def port_in_use(port):
    import socket
    s = socket.socket(socket.AF_INET, socket.SOCK_STREAM)
    try:
        s.bind(("0.0.0.0", port))
        return False
    except OSError:
        return True
    finally:
        s.close()


def stop_leftovers():
    """Offer to stop programs left over by an earlier session. Returns False to quit."""
    hits = find_leftovers()
    if hits:
        print(f"{YELLOW}{BOLD}Programs from an earlier session are still running{RESET} (its window was probably closed):")
        for pid, cmd in hits[:12]:
            print(f"  {pid:>7}  {cmd[:110]}")
        if len(hits) > 12:
            print(f"  ... and {len(hits) - 12} more")
        print("They hold port 10000 / the arm's serial port, so this session would fail.")
        k = input("Stop them now? [Enter] = yes, n = no (continue anyway), q = quit: ").strip().lower()
        if k == "q":
            return False
        if k != "n":
            for pid, _ in hits:
                try:
                    os.kill(pid, signal.SIGINT)   # the arm program folds the arm and turns the torque off first
                except ProcessLookupError:
                    pass
            print("Stopping (the arm may first return to its start pose) ...")
            end = now() + 15
            while now() < end and any(os.path.exists(f"/proc/{pid}") for pid, _ in hits):
                time.sleep(0.3)
            for pid, _ in hits:
                try:
                    os.kill(pid, signal.SIGKILL)
                except ProcessLookupError:
                    pass
            time.sleep(0.5)
            print(f"{GREEN}Stopped.{RESET}\n")
    if port_in_use(10000):
        print(f"{RED}Port 10000 is still in use{RESET} by another program: the ROS endpoint will fail.")
        print("  Find it with:  ss -ltnp 'sport = :10000'    or restart WSL (PowerShell: wsl --shutdown).")
        if input("Continue anyway? [y/N]: ").strip().lower() != "y":
            return False
    return True


def choose_mode():
    if len(sys.argv) > 1 and sys.argv[1] in MODES:
        return sys.argv[1]
    print(f"{BOLD}SteelArm launcher{RESET}\n")
    for k, (_, _, text) in MODES.items():
        print(f"  {k}  {text}")
    while True:
        k = input(f"\nChoose a mode [1-{len(MODES)}]: ").strip()
        if k in MODES:
            return k


def main():
    if os.environ.get("CONDA_DEFAULT_ENV") not in (None, "", "base"):
        print("!!! a conda env is active. Run 'conda deactivate' and start again.")
        return 1
    if not stop_leftovers():
        return 1
    key = choose_mode()
    dash = Dashboard(key)
    signal.signal(signal.SIGTERM, lambda *a: dash.shutdown())
    signal.signal(signal.SIGHUP, lambda *a: dash.hangup())   # the window was closed
    try:
        dash.run()
    except Exception:
        import traceback
        traceback.print_exc()
        crash = dash.logdir / "dashboard_crash.log"
        crash.write_text(traceback.format_exc())
        dash.shutdown()
        print(f"\nThe dashboard crashed: {crash.relative_to(REPO)} (see the last lines)")
        return 1
    return 0


if __name__ == "__main__":
    sys.exit(main())
