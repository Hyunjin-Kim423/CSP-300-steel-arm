"""Laptop-webcam YOLO target selection and safe pick/place command sequencer.

This node intentionally separates perception from robot hardware.  It turns a
clicked YOLO detection into a simple Cartesian sequence and publishes standard
ROS messages, so the same webcam can stay connected to the laptop while the arm
uses its existing controller.  An arm-specific adapter subscribes to the topics
listed in config/webcam_pickplace.yaml.
"""
import json
import math
import os
import threading
import time

import cv2
import rclpy
from geometry_msgs.msg import PoseStamped
from rclpy.node import Node
from std_msgs.msg import Bool, String


class WebcamPickPlace(Node):
    def __init__(self):
        super().__init__('webcam_pickplace')
        for name, default in (
            ('camera_index', 0), ('width', 1280), ('height', 720), ('fps', 30),
            ('yolo_weights', 'yolo11n.pt'), ('confidence_threshold', 0.55),
            ('target_class', ''), ('pixel_origin', [640.0, 360.0]),
            ('metres_per_pixel', [0.0005, -0.0005]), ('base_origin_xy_m', [0.20, 0.0]),
            ('table_z_m', 0.025), ('approach_height_m', 0.08), ('lift_height_m', 0.12),
            ('drop_xy_m', [0.18, -0.16]), ('pose_topic', '/arm_pick_place/target_pose'),
            ('gripper_topic', '/arm_pick_place/gripper_close'),
            ('command_topic', '/arm_pick_place/command'), ('step_delay_s', 1.5),
            # Opening the gripper must not make the robot wait an entire pose
            # interval before it starts its first approach motion.
            ('gripper_settle_s', 0.5),
            ('dry_run', True),
        ):
            self.declare_parameter(name, default)

        self.pose_pub = self.create_publisher(PoseStamped, self.p('pose_topic'), 10)
        self.gripper_pub = self.create_publisher(Bool, self.p('gripper_topic'), 10)
        self.command_pub = self.create_publisher(String, self.p('command_topic'), 10)
        # Windows uses DirectShow; WSL/Linux exposes a USBIP-attached webcam as
        # /dev/videoN and must use V4L2.  CAP_ANY is retained for video files.
        camera = self.p('camera_index')
        if isinstance(camera, str) and not camera.isdigit():
            self.cap = cv2.VideoCapture(camera)
        else:
            backend = cv2.CAP_DSHOW if os.name == 'nt' else cv2.CAP_V4L2
            self.cap = cv2.VideoCapture(int(camera), backend)
        self.cap.set(cv2.CAP_PROP_FRAME_WIDTH, int(self.p('width')))
        self.cap.set(cv2.CAP_PROP_FRAME_HEIGHT, int(self.p('height')))
        self.cap.set(cv2.CAP_PROP_FPS, int(self.p('fps')))
        if not self.cap.isOpened():
            raise RuntimeError('Cannot open webcam. Check camera_index and Windows camera permissions.')

        try:
            from ultralytics import YOLO
        except ImportError as error:
            raise RuntimeError('Install Ultralytics in the ROS Python environment: pip install ultralytics') from error
        self.model = YOLO(self.p('yolo_weights'))
        self.detections = []
        self.drop_pixel = None
        self.selected = None
        self.running_plan = False
        self.window = 'YOLO webcam pick-place'
        cv2.namedWindow(self.window)
        cv2.setMouseCallback(self.window, self.on_mouse)
        self.create_timer(1.0 / max(1, int(self.p('fps'))), self.tick)
        self.get_logger().info('Click a detection to select it; click empty table to set the drop point; press G to execute, Q to quit.')

    def p(self, name):
        return self.get_parameter(name).value

    def on_mouse(self, event, x, y, _flags, _param):
        if event != cv2.EVENT_LBUTTONDOWN or self.running_plan:
            return
        for det in self.detections:
            x1, y1, x2, y2 = det['box']
            if x1 <= x <= x2 and y1 <= y <= y2:
                self.selected = det
                self.get_logger().info(f"Selected {det['label']} at pixel ({det['cx']:.0f}, {det['cy']:.0f})")
                return
        self.drop_pixel = (x, y)
        self.get_logger().info(f'Drop point set at pixel ({x}, {y})')

    def detect(self, frame):
        result = self.model(frame, verbose=False, conf=float(self.p('confidence_threshold')))[0]
        wanted = str(self.p('target_class')).strip().lower()
        detections = []
        for box in result.boxes:
            cls = int(box.cls[0])
            label = result.names[cls]
            if wanted and label.lower() != wanted:
                continue
            x1, y1, x2, y2 = map(int, box.xyxy[0].tolist())
            detections.append({'box': (x1, y1, x2, y2), 'cx': (x1 + x2) / 2,
                               'cy': (y1 + y2) / 2, 'label': label,
                               'confidence': float(box.conf[0])})
        return detections

    def draw(self, frame):
        for det in self.detections:
            colour = (0, 255, 0) if det is self.selected else (255, 180, 0)
            x1, y1, x2, y2 = det['box']
            cv2.rectangle(frame, (x1, y1), (x2, y2), colour, 2)
            cv2.putText(frame, f"{det['label']} {det['confidence']:.2f}", (x1, max(18, y1 - 6)),
                        cv2.FONT_HERSHEY_SIMPLEX, 0.55, colour, 2)
        if self.drop_pixel:
            cv2.drawMarker(frame, self.drop_pixel, (0, 0, 255), cv2.MARKER_TILTED_CROSS, 24, 2)
        status = 'RUNNING' if self.running_plan else ('READY: press G' if self.selected else 'select object')
        cv2.putText(frame, status, (12, 30), cv2.FONT_HERSHEY_SIMPLEX, 0.8, (0, 0, 255), 2)

    def tick(self):
        ok, frame = self.cap.read()
        if not ok:
            self.get_logger().error('Webcam frame read failed')
            return
        self.detections = self.detect(frame)
        # Preserve selection only while the same object is still spatially nearby.
        if self.selected:
            near = [d for d in self.detections if d['label'] == self.selected['label'] and
                    math.hypot(d['cx'] - self.selected['cx'], d['cy'] - self.selected['cy']) < 80]
            self.selected = near[0] if near else None
        self.draw(frame)
        cv2.imshow(self.window, frame)
        key = cv2.waitKey(1) & 0xFF
        if key in (ord('g'), ord('G')):
            self.start_plan()
        elif key in (ord('q'), 27):
            rclpy.shutdown()

    def pixel_to_base(self, pixel):
        origin = self.p('pixel_origin')
        scale = self.p('metres_per_pixel')
        base = self.p('base_origin_xy_m')
        return (base[0] + (pixel[0] - origin[0]) * scale[0],
                base[1] + (pixel[1] - origin[1]) * scale[1])

    def publish_pose(self, xy, z, phase):
        msg = PoseStamped()
        msg.header.stamp = self.get_clock().now().to_msg()
        msg.header.frame_id = 'base_link'
        msg.pose.position.x, msg.pose.position.y, msg.pose.position.z = float(xy[0]), float(xy[1]), float(z)
        # Tool points down. The adapter may replace this with its own safe orientation.
        msg.pose.orientation.w = 1.0
        self.pose_pub.publish(msg)
        self.command_pub.publish(String(data=json.dumps({'phase': phase, 'type': 'pose', 'frame': 'base_link',
                                                          'x': xy[0], 'y': xy[1], 'z': z})))

    def publish_gripper(self, close, phase):
        self.gripper_pub.publish(Bool(data=close))
        self.command_pub.publish(String(data=json.dumps({'phase': phase, 'type': 'gripper', 'close': close})))

    def start_plan(self):
        if self.running_plan:
            return
        if not self.selected:
            self.get_logger().warn('Select a YOLO detection first.')
            return
        pick_xy = self.pixel_to_base((self.selected['cx'], self.selected['cy']))
        drop_xy = self.pixel_to_base(self.drop_pixel) if self.drop_pixel else tuple(self.p('drop_xy_m'))
        if bool(self.p('dry_run')):
            self.get_logger().warn(f'DRY RUN: would pick {self.selected["label"]} at {pick_xy} and drop at {drop_xy}. Set dry_run:=false only after adapter tests.')
            return
        self.running_plan = True
        threading.Thread(target=self.execute_plan, args=(pick_xy, drop_xy), daemon=True).start()

    def execute_plan(self, pick_xy, drop_xy):
        table_z, approach, lift, delay, gripper_settle = (
            float(self.p(n)) for n in (
                'table_z_m', 'approach_height_m', 'lift_height_m', 'step_delay_s', 'gripper_settle_s'
            )
        )
        try:
            steps = [('open', None, False), ('above_pick', pick_xy, table_z + approach),
                     ('pick', pick_xy, table_z), ('close', None, True), ('lift_pick', pick_xy, table_z + lift),
                     ('above_drop', drop_xy, table_z + lift), ('drop', drop_xy, table_z),
                     ('open_release', None, False), ('retreat', drop_xy, table_z + approach)]
            for phase, xy, value in steps:
                if xy is None:
                    self.publish_gripper(value, phase)
                    # The initial open command is non-blocking for arm motion;
                    # a short settle is enough for a close/release command.
                    time.sleep(gripper_settle)
                else:
                    self.publish_pose(xy, value, phase)
                    time.sleep(delay)
            self.get_logger().info('Pick/place command sequence published.')
        finally:
            self.running_plan = False

    def destroy_node(self):
        if hasattr(self, 'cap'):
            self.cap.release()
        cv2.destroyAllWindows()
        super().destroy_node()


def main():
    rclpy.init()
    node = WebcamPickPlace()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()
