import math
import subprocess
import threading
import time

import cv2
import numpy as np
import rclpy
from cv_bridge import CvBridge
from geometry_msgs.msg import Twist
from nav_msgs.msg import Odometry
from rclpy.node import Node
from sensor_msgs.msg import Image, LaserScan

try:
    from ultralytics import YOLO
    YOLO_AVAILABLE = True
except ImportError:
    YOLO_AVAILABLE = False


class VisionDetectTraceNode(Node):
    def __init__(self):
        super().__init__('vision_detect_trace')

        # --- Publishers & Subscribers ---
        self.cmd_pub = self.create_publisher(Twist, '/cmd_vel', 10)
        self.image_sub = self.create_subscription(Image, '/camera/image_raw', self.image_cb, 10)
        self.odom_sub = self.create_subscription(Odometry, '/odom', self.odom_cb, 10)
        self.scan_sub = self.create_subscription(LaserScan, '/scan', self.scan_cb, 10)

        self.bridge = CvBridge()
        self.latest_frame = None
        self.frame_lock = threading.Lock()

        # --- Speed & Control Parameters (tuned for Mars / rough terrain) ---
        self.forward_speed = 0.55
        self.turn_linear = 0.20
        self.turn_angular = 0.65
        self.obstacle_dist = 1.2  # meters

        # --- State ---
        self.mode = 'MANUAL'  # 'MANUAL' or 'AUTO'
        self.status_text = 'IDLE'
        self.manual_linear = 0.0
        self.manual_angular = 0.0

        # --- Odometry & Trace ---
        self.raw_x = 0.0
        self.raw_y = 0.0
        self.raw_yaw = 0.0
        self.odom_offset_x = 0.0
        self.odom_offset_y = 0.0
        self.odom_offset_yaw = 0.0
        self.trace_points = []
        self.last_trace_time = 0.0

        # --- LiDAR Sector Distances ---
        self.front_dist = 99.0
        self.left_dist = 99.0
        self.right_dist = 99.0

        # --- Optional YOLO Model ---
        self.model = None
        if YOLO_AVAILABLE:
            try:
                # Change to "yolov8n.pt" or "yolo12n.pt" if preferred
                self.model = YOLO('yolo11n.pt')
                self.get_logger().info('Loaded YOLO model: yolo11n.pt')
            except Exception as e:
                self.get_logger().warn(f'YOLO load skipped: {e}')

        # Control loop timer (10 Hz)
        self.create_timer(0.1, self.control_loop)
        self.get_logger().info('Adaptive Rover Control Center ready. Keys: [W/A/S/D] Move, [Space] Stop, [M] Manual, [A] Auto, [R] Reset Sim+HUD, [Q] Quit')

    def odom_cb(self, msg: Odometry):
        self.raw_x = msg.pose.pose.position.x
        self.raw_y = msg.pose.pose.position.y

        q = msg.pose.pose.orientation
        siny_cosp = 2.0 * (q.w * q.z + q.x * q.y)
        cosy_cosp = 1.0 - 2.0 * (q.y * q.y + q.z * q.z)
        self.raw_yaw = math.atan2(siny_cosp, cosy_cosp)

        rel_x = self.raw_x - self.odom_offset_x
        rel_y = self.raw_y - self.odom_offset_y

        now = time.time()
        if now - self.last_trace_time > 0.2:
            self.trace_points.append((rel_x, rel_y))
            if len(self.trace_points) > 500:
                self.trace_points.pop(0)
            self.last_trace_time = now

    def scan_cb(self, msg: LaserScan):
        ranges = np.array(msg.ranges, dtype=np.float32)
        ranges = np.where(np.isfinite(ranges) & (ranges > msg.range_min), ranges, msg.range_max)
        n = len(ranges)
        if n == 0:
            return

        # Front (~ -30° to +30°), Left (+30° to +90°), Right (-90° to -30°)
        front_slice = np.concatenate((ranges[: n // 12], ranges[-n // 12 :]))
        left_slice = ranges[n // 12 : n // 4]
        right_slice = ranges[-n // 4 : -n // 12]

        self.front_dist = float(np.min(front_slice)) if front_slice.size else msg.range_max
        self.left_dist = float(np.min(left_slice)) if left_slice.size else msg.range_max
        self.right_dist = float(np.min(right_slice)) if right_slice.size else msg.range_max

    def image_cb(self, msg: Image):
        try:
            frame = self.bridge.imgmsg_to_cv2(msg, desired_encoding='bgr8')
            with self.frame_lock:
                self.latest_frame = frame
        except Exception as e:
            self.get_logger().error(f'cv_bridge error: {e}')

    def reset_simulation(self):
        # 1. Stop rover immediately
        self.manual_linear = 0.0
        self.manual_angular = 0.0
        self.mode = 'MANUAL'
        self.status_text = 'RESETTING...'
        stop_msg = Twist()
        self.cmd_pub.publish(stop_msg)

        # 2. Teleport adaptive_rover back to Mars spawn (0, 0, 0.35)
        subprocess.Popen(
            [
                'gz', 'service', '-s', '/world/rover_world/set_pose',
                '--reqtype', 'gz.msgs.Pose',
                '--reptype', 'gz.msgs.Boolean',
                '--timeout', '2000',
                '--req', (
                    'name: "adaptive_rover", '
                    'position: {x: 0.0, y: 0.0, z: 0.35}, '
                    'orientation: {x: 0.0, y: 0.0, z: 0.0, w: 1.0}'
                )
            ],
            stdout=subprocess.DEVNULL,
            stderr=subprocess.DEVNULL,
        )

        # 3. Reset software odometry offset & path trace
        self.odom_offset_x = self.raw_x
        self.odom_offset_y = self.raw_y
        self.odom_offset_yaw = self.raw_yaw
        self.trace_points.clear()
        self.get_logger().info('Reset triggered: teleported rover to (0, 0, 0.35) and cleared trace.')

    def control_loop(self):
        cmd = Twist()

        if self.mode == 'MANUAL':
            cmd.linear.x = self.manual_linear
            cmd.angular.z = self.manual_angular
            if abs(cmd.linear.x) < 0.01 and abs(cmd.angular.z) < 0.01:
                self.status_text = 'MANUAL IDLE'
            else:
                self.status_text = f'MANUAL (v={cmd.linear.x:.2f}, w={cmd.angular.z:.2f})'
        else:
            if self.front_dist < self.obstacle_dist:
                cmd.linear.x = self.turn_linear
                if self.left_dist > self.right_dist:
                    cmd.angular.z = self.turn_angular
                    self.status_text = f'AVOID LEFT ({self.front_dist:.2f}m)'
                else:
                    cmd.angular.z = -self.turn_angular
                    self.status_text = f'AVOID RIGHT ({self.front_dist:.2f}m)'
            else:
                cmd.linear.x = self.forward_speed
                cmd.angular.z = 0.0
                self.status_text = 'SEEK GOAL (STRAIGHT)'

        self.cmd_pub.publish(cmd)

    def draw_hud(self, frame):
        h, w = frame.shape[:2]

        # Run YOLO detection if available
        if self.model is not None:
            results = self.model.predict(frame, conf=0.4, verbose=False)
            if results:
                frame = results[0].plot()

        # Overlay HUD background bar
        cv2.rectangle(frame, (0, 0), (w, 68), (20, 20, 20), -1)

        rel_x = self.raw_x - self.odom_offset_x
        rel_y = self.raw_y - self.odom_offset_y
        rel_yaw_deg = math.degrees(self.raw_yaw - self.odom_offset_yaw)

        mode_color = (0, 255, 0) if self.mode == 'AUTO' else (0, 200, 255)
        cv2.putText(frame, f'MODE: {self.mode} | {self.status_text}', (12, 26),
                    cv2.FONT_HERSHEY_SIMPLEX, 0.65, mode_color, 2)
        cv2.putText(frame, f'POS: x={rel_x:.2f}m y={rel_y:.2f}m yaw={rel_yaw_deg:.1f}deg | Front={self.front_dist:.2f}m',
                    (12, 54), cv2.FONT_HERSHEY_SIMPLEX, 0.55, (235, 235, 235), 1)

        # Mini path trace map (bottom-right)
        map_size = 130
        mx0, my0 = w - map_size - 10, h - map_size - 10
        cv2.rectangle(frame, (mx0, my0), (mx0 + map_size, my0 + map_size), (15, 15, 15), -1)
        cv2.rectangle(frame, (mx0, my0), (mx0 + map_size, my0 + map_size), (180, 180, 180), 1)

        cx, cy = mx0 + map_size // 2, my0 + map_size // 2
        scale = 8.0  # pixels per meter
        pts = []
        for px, py in self.trace_points:
            sx = int(np.clip(cx + px * scale, mx0 + 2, mx0 + map_size - 2))
            sy = int(np.clip(cy - py * scale, my0 + 2, my0 + map_size - 2))
            pts.append((sx, sy))
        if len(pts) >= 2:
            cv2.polylines(frame, [np.array(pts, dtype=np.int32)], False, (0, 255, 255), 2)
        if pts:
            cv2.circle(frame, pts[-1], 4, (0, 100, 255), -1)

        # Controls hint (bottom-left)
        cv2.putText(frame, '[W/A/S/D] Drive  [Space] Stop  [M] Manual  [A] Auto  [R] Reset  [Q] Quit',
                    (10, h - 12), cv2.FONT_HERSHEY_SIMPLEX, 0.45, (255, 255, 255), 1)

        return frame


def main():
    rclpy.init()
    node = VisionDetectTraceNode()

    spin_thread = threading.Thread(target=rclpy.spin, args=(node,), daemon=True)
    spin_thread.start()

    window_name = 'Adaptive Rover Control Center'
    cv2.namedWindow(window_name, cv2.WINDOW_NORMAL)

    try:
        while rclpy.ok():
            with node.frame_lock:
                frame = node.latest_frame.copy() if node.latest_frame is not None else None

            if frame is None:
                frame = np.zeros((480, 640, 3), dtype=np.uint8)
                cv2.putText(frame, 'Waiting for /camera/image_raw...', (120, 240),
                            cv2.FONT_HERSHEY_SIMPLEX, 0.8, (0, 200, 255), 2)

            hud_frame = node.draw_hud(frame)
            cv2.imshow(window_name, hud_frame)

            key = cv2.waitKey(30) & 0xFF
            if key in (ord('q'), ord('Q')):
                break
            elif key in (ord('r'), ord('R')):
                node.reset_simulation()
            elif key in (ord('m'), ord('M')):
                node.mode = 'MANUAL'
                node.manual_linear = 0.0
                node.manual_angular = 0.0
            elif key in (ord('a'), ord('A')):
                node.mode = 'AUTO'
            elif key == ord(' '):
                node.mode = 'MANUAL'
                node.manual_linear = 0.0
                node.manual_angular = 0.0
            elif key in (ord('w'), ord('W')):
                node.mode = 'MANUAL'
                node.manual_linear = node.forward_speed
                node.manual_angular = 0.0
            elif key in (ord('s'), ord('S')):
                node.mode = 'MANUAL'
                node.manual_linear = -node.forward_speed
                node.manual_angular = 0.0
            elif key in (ord('d'), ord('D')):
                node.mode = 'MANUAL'
                node.manual_linear = 0.0
                node.manual_angular = -node.turn_angular
    finally:
        node.cmd_pub.publish(Twist())
        cv2.destroyAllWindows()
        node.destroy_node()
        rclpy.shutdown()


if __name__ == '__main__':
    main()
