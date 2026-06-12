#!/usr/bin/env python3
"""
object_tracker_node.py — Suivi objet / ligne / évitement
==========================================================
3 modes configurables par paramètre :
  - 'avoid'  : évitement d'obstacles (scan LaserScan)
  - 'object' : suivi objet coloré (vision + depth)
  - 'line'   : suivi de ligne au sol (vision)

Changement de mode en temps réel :
  ros2 param set /object_tracker mode "line"
"""

import rclpy
from rclpy.node import Node
from rclpy.qos import QoSProfile, ReliabilityPolicy, HistoryPolicy

import numpy as np
import cv2
from cv_bridge import CvBridge

from sensor_msgs.msg import Image, LaserScan
from geometry_msgs.msg import Twist


class ObjectTrackerNode(Node):
    def __init__(self):
        super().__init__('object_tracker')

        # ── Paramètres ────────────────────────────────────────────────
        self.declare_parameter('mode', 'avoid')             # avoid / object / line
        self.declare_parameter('target_distance', 0.8)      # m (suivi objet)
        self.declare_parameter('obstacle_dist', 0.6)        # m (évitement)
        self.declare_parameter('linear_speed', 0.15)        # m/s
        self.declare_parameter('angular_speed', 0.5)        # rad/s
        self.declare_parameter('color_hue', 60)             # HSV 0-179 (60=vert)
        self.declare_parameter('color_tolerance', 25)
        self.declare_parameter('enabled', True)
        self.declare_parameter('cmd_vel_topic',
            '/stereo_rover/diff_drive_controller/cmd_vel_unstamped')

        cmd_topic = self.get_parameter('cmd_vel_topic').value

        # ── État ──────────────────────────────────────────────────────
        self.bridge     = CvBridge()
        self.depth_img  = None
        self.color_img  = None

        # ── QoS ──────────────────────────────────────────────────────
        sensor_qos = QoSProfile(
            reliability=ReliabilityPolicy.BEST_EFFORT,
            history=HistoryPolicy.KEEP_LAST, depth=5)

        # ── Publishers ────────────────────────────────────────────────
        self.pub_cmd = self.create_publisher(Twist, cmd_topic, 10)

        # ── Subscribers ───────────────────────────────────────────────
        self.sub_scan = self.create_subscription(
            LaserScan, '/stereo_rover/scan', self._scan_cb, sensor_qos)
        self.sub_color = self.create_subscription(
            Image, '/stereo_rover/stereo_camera/left/image_raw',
            self._color_cb, sensor_qos)
        self.sub_depth = self.create_subscription(
            Image, '/stereo_rover/stereo_camera/depth/image_raw',
            self._depth_cb, sensor_qos)

        # ── Timer principal (10 Hz) ───────────────────────────────────
        self.create_timer(0.1, self._control_loop)

        # ── PID simple pour suivi ─────────────────────────────────────
        self.pid_kp = 1.2
        self.pid_ki = 0.01
        self.pid_kd = 0.3
        self.pid_integral = 0.0
        self.pid_prev_error = 0.0

        self.get_logger().info(f'ObjectTracker démarré — mode={self.get_parameter("mode").value}')

    # ── Callbacks souscriptions ───────────────────────────────────────

    def _scan_cb(self, msg: LaserScan):
        self._last_scan = msg

    def _color_cb(self, msg: Image):
        try:
            self.color_img = self.bridge.imgmsg_to_cv2(msg, 'bgr8')
        except Exception:
            pass

    def _depth_cb(self, msg: Image):
        try:
            if msg.encoding == '32FC1':
                self.depth_img = self.bridge.imgmsg_to_cv2(msg, '32FC1')
            elif msg.encoding == '16UC1':
                self.depth_img = self.bridge.imgmsg_to_cv2(msg, '16UC1').astype(np.float32) / 1000.0
            else:
                self.depth_img = self.bridge.imgmsg_to_cv2(msg, 'passthrough').astype(np.float32)
        except Exception:
            pass

    # ── Boucle de contrôle ────────────────────────────────────────────

    def _control_loop(self):
        if not self.get_parameter('enabled').value:
            return

        mode = self.get_parameter('mode').value
        if mode == 'avoid':
            self._mode_avoid()
        elif mode == 'object':
            self._mode_object()
        elif mode == 'line':
            self._mode_line()

    # ═════════════════════════════════════════════════════════════════
    # MODE AVOID — Évitement d'obstacles (LaserScan)
    # ═════════════════════════════════════════════════════════════════

    def _mode_avoid(self):
        if not hasattr(self, '_last_scan'):
            return

        scan = self._last_scan
        ranges = np.array(scan.ranges, dtype=np.float32)
        ranges = np.where(np.isfinite(ranges), ranges, scan.range_max)

        n = len(ranges)
        if n < 3:
            return

        third = n // 3
        left_min   = np.min(ranges[:third])
        center_min = np.min(ranges[third:2*third])
        right_min  = np.min(ranges[2*third:])

        obstacle_dist = self.get_parameter('obstacle_dist').value
        lin_speed     = self.get_parameter('linear_speed').value
        ang_speed     = self.get_parameter('angular_speed').value

        twist = Twist()

        if center_min < obstacle_dist:
            # Obstacle au centre → tourner vers la zone la plus libre
            twist.linear.x  = 0.0
            twist.angular.z = ang_speed if left_min > right_min else -ang_speed
        elif left_min < obstacle_dist * 0.8:
            twist.linear.x  = lin_speed * 0.5
            twist.angular.z = -ang_speed * 0.6
        elif right_min < obstacle_dist * 0.8:
            twist.linear.x  = lin_speed * 0.5
            twist.angular.z = ang_speed * 0.6
        else:
            twist.linear.x  = lin_speed
            twist.angular.z = 0.0

        self.pub_cmd.publish(twist)

    # ═════════════════════════════════════════════════════════════════
    # MODE OBJECT — Suivi d'objet coloré (vision + depth)
    # ═════════════════════════════════════════════════════════════════

    def _mode_object(self):
        if self.color_img is None:
            return

        hue       = self.get_parameter('color_hue').value
        tolerance = self.get_parameter('color_tolerance').value
        target_d  = self.get_parameter('target_distance').value
        lin_speed = self.get_parameter('linear_speed').value
        ang_speed = self.get_parameter('angular_speed').value

        # Convertir en HSV et créer masque
        hsv = cv2.cvtColor(self.color_img, cv2.COLOR_BGR2HSV)
        lower = np.array([max(0, hue - tolerance), 80, 80])
        upper = np.array([min(179, hue + tolerance), 255, 255])
        mask  = cv2.inRange(hsv, lower, upper)

        # Filtrer bruit
        mask = cv2.erode(mask, None, iterations=2)
        mask = cv2.dilate(mask, None, iterations=2)

        # Trouver le plus gros contour
        contours, _ = cv2.findContours(mask, cv2.RETR_EXTERNAL, cv2.CHAIN_APPROX_SIMPLE)

        twist = Twist()

        if contours:
            largest = max(contours, key=cv2.contourArea)
            area = cv2.contourArea(largest)

            if area > 500:  # Seuil minimal
                M = cv2.moments(largest)
                if M["m00"] > 0:
                    cx = int(M["m10"] / M["m00"])
                    cy = int(M["m01"] / M["m00"])
                    h, w = self.color_img.shape[:2]

                    # PID latéral
                    error = (cx - w / 2.0) / (w / 2.0)  # [-1, 1]
                    self.pid_integral += error * 0.1
                    self.pid_integral = np.clip(self.pid_integral, -1.0, 1.0)
                    derivative = (error - self.pid_prev_error) / 0.1
                    self.pid_prev_error = error

                    angular = -(self.pid_kp * error +
                                self.pid_ki * self.pid_integral +
                                self.pid_kd * derivative)
                    twist.angular.z = float(np.clip(angular, -ang_speed, ang_speed))

                    # Profondeur au centroïde
                    if self.depth_img is not None:
                        dh, dw = self.depth_img.shape[:2]
                        dx = int(cx * dw / w)
                        dy = int(cy * dh / h)
                        dx = np.clip(dx, 0, dw - 1)
                        dy = np.clip(dy, 0, dh - 1)
                        depth = float(self.depth_img[dy, dx])

                        if np.isfinite(depth) and depth > 0.1:
                            dist_error = depth - target_d
                            twist.linear.x = float(np.clip(
                                dist_error * 0.5, -lin_speed, lin_speed))
                        else:
                            twist.linear.x = 0.0
                    else:
                        twist.linear.x = lin_speed * 0.3
        else:
            # Pas d'objet détecté → tourner lentement pour chercher
            twist.angular.z = ang_speed * 0.3

        self.pub_cmd.publish(twist)

    # ═════════════════════════════════════════════════════════════════
    # MODE LINE — Suivi de ligne au sol (vision)
    # ═════════════════════════════════════════════════════════════════

    def _mode_line(self):
        if self.color_img is None:
            return

        lin_speed = self.get_parameter('linear_speed').value
        ang_speed = self.get_parameter('angular_speed').value

        h, w = self.color_img.shape[:2]

        # Prendre la moitié inférieure (sol)
        roi = self.color_img[h // 2:, :]

        # Convertir en HSV et détecter lignes blanches/jaunes
        hsv = cv2.cvtColor(roi, cv2.COLOR_BGR2HSV)

        # Masque blanc (haute luminosité, faible saturation)
        mask_white = cv2.inRange(hsv,
            np.array([0, 0, 200]),
            np.array([180, 50, 255]))

        # Masque jaune
        mask_yellow = cv2.inRange(hsv,
            np.array([20, 80, 100]),
            np.array([40, 255, 255]))

        mask = cv2.bitwise_or(mask_white, mask_yellow)
        mask = cv2.erode(mask, None, iterations=1)
        mask = cv2.dilate(mask, None, iterations=2)

        # Centroïde de la ligne
        M = cv2.moments(mask)
        twist = Twist()

        if M["m00"] > 1000:  # Seuil de détection
            cx = int(M["m10"] / M["m00"])
            error = (cx - w / 2.0) / (w / 2.0)

            self.pid_integral += error * 0.1
            self.pid_integral = np.clip(self.pid_integral, -1.0, 1.0)
            derivative = (error - self.pid_prev_error) / 0.1
            self.pid_prev_error = error

            angular = -(self.pid_kp * error +
                        self.pid_ki * self.pid_integral +
                        self.pid_kd * derivative)

            twist.linear.x  = lin_speed
            twist.angular.z = float(np.clip(angular, -ang_speed, ang_speed))
        else:
            # Ligne perdue → arrêt et rotation lente
            twist.linear.x  = 0.0
            twist.angular.z = ang_speed * 0.4

        self.pub_cmd.publish(twist)


def main(args=None):
    rclpy.init(args=args)
    node = ObjectTrackerNode()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        # Arrêter le robot
        node.pub_cmd.publish(Twist())
        node.destroy_node()
        rclpy.shutdown()


if __name__ == '__main__':
    main()
