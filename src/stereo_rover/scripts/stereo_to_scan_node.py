#!/usr/bin/env python3
"""
stereo_to_scan_node.py — Depth Image → LaserScan
==================================================
Convertit une image de profondeur float32 en sensor_msgs/LaserScan
compatible avec Nav2 et slam_toolbox.

Usage (simulation Gazebo):
  Source depth: /stereo_rover/stereo_camera/depth/image_raw
  Output scan:  /stereo_rover/scan

Usage (robot réel ESP32-CAM):
  Source depth: /stereo/depth  (publié par stereo_node.py)
  Output scan:  /stereo_rover/scan
"""

import rclpy
from rclpy.node import Node
from rclpy.qos import QoSProfile, ReliabilityPolicy, HistoryPolicy, DurabilityPolicy

import numpy as np
from cv_bridge import CvBridge

from sensor_msgs.msg import Image, CameraInfo, LaserScan
from rcl_interfaces.msg import ParameterDescriptor


class StereoToScanNode(Node):
    def __init__(self):
        super().__init__('stereo_to_scan_node')

        # ── Paramètres ────────────────────────────────────────────────────────
        self.declare_parameter('image_topic',
            '/stereo_rover/stereo_camera/depth/image_raw',
            ParameterDescriptor(description='Topic image profondeur float32'))
        self.declare_parameter('scan_topic',
            '/stereo_rover/scan',
            ParameterDescriptor(description='Topic LaserScan sortie'))
        self.declare_parameter('camera_info_topic',
            '/stereo_rover/stereo_camera/depth/camera_info',
            ParameterDescriptor(description='Topic CameraInfo pour fx/fy/cx/cy'))
        self.declare_parameter('range_min', 0.15)
        self.declare_parameter('range_max', 5.0)
        self.declare_parameter('scan_height_ratio', 0.5,
            ParameterDescriptor(description='Rangée verticale normalisée [0-1]'))
        self.declare_parameter('scan_height_pixels', 10,
            ParameterDescriptor(description='Nombre de rangées moyennées'))
        self.declare_parameter('frame_id', 'stereo_camera_optical_link')
        self.declare_parameter('update_rate', 15.0)

        image_topic      = self.get_parameter('image_topic').value
        scan_topic       = self.get_parameter('scan_topic').value
        camera_info_topic = self.get_parameter('camera_info_topic').value
        self.range_min   = self.get_parameter('range_min').value
        self.range_max   = self.get_parameter('range_max').value
        self.height_ratio = self.get_parameter('scan_height_ratio').value
        self.height_px   = self.get_parameter('scan_height_pixels').value
        self.frame_id    = self.get_parameter('frame_id').value

        # ── État interne ──────────────────────────────────────────────────────
        self.bridge      = CvBridge()
        self.cam_info    = None          # Rempli dès réception camera_info
        self.fx = self.fy = self.cx = self.cy = None
        self.img_width   = 320           # Valeur par défaut
        self.img_height  = 240

        # ── QoS ──────────────────────────────────────────────────────────────
        sensor_qos = QoSProfile(
            reliability=ReliabilityPolicy.BEST_EFFORT,
            history=HistoryPolicy.KEEP_LAST,
            depth=5)
        reliable_qos = QoSProfile(
            reliability=ReliabilityPolicy.RELIABLE,
            history=HistoryPolicy.KEEP_LAST,
            depth=5)

        # ── Souscriptions ─────────────────────────────────────────────────────
        self.sub_info = self.create_subscription(
            CameraInfo, camera_info_topic,
            self._camera_info_cb, reliable_qos)

        self.sub_depth = self.create_subscription(
            Image, image_topic,
            self._depth_cb, sensor_qos)

        # ── Publication ───────────────────────────────────────────────────────
        self.pub_scan = self.create_publisher(LaserScan, scan_topic, reliable_qos)

        self.get_logger().info(
            f'stereo_to_scan_node démarré\n'
            f'  depth  → {image_topic}\n'
            f'  scan   ← {scan_topic}\n'
            f'  range  [{self.range_min:.2f} – {self.range_max:.2f}] m')

    # ── Callbacks ─────────────────────────────────────────────────────────────

    def _camera_info_cb(self, msg: CameraInfo):
        """Mémorise les paramètres intrinsèques une seule fois."""
        if self.cam_info is not None:
            return
        self.cam_info   = msg
        self.fx         = msg.k[0]      # K[0,0]
        self.fy         = msg.k[4]      # K[1,1]
        self.cx         = msg.k[2]      # K[0,2]
        self.cy         = msg.k[5]      # K[1,2]
        self.img_width  = msg.width
        self.img_height = msg.height
        self.get_logger().info(
            f'CameraInfo reçu: {self.img_width}×{self.img_height}, '
            f'fx={self.fx:.1f}, fy={self.fy:.1f}')

    def _depth_cb(self, msg: Image):
        """Convertit l'image depth en LaserScan."""
        # Attendre camera_info pour avoir fx, fy
        if self.cam_info is None:
            # Utiliser valeurs par défaut si pas de camera_info
            self.fx = 277.0   # Pour 320px avec FOV 66°
            self.fy = 277.0
            self.cx = self.img_width / 2.0
            self.cy = self.img_height / 2.0

        try:
            # Convertir image ROS → numpy float32
            if msg.encoding == '32FC1':
                depth_img = self.bridge.imgmsg_to_cv2(msg, desired_encoding='32FC1')
            elif msg.encoding == '16UC1':
                depth_img = self.bridge.imgmsg_to_cv2(msg, desired_encoding='16UC1')
                depth_img = depth_img.astype(np.float32) / 1000.0  # mm → m
            else:
                depth_img = self.bridge.imgmsg_to_cv2(msg, desired_encoding='passthrough')
                depth_img = depth_img.astype(np.float32)

            h, w = depth_img.shape[:2]
            self.img_width  = w
            self.img_height = h

            # Rangée(s) horizontale(s) centrale(s)
            row_center = int(h * self.height_ratio)
            half_strip = max(1, self.height_px // 2)
            row_start  = max(0, row_center - half_strip)
            row_end    = min(h, row_center + half_strip)

            strip = depth_img[row_start:row_end, :]   # (strip_h, w)

            # Moyenne des rangées (ignorer NaN/inf)
            strip = np.where(np.isfinite(strip), strip, np.nan)
            ranges_raw = np.nanmean(strip, axis=0)     # (w,)

            # Clip sur [range_min, range_max]
            ranges_raw = np.where(
                (ranges_raw >= self.range_min) & (ranges_raw <= self.range_max),
                ranges_raw, np.inf)

            # Angles pour chaque colonne de pixels
            # angle[i] = atan2(i - cx, fx)
            cols = np.arange(w, dtype=np.float32)
            if self.fx and self.fx > 0:
                angles = np.arctan2(cols - self.cx, self.fx)
            else:
                fov = 1.1519   # ~66°
                angles = np.linspace(-fov/2, fov/2, w)

            angle_min  = float(angles[0])
            angle_max  = float(angles[-1])
            angle_incr = float((angle_max - angle_min) / max(1, w - 1))

            # Construire LaserScan
            scan            = LaserScan()
            scan.header.stamp    = msg.header.stamp
            scan.header.frame_id = self.frame_id
            scan.angle_min       = angle_min
            scan.angle_max       = angle_max
            scan.angle_increment = angle_incr
            scan.time_increment  = 0.0
            scan.scan_time       = 1.0 / 15.0
            scan.range_min       = self.range_min
            scan.range_max       = self.range_max
            scan.ranges          = ranges_raw.tolist()
            scan.intensities     = []

            self.pub_scan.publish(scan)

        except Exception as e:
            self.get_logger().warn(f'Erreur conversion depth→scan: {e}', throttle_duration_sec=5.0)


def main(args=None):
    rclpy.init(args=args)
    node = StereoToScanNode()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        rclpy.shutdown()


if __name__ == '__main__':
    main()
