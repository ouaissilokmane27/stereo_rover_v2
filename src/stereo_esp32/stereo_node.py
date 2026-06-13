#!/usr/bin/env python3
"""
Stereo Vision Node - ESP32-CAM (SNAPSHOT MODE) — VERSION CORRIGÉE
=================================================================
Corrections apportées vs version originale :
  1. CameraInfo publié correctement avec timestamp synchronisé
  2. PointCloud2 généré via cv2.reprojectImageTo3D + Q matrix
  3. Depth image publiée en float32 mètres (utilisable par RTAB-Map)
  4. Chargement calibration depuis stereo_params.json si disponible
  5. WLS filter pour meilleure qualité disparity (optionnel, besoin opencv-contrib)
  6. Baseline corrigée à 0.0791m (79.1mm)
  7. Tous les messages ont header.stamp et header.frame_id
"""

import rclpy
from rclpy.node import Node
from rclpy.qos import QoSProfile, ReliabilityPolicy, HistoryPolicy

import cv2
import numpy as np
import requests
import threading
import time
import json
import os
from cv_bridge import CvBridge

from sensor_msgs.msg import Image, CameraInfo, PointCloud2, PointField
from std_msgs.msg import Header
import sensor_msgs_py.point_cloud2 as pc2

# WLS filter optionnel (opencv-contrib-python)
try:
    import cv2.ximgproc as ximgproc
    HAS_WLS = True
except ImportError:
    HAS_WLS = False


class StereoESP32Node(Node):
    def __init__(self):
        super().__init__('stereo_esp32_node')

        # ── PARAMETERS ─────────────────────────────────────────────────────
        self.declare_parameter('left_url',        'http://10.36.190.240/capture')
        self.declare_parameter('right_url',       'http://10.36.190.55/capture')
        self.declare_parameter('frame_id',        'stereo_camera')
        self.declare_parameter('baseline',        0.0791)   # 79.1 mm (CORRIGÉ)
        self.declare_parameter('fps',             10)
        self.declare_parameter('num_disparities', 64)
        self.declare_parameter('block_size',      9)
        self.declare_parameter('min_depth',       0.1)
        self.declare_parameter('max_depth',       5.0)
        self.declare_parameter('calib_file',      '')       # chemin vers stereo_params.json
        self.declare_parameter('use_wls',         True)

        self.left_url   = self.get_parameter('left_url').value
        self.right_url  = self.get_parameter('right_url').value
        self.frame_id   = self.get_parameter('frame_id').value
        self.baseline   = self.get_parameter('baseline').value
        self.fps        = self.get_parameter('fps').value
        self.num_disp   = self.get_parameter('num_disparities').value
        self.block_size = self.get_parameter('block_size').value
        self.min_depth  = self.get_parameter('min_depth').value
        self.max_depth  = self.get_parameter('max_depth').value
        self.calib_file = self.get_parameter('calib_file').value
        self.use_wls    = self.get_parameter('use_wls').value and HAS_WLS

        # ── QoS ────────────────────────────────────────────────────────────
        qos = QoSProfile(
            reliability=ReliabilityPolicy.BEST_EFFORT,
            history=HistoryPolicy.KEEP_LAST,
            depth=5
        )

        # ── Publishers ──────────────────────────────────────────────────────
        self.pub_left       = self.create_publisher(Image,       '/stereo/left/image_raw',    qos)
        self.pub_right      = self.create_publisher(Image,       '/stereo/right/image_raw',   qos)
        self.pub_disp       = self.create_publisher(Image,       '/stereo/disparity',         qos)
        self.pub_depth      = self.create_publisher(Image,       '/stereo/depth',             qos)  # float32 metres
        self.pub_depth_vis  = self.create_publisher(Image,       '/stereo/depth_colorized',   qos)  # BGR pour RViz
        self.pub_cloud      = self.create_publisher(PointCloud2, '/stereo/points',            qos)
        self.pub_cam_l      = self.create_publisher(CameraInfo,  '/stereo/left/camera_info',  qos)
        self.pub_cam_r      = self.create_publisher(CameraInfo,  '/stereo/right/camera_info', qos)

        self.bridge = CvBridge()

        # ── Calibration ─────────────────────────────────────────────────────
        self.image_size = (320, 240)
        self._load_calibration()

        # ── Stereo matcher ──────────────────────────────────────────────────
        self._create_matcher()

        # ── Buffers + threads ───────────────────────────────────────────────
        self.left_frame  = None
        self.right_frame = None
        self.lock        = threading.Lock()
        self.running     = True

        threading.Thread(target=self._capture, args=(self.left_url,  'left'),  daemon=True).start()
        threading.Thread(target=self._capture, args=(self.right_url, 'right'), daemon=True).start()

        self.timer = self.create_timer(1.0 / self.fps, self.process)

        self.get_logger().info(
            f'Stereo node OK | baseline={self.baseline * 1000:.1f} mm '
            f'| WLS={"ON" if self.use_wls else "OFF (pip install opencv-contrib-python)"}'
        )
        if not self.calibrated:
            self.get_logger().warn(
                'Aucun fichier de calibration trouvé — paramètres estimés OV2640. '
                'Lance stereo_calibration.py pour des résultats précis.'
            )

    # ───────────────────────────────────────────────────────────────────────
    def _load_calibration(self):
        """Charge stereo_params.json ou utilise des valeurs estimées OV2640 QVGA."""
        self.calibrated = False

        if self.calib_file and os.path.isfile(self.calib_file):
            try:
                with open(self.calib_file) as f:
                    p = json.load(f)

                w, h = p['image_size']
                self.image_size = (w, h)
                self.baseline   = p['baseline_m']

                self.Kl = np.array(p['left']['K'],  dtype=np.float64)
                self.Dl = np.array(p['left']['D'],  dtype=np.float64)
                self.Rl = np.array(p['left']['R'],  dtype=np.float64)
                self.Pl = np.array(p['left']['P'],  dtype=np.float64)
                self.Kr = np.array(p['right']['K'], dtype=np.float64)
                self.Dr = np.array(p['right']['D'], dtype=np.float64)
                self.Rr = np.array(p['right']['R'], dtype=np.float64)
                self.Pr = np.array(p['right']['P'], dtype=np.float64)
                self.Q  = np.array(p['Q'],          dtype=np.float32)

                self.calibrated = True
                self.get_logger().info(
                    f"Calibration chargée : {self.calib_file} | RMS={p.get('rms', '?'):.4f}"
                )
                return
            except Exception as e:
                self.get_logger().error(f'Erreur chargement calibration : {e}')

        # ── Valeurs estimées OV2640 QVGA (320×240) ─────────────────────────
        # FOV horizontal OV2640 ≈ 66° avec objectif 2.8 mm
        # fx = W / (2 * tan(FOV_h/2)) ≈ 260
        w, h = self.image_size
        fx   = 260.0
        fy   = 260.0
        cx   = w / 2.0
        cy   = h / 2.0
        B    = self.baseline

        self.Kl = np.array([[fx, 0, cx], [0, fy, cy], [0, 0, 1]], dtype=np.float64)
        self.Dl = np.zeros((1, 5), dtype=np.float64)
        self.Rl = np.eye(3, dtype=np.float64)
        self.Pl = np.array([[fx, 0, cx, 0], [0, fy, cy, 0], [0, 0, 1, 0]], dtype=np.float64)

        self.Kr = self.Kl.copy()
        self.Dr = self.Dl.copy()
        self.Rr = self.Rl.copy()
        # Caméra droite : Tx = -fx * B (déplacement horizontal)
        self.Pr = np.array([[fx, 0, cx, -fx * B], [0, fy, cy, 0], [0, 0, 1, 0]], dtype=np.float64)

        # Matrice Q pour reprojectImageTo3D
        self.Q = np.float32([
            [1,  0,  0,   -cx],
            [0,  1,  0,   -cy],
            [0,  0,  0,    fx],
            [0,  0, -1/B,   0]
        ])

    # ───────────────────────────────────────────────────────────────────────
    def _make_camera_info(self, K, D, R, P, stamp, frame_id):
        """Construit un message CameraInfo complet."""
        msg = CameraInfo()
        msg.header.stamp    = stamp
        msg.header.frame_id = frame_id
        msg.width  = self.image_size[0]
        msg.height = self.image_size[1]
        msg.distortion_model = 'plumb_bob'
        msg.k = K.flatten().tolist()
        msg.d = D.flatten().tolist()
        msg.r = R.flatten().tolist()
        msg.p = P.flatten().tolist()
        return msg

    # ───────────────────────────────────────────────────────────────────────
    def _create_matcher(self):
        """Crée le matcher SGBM + WLS filter optionnel."""
        num_disp = ((self.num_disp + 15) // 16) * 16  # multiple de 16
        bs       = self.block_size | 1                  # doit être impair

        self.matcher = cv2.StereoSGBM_create(
            minDisparity=0,
            numDisparities=num_disp,
            blockSize=bs,
            P1=8  * 1 * bs * bs,
            P2=32 * 1 * bs * bs,
            disp12MaxDiff=1,
            uniquenessRatio=10,
            speckleWindowSize=100,
            speckleRange=32,
            preFilterCap=63,
            mode=cv2.STEREO_SGBM_MODE_SGBM_3WAY
        )

        if self.use_wls:
            self.right_matcher = ximgproc.createRightMatcher(self.matcher)
            self.wls_filter    = ximgproc.createDisparityWLSFilter(self.matcher)
            self.wls_filter.setLambda(8000)
            self.wls_filter.setSigmaColor(1.5)
        else:
            self.right_matcher = None
            self.wls_filter    = None

    # ───────────────────────────────────────────────────────────────────────
    def _capture(self, url, side):
        """Thread de capture : snapshot HTTP → frame buffer."""
        while self.running:
            try:
                r     = requests.get(url, timeout=2)
                arr   = np.frombuffer(r.content, np.uint8)
                frame = cv2.imdecode(arr, cv2.IMREAD_COLOR)
                if frame is not None:
                    frame = cv2.resize(frame, self.image_size)
                    with self.lock:
                        if side == 'left':
                            self.left_frame = frame
                        else:
                            self.right_frame = frame
            except Exception as e:
                self.get_logger().warn(
                    f'{side} capture error: {e}', throttle_duration_sec=5.0
                )
            time.sleep(0.05)

    # ───────────────────────────────────────────────────────────────────────
    def process(self):
        """Callback timer principal — traitement stéréo complet."""
        with self.lock:
            if self.left_frame is None or self.right_frame is None:
                return
            left  = self.left_frame.copy()
            right = self.right_frame.copy()

        stamp = self.get_clock().now().to_msg()
        lf_id = f'{self.frame_id}/left'
        rf_id = f'{self.frame_id}/right'

        # ── 1. Images brutes ─────────────────────────────────────────────
        left_msg        = self.bridge.cv2_to_imgmsg(left,  'bgr8')
        left_msg.header.stamp    = stamp
        left_msg.header.frame_id = lf_id
        self.pub_left.publish(left_msg)

        right_msg       = self.bridge.cv2_to_imgmsg(right, 'bgr8')
        right_msg.header.stamp    = stamp
        right_msg.header.frame_id = rf_id
        self.pub_right.publish(right_msg)

        # ── 2. CameraInfo (FIX : n'était jamais publié avant) ────────────
        self.pub_cam_l.publish(
            self._make_camera_info(self.Kl, self.Dl, self.Rl, self.Pl, stamp, lf_id)
        )
        self.pub_cam_r.publish(
            self._make_camera_info(self.Kr, self.Dr, self.Rr, self.Pr, stamp, rf_id)
        )

        # ── 3. Disparity ─────────────────────────────────────────────────
        gL = cv2.cvtColor(left,  cv2.COLOR_BGR2GRAY)
        gR = cv2.cvtColor(right, cv2.COLOR_BGR2GRAY)

        disp_raw = self.matcher.compute(gL, gR)

        if self.use_wls and self.wls_filter is not None:
            disp_r   = self.right_matcher.compute(gR, gL)
            disp_raw = self.wls_filter.filter(disp_raw, gL, disparity_map_right=disp_r)

        disp = disp_raw.astype(np.float32) / 16.0

        # Visualisation colorée de la disparity
        disp_norm  = cv2.normalize(np.clip(disp, 0, None), None, 0, 255,
                                   cv2.NORM_MINMAX).astype(np.uint8)
        disp_color = cv2.applyColorMap(disp_norm, cv2.COLORMAP_JET)
        disp_msg   = self.bridge.cv2_to_imgmsg(disp_color, 'bgr8')
        disp_msg.header.stamp    = stamp
        disp_msg.header.frame_id = self.frame_id
        self.pub_disp.publish(disp_msg)

        # ── 4. Depth map float32 mètres (FIX : était BGR colorisé) ───────
        fx    = float(self.Kl[0, 0])
        depth = np.where(disp > 1.0,
                         (fx * self.baseline) / disp,
                         0.0).astype(np.float32)
        depth[(depth < self.min_depth) | (depth > self.max_depth)] = 0.0

        # Float32 — nécessaire pour RTAB-Map et obstacle avoidance
        depth_msg = self.bridge.cv2_to_imgmsg(depth, '32FC1')
        depth_msg.header.stamp    = stamp
        depth_msg.header.frame_id = self.frame_id
        self.pub_depth.publish(depth_msg)

        # Version colorisée pour RViz image panel
        depth_vis   = cv2.normalize(depth, None, 0, 255, cv2.NORM_MINMAX).astype(np.uint8)
        depth_color = cv2.applyColorMap(depth_vis, cv2.COLORMAP_TURBO)
        dv_msg      = self.bridge.cv2_to_imgmsg(depth_color, 'bgr8')
        dv_msg.header.stamp    = stamp
        dv_msg.header.frame_id = self.frame_id
        self.pub_depth_vis.publish(dv_msg)

        # ── 5. PointCloud2 (FIX : n'était jamais généré avant) ───────────
        self._publish_pointcloud(disp, left, stamp)

    # ───────────────────────────────────────────────────────────────────────
    def _publish_pointcloud(self, disp: np.ndarray, color_img: np.ndarray, stamp):
        """Génère et publie un PointCloud2 coloré depuis la disparity map."""
        try:
            points_3d = cv2.reprojectImageTo3D(disp, self.Q, handleMissingValues=False)

            # Masque des points valides
            z = points_3d[:, :, 2]
            mask = (
                (disp > 1.0) &
                np.isfinite(z) &
                (z > self.min_depth) &
                (z < self.max_depth)
            )

            pts   = points_3d[mask]   # (N, 3)
            color = color_img[mask]   # (N, 3) BGR

            if pts.shape[0] == 0:
                return

            # Encoder RGB en float32 (format standard PointCloud2 RViz)
            r = color[:, 2].astype(np.uint32)
            g = color[:, 1].astype(np.uint32)
            b = color[:, 0].astype(np.uint32)
            rgb_packed = ((r << 16) | (g << 8) | b).view(np.float32)

            cloud_data = np.column_stack([pts, rgb_packed])

            fields = [
                PointField(name='x',   offset=0,  datatype=PointField.FLOAT32, count=1),
                PointField(name='y',   offset=4,  datatype=PointField.FLOAT32, count=1),
                PointField(name='z',   offset=8,  datatype=PointField.FLOAT32, count=1),
                PointField(name='rgb', offset=12, datatype=PointField.FLOAT32, count=1),
            ]

            header           = Header()
            header.stamp     = stamp
            header.frame_id  = self.frame_id

            cloud_msg = pc2.create_cloud(header, fields, cloud_data)
            self.pub_cloud.publish(cloud_msg)

        except Exception as e:
            self.get_logger().warn(
                f'PointCloud error: {e}', throttle_duration_sec=5.0
            )

    # ───────────────────────────────────────────────────────────────────────
    def destroy_node(self):
        self.running = False
        super().destroy_node()


def main():
    rclpy.init()
    node = StereoESP32Node()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    node.destroy_node()
    rclpy.shutdown()


if __name__ == '__main__':
    main()
