#!/usr/bin/env python3
"""
Obstacle Avoidance Node — Stéréovision ESP32-CAM
==================================================
Souscrit à /stereo/depth (float32 mètres)
Divise le champ de vision en 3 zones (Gauche / Centre / Droite)
Publie des commandes /cmd_vel pour éviter les obstacles

Logique :
  - Aucun obstacle → avancer
  - Obstacle à gauche → tourner à droite
  - Obstacle à droite → tourner à gauche
  - Obstacle centre → reculer puis tourner
  - Obstacle partout → arrêt

Usage :
    ros2 run stereo_esp32 obstacle_avoidance
    ou via robot_full.launch.py
"""

import rclpy
from rclpy.node import Node
from rclpy.qos import QoSProfile, ReliabilityPolicy, HistoryPolicy

import numpy as np
from cv_bridge import CvBridge

from sensor_msgs.msg import Image
from geometry_msgs.msg import Twist
from std_msgs.msg import Bool


class ObstacleAvoidanceNode(Node):
    def __init__(self):
        super().__init__('obstacle_avoidance_node')

        # ── Paramètres ──────────────────────────────────────────────────────
        self.declare_parameter('obstacle_dist',   0.6)    # Distance seuil obstacles (m)
        self.declare_parameter('clear_dist',      1.0)    # Distance "libre" (m)
        self.declare_parameter('linear_speed',    0.15)   # Vitesse avance (m/s)
        self.declare_parameter('angular_speed',   0.5)    # Vitesse rotation (rad/s)
        self.declare_parameter('reverse_speed',   0.1)    # Vitesse recul (m/s)
        self.declare_parameter('zone_margin',     0.15)   # Marge entre zones (fraction image)
        self.declare_parameter('depth_roi_top',   0.3)    # Début ROI vertical (fraction)
        self.declare_parameter('depth_roi_bot',   0.85)   # Fin ROI vertical (fraction)
        self.declare_parameter('enabled',         True)   # Activer/désactiver

        self.obstacle_dist  = self.get_parameter('obstacle_dist').value
        self.clear_dist     = self.get_parameter('clear_dist').value
        self.linear_speed   = self.get_parameter('linear_speed').value
        self.angular_speed  = self.get_parameter('angular_speed').value
        self.reverse_speed  = self.get_parameter('reverse_speed').value
        self.zone_margin    = self.get_parameter('zone_margin').value
        self.roi_top        = self.get_parameter('depth_roi_top').value
        self.roi_bot        = self.get_parameter('depth_roi_bot').value
        self.enabled        = self.get_parameter('enabled').value

        # ── QoS ─────────────────────────────────────────────────────────────
        qos_be = QoSProfile(
            reliability=ReliabilityPolicy.BEST_EFFORT,
            history=HistoryPolicy.KEEP_LAST,
            depth=1
        )

        # ── Subscribers ──────────────────────────────────────────────────────
        self.sub_depth = self.create_subscription(
            Image, '/stereo/depth', self.depth_callback, qos_be
        )
        self.sub_enable = self.create_subscription(
            Bool, '/obstacle_avoidance/enable', self.enable_callback, 10
        )

        # ── Publishers ───────────────────────────────────────────────────────
        self.pub_cmd   = self.create_publisher(Twist, '/cmd_vel', 10)
        self.pub_state = self.create_publisher(Bool,  '/obstacle_avoidance/active', 10)

        self.bridge = CvBridge()
        self._last_state = 'UNKNOWN'

        self.get_logger().info(
            f'Obstacle avoidance démarré | seuil={self.obstacle_dist}m | '
            f'vitesse={self.linear_speed}m/s'
        )

    # ────────────────────────────────────────────────────────────────────────
    def enable_callback(self, msg: Bool):
        self.enabled = msg.data
        self.get_logger().info(f'Obstacle avoidance {"ACTIVÉ" if self.enabled else "DÉSACTIVÉ"}')
        if not self.enabled:
            self.pub_cmd.publish(Twist())  # Stop

    # ────────────────────────────────────────────────────────────────────────
    def depth_callback(self, msg: Image):
        if not self.enabled:
            return

        try:
            depth = self.bridge.imgmsg_to_cv2(msg, desired_encoding='32FC1')
        except Exception as e:
            self.get_logger().warn(f'Depth conversion error: {e}')
            return

        h, w = depth.shape

        # ── ROI vertical (ignorer sol et plafond) ────────────────────────────
        row_top = int(h * self.roi_top)
        row_bot = int(h * self.roi_bot)
        roi     = depth[row_top:row_bot, :]

        # ── 3 zones horizontales : gauche / centre / droite ─────────────────
        margin = int(w * self.zone_margin)
        third  = w // 3

        zone_left   = roi[:, :third - margin]
        zone_center = roi[:, third:2 * third]
        zone_right  = roi[:, 2 * third + margin:]

        # Distance minimale valide dans chaque zone
        def min_valid(z):
            valid = z[(z > 0.05) & np.isfinite(z)]
            return float(valid.min()) if len(valid) > 0 else float('inf')

        dist_left   = min_valid(zone_left)
        dist_center = min_valid(zone_center)
        dist_right  = min_valid(zone_right)

        # ── Logique de décision ──────────────────────────────────────────────
        blocked_left   = dist_left   < self.obstacle_dist
        blocked_center = dist_center < self.obstacle_dist
        blocked_right  = dist_right  < self.obstacle_dist

        cmd = Twist()

        if not blocked_left and not blocked_center and not blocked_right:
            # Voie libre → avancer
            cmd.linear.x  = self.linear_speed
            state = 'FORWARD'

        elif blocked_left and blocked_center and blocked_right:
            # Bloqué partout → reculer
            cmd.linear.x   = -self.reverse_speed
            cmd.angular.z  =  self.angular_speed  # tourne en reculant
            state = 'REVERSE+TURN'

        elif blocked_center and not blocked_left and not blocked_right:
            # Centre bloqué → tourner (vers le côté le plus libre)
            if dist_left >= dist_right:
                cmd.angular.z = self.angular_speed   # Tourner gauche
                state = 'TURN_LEFT'
            else:
                cmd.angular.z = -self.angular_speed  # Tourner droite
                state = 'TURN_RIGHT'

        elif blocked_left and not blocked_right:
            # Gauche bloquée → tourner à droite
            cmd.linear.x  = self.linear_speed * 0.3
            cmd.angular.z = -self.angular_speed
            state = 'AVOID_LEFT→TURN_RIGHT'

        elif blocked_right and not blocked_left:
            # Droite bloquée → tourner à gauche
            cmd.linear.x  = self.linear_speed * 0.3
            cmd.angular.z = self.angular_speed
            state = 'AVOID_RIGHT→TURN_LEFT'

        elif blocked_left and blocked_center:
            # Gauche + centre → tourner fort à droite
            cmd.angular.z = -self.angular_speed
            state = 'TURN_RIGHT_HARD'

        elif blocked_right and blocked_center:
            # Droite + centre → tourner fort à gauche
            cmd.angular.z = self.angular_speed
            state = 'TURN_LEFT_HARD'

        else:
            # Cas par défaut : avancer lentement
            cmd.linear.x = self.linear_speed * 0.5
            state = 'SLOW_FORWARD'

        self.pub_cmd.publish(cmd)

        # Log uniquement si l'état change
        if state != self._last_state:
            self.get_logger().info(
                f'[{state}] L={dist_left:.2f}m C={dist_center:.2f}m R={dist_right:.2f}m'
            )
            self._last_state = state


def main():
    rclpy.init()
    node = ObstacleAvoidanceNode()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    # Stop le robot avant de quitter
    node.pub_cmd.publish(Twist())
    node.destroy_node()
    rclpy.shutdown()


if __name__ == '__main__':
    main()
