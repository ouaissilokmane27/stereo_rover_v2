#!/usr/bin/env python3
"""
realtime_graphs_node.py — Graphes temps réel
===============================================
Affiche 4 sous-graphes mis à jour en direct :
  1. Vitesse linéaire + angulaire (cmd vs real)
  2. Profondeur minimale (obstacle le plus proche)
  3. Trajectoire 2D du robot (X vs Y)
  4. Covariance position

Compatible simulation ET robot réel.
"""

import rclpy
from rclpy.node import Node
from rclpy.qos import QoSProfile, ReliabilityPolicy, HistoryPolicy

import numpy as np
from collections import deque
import threading

from nav_msgs.msg import Odometry
from sensor_msgs.msg import LaserScan


class RealtimeGraphsNode(Node):
    def __init__(self):
        super().__init__('realtime_graphs')

        self.buffer_size = 300  # points à garder

        # ── Buffers données ───────────────────────────────────────────
        self.t_odom        = deque(maxlen=self.buffer_size)
        self.vel_linear    = deque(maxlen=self.buffer_size)
        self.vel_angular   = deque(maxlen=self.buffer_size)
        self.pos_x         = deque(maxlen=self.buffer_size)
        self.pos_y         = deque(maxlen=self.buffer_size)
        self.cov_x         = deque(maxlen=self.buffer_size)
        self.cov_y         = deque(maxlen=self.buffer_size)

        self.t_scan        = deque(maxlen=self.buffer_size)
        self.depth_min     = deque(maxlen=self.buffer_size)

        self.t0 = self.get_clock().now().nanoseconds * 1e-9

        # ── QoS ──────────────────────────────────────────────────────
        sensor_qos = QoSProfile(
            reliability=ReliabilityPolicy.BEST_EFFORT,
            history=HistoryPolicy.KEEP_LAST, depth=5)

        # ── Subscribers ───────────────────────────────────────────────
        self.create_subscription(
            Odometry, '/stereo_rover/diff_drive_controller/odom',
            self._odom_cb, sensor_qos)
        self.create_subscription(
            LaserScan, '/stereo_rover/scan',
            self._scan_cb, sensor_qos)

        self.get_logger().info('RealtimeGraphs démarré — fermer la fenêtre pour quitter')

    def _odom_cb(self, msg: Odometry):
        t = self.get_clock().now().nanoseconds * 1e-9 - self.t0
        self.t_odom.append(t)
        self.vel_linear.append(msg.twist.twist.linear.x)
        self.vel_angular.append(msg.twist.twist.angular.z)
        self.pos_x.append(msg.pose.pose.position.x)
        self.pos_y.append(msg.pose.pose.position.y)
        # Covariance diag (xx, yy)
        self.cov_x.append(msg.pose.covariance[0])
        self.cov_y.append(msg.pose.covariance[7])

    def _scan_cb(self, msg: LaserScan):
        t = self.get_clock().now().nanoseconds * 1e-9 - self.t0
        ranges = np.array(msg.ranges, dtype=np.float32)
        valid  = ranges[np.isfinite(ranges) & (ranges > msg.range_min)]
        dmin   = float(np.min(valid)) if len(valid) > 0 else msg.range_max
        self.t_scan.append(t)
        self.depth_min.append(dmin)


def main(args=None):
    rclpy.init(args=args)
    node = RealtimeGraphsNode()

    # ROS spin dans un thread séparé
    spin_thread = threading.Thread(target=rclpy.spin, args=(node,), daemon=True)
    spin_thread.start()

    # Matplotlib dans le thread principal
    try:
        import matplotlib
        matplotlib.use('TkAgg')
        import matplotlib.pyplot as plt
        from matplotlib.animation import FuncAnimation

        fig, axes = plt.subplots(2, 2, figsize=(14, 9))
        fig.suptitle('stereo_rover — Graphes Temps Réel', fontsize=14, fontweight='bold')
        fig.patch.set_facecolor('#1e1e2e')

        for ax in axes.flat:
            ax.set_facecolor('#2d2d44')
            ax.tick_params(colors='#cdd6f4')
            ax.xaxis.label.set_color('#cdd6f4')
            ax.yaxis.label.set_color('#cdd6f4')
            ax.title.set_color('#cdd6f4')
            ax.grid(True, alpha=0.3, color='#585b70')
            for spine in ax.spines.values():
                spine.set_color('#585b70')

        # ── Graphe 1 : Vitesses ──────────────────────────────────────
        ax1 = axes[0, 0]
        ax1.set_title('Vitesses')
        ax1.set_xlabel('Temps (s)')
        ax1.set_ylabel('m/s — rad/s')
        line_vl, = ax1.plot([], [], color='#89b4fa', linewidth=1.5, label='Linéaire (m/s)')
        line_va, = ax1.plot([], [], color='#f38ba8', linewidth=1.5, label='Angulaire (rad/s)')
        ax1.legend(loc='upper left', fontsize=8, facecolor='#313244',
                   edgecolor='#585b70', labelcolor='#cdd6f4')

        # ── Graphe 2 : Profondeur minimale ───────────────────────────
        ax2 = axes[0, 1]
        ax2.set_title('Obstacle le plus proche')
        ax2.set_xlabel('Temps (s)')
        ax2.set_ylabel('Distance (m)')
        line_dm, = ax2.plot([], [], color='#f9e2af', linewidth=1.5)
        ax2.axhline(y=0.6, color='#f38ba8', linestyle='--', alpha=0.7, label='Seuil évitement')
        ax2.legend(loc='upper right', fontsize=8, facecolor='#313244',
                   edgecolor='#585b70', labelcolor='#cdd6f4')

        # ── Graphe 3 : Trajectoire 2D ────────────────────────────────
        ax3 = axes[1, 0]
        ax3.set_title('Trajectoire du robot')
        ax3.set_xlabel('X (m)')
        ax3.set_ylabel('Y (m)')
        ax3.set_aspect('equal', adjustable='datalim')
        line_traj, = ax3.plot([], [], color='#a6e3a1', linewidth=1.5)
        point_cur,  = ax3.plot([], [], 'o', color='#f38ba8', markersize=8)

        # ── Graphe 4 : Covariance ────────────────────────────────────
        ax4 = axes[1, 1]
        ax4.set_title('Covariance position')
        ax4.set_xlabel('Temps (s)')
        ax4.set_ylabel('σ²')
        line_cx, = ax4.plot([], [], color='#89b4fa', linewidth=1.5, label='σ²_x')
        line_cy, = ax4.plot([], [], color='#f9e2af', linewidth=1.5, label='σ²_y')
        ax4.legend(loc='upper left', fontsize=8, facecolor='#313244',
                   edgecolor='#585b70', labelcolor='#cdd6f4')

        def update(frame):
            # Graphe 1
            if len(node.t_odom) > 1:
                t = list(node.t_odom)
                line_vl.set_data(t, list(node.vel_linear))
                line_va.set_data(t, list(node.vel_angular))
                ax1.set_xlim(max(0, t[-1] - 60), t[-1] + 1)
                ax1.set_ylim(-2.0, 2.0)

            # Graphe 2
            if len(node.t_scan) > 1:
                ts = list(node.t_scan)
                line_dm.set_data(ts, list(node.depth_min))
                ax2.set_xlim(max(0, ts[-1] - 60), ts[-1] + 1)
                ax2.set_ylim(0, 6.0)

            # Graphe 3
            if len(node.pos_x) > 1:
                px = list(node.pos_x)
                py = list(node.pos_y)
                line_traj.set_data(px, py)
                point_cur.set_data([px[-1]], [py[-1]])
                margin = 1.0
                ax3.set_xlim(min(px) - margin, max(px) + margin)
                ax3.set_ylim(min(py) - margin, max(py) + margin)

            # Graphe 4
            if len(node.cov_x) > 1:
                t = list(node.t_odom)
                line_cx.set_data(t, list(node.cov_x))
                line_cy.set_data(t, list(node.cov_y))
                ax4.set_xlim(max(0, t[-1] - 60), t[-1] + 1)
                all_cov = list(node.cov_x) + list(node.cov_y)
                if all_cov:
                    ax4.set_ylim(0, max(max(all_cov) * 1.2, 0.001))

            return line_vl, line_va, line_dm, line_traj, point_cur, line_cx, line_cy

        ani = FuncAnimation(fig, update, interval=100, blit=False, cache_frame_data=False)
        plt.tight_layout(rect=[0, 0, 1, 0.95])
        plt.show()

    except ImportError:
        node.get_logger().error(
            'matplotlib non installé ! Installer avec : pip3 install matplotlib')
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        rclpy.shutdown()


if __name__ == '__main__':
    main()
