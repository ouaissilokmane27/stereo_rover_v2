#!/usr/bin/env python3
import rclpy
from rclpy.node import Node
from sensor_msgs.msg import Image
from geometry_msgs.msg import Twist
from cv_bridge import CvBridge
import cv2
import numpy as np

class LineFollowerNode(Node):
    def __init__(self):
        super().__init__('line_follower_node')
        self.bridge = CvBridge()
        
        # S'abonner à l'image gauche (la stéréovision peut être utilisée, mais une seule caméra suffit pour suivre une ligne)
        self.image_sub = self.create_subscription(
            Image,
            '/stereo/left/image_raw',
            self.image_callback,
            10
        )
        
        # Publier les commandes de vitesse
        self.cmd_pub = self.create_publisher(
            Twist,
            '/diff_drive_controller/cmd_vel_unstamped',
            10
        )
        
        # Publier l'image de debug
        self.debug_pub = self.create_publisher(
            Image,
            '/line_follower/debug_image',
            10
        )
        
        self.get_logger().info('Line Follower Node Started.')

    def image_callback(self, msg):
        try:
            cv_image = self.bridge.imgmsg_to_cv2(msg, desired_encoding='bgr8')
        except Exception as e:
            self.get_logger().error(f"CV Bridge error: {e}")
            return

        h, w, d = cv_image.shape
        
        # Ne regarder que la moitié inférieure de l'image (le sol)
        search_top = int(h / 2)
        search_bot = h
        cropped = cv_image[search_top:search_bot, 0:w]
        
        # Convertir en HSV
        hsv = cv2.cvtColor(cropped, cv2.COLOR_BGR2HSV)
        
        # Seuillage pour la couleur jaune
        lower_yellow = np.array([20, 100, 100])
        upper_yellow = np.array([40, 255, 255])
        
        mask = cv2.inRange(hsv, lower_yellow, upper_yellow)
        
        # Trouver les contours
        contours, _ = cv2.findContours(mask, cv2.RETR_TREE, cv2.CHAIN_APPROX_SIMPLE)
        
        twist = Twist()
        twist.linear.x = 0.0
        twist.angular.z = 0.0
        
        if len(contours) > 0:
            # Prendre le plus grand contour (la ligne)
            c = max(contours, key=cv2.contourArea)
            M = cv2.moments(c)
            
            if M['m00'] > 0:
                cx = int(M['m10'] / M['m00'])
                cy = int(M['m01'] / M['m00'])
                
                # Dessiner le centre sur l'image pour le debug
                cv2.circle(cv_image, (cx, cy + search_top), 10, (0, 0, 255), -1)
                cv2.drawContours(cv_image, [c], -1, (0, 255, 0), 3, offset=(0, search_top))
                
                # Calculer l'erreur (différence entre le centre de la ligne et le centre de l'image)
                err = cx - (w / 2)
                
                # Contrôleur proportionnel simple
                Kp = 0.005
                twist.linear.x = 0.2  # Vitesse constante en avant
                twist.angular.z = -float(err) * Kp
        
        # Publier la commande
        self.cmd_pub.publish(twist)
        
        # Publier l'image de debug
        debug_msg = self.bridge.cv2_to_imgmsg(cv_image, encoding="bgr8")
        self.debug_pub.publish(debug_msg)

def main(args=None):
    rclpy.init(args=args)
    node = LineFollowerNode()
    rclpy.spin(node)
    node.destroy_node()
    rclpy.shutdown()

if __name__ == '__main__':
    main()
