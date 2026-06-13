#!/usr/bin/env python3
import rclpy
from rclpy.node import Node
from sensor_msgs.msg import Image, CameraInfo
from cv_bridge import CvBridge
import cv2
import threading
import time

class StereoESP32Node(Node):
    def __init__(self):
        super().__init__('stereo_esp32_node')

        self.declare_parameter('left_url', 'http://10.36.190.240:81/stream')
        self.declare_parameter('right_url', 'http://10.36.190.55:81/stream')
        self.declare_parameter('frame_id_left', 'cam_left_optical_link')
        self.declare_parameter('frame_id_right', 'cam_right_optical_link')
        self.declare_parameter('fps', 10.0)

        self.left_url = self.get_parameter('left_url').value
        self.right_url = self.get_parameter('right_url').value
        self.frame_id_left = self.get_parameter('frame_id_left').value
        self.frame_id_right = self.get_parameter('frame_id_right').value
        self.fps = self.get_parameter('fps').value

        self.bridge = CvBridge()

        # Publishers
        self.pub_img_l = self.create_publisher(Image, 'left/image_raw', 10)
        self.pub_img_r = self.create_publisher(Image, 'right/image_raw', 10)
        self.pub_info_l = self.create_publisher(CameraInfo, 'left/camera_info', 10)
        self.pub_info_r = self.create_publisher(CameraInfo, 'right/camera_info', 10)

        # Video Captures
        import urllib.request
        try:
            ip_l = self.left_url.split('/')[2].split(':')[0]
            ip_r = self.right_url.split('/')[2].split(':')[0]
            # Set resolution to SVGA (800x600) via HTTP control endpoint
            urllib.request.urlopen(f"http://{ip_l}/control?var=framesize&val=7", timeout=2)
            urllib.request.urlopen(f"http://{ip_r}/control?var=framesize&val=7", timeout=2)
            self.get_logger().info("Successfully set SVGA resolution on both cameras.")
        except Exception as e:
            self.get_logger().warn(f"Could not set camera resolution dynamically: {e}")

        self.cap_l = cv2.VideoCapture(self.left_url)
        self.cap_r = cv2.VideoCapture(self.right_url)

        self.cap_l.set(cv2.CAP_PROP_BUFFERSIZE, 1)
        self.cap_r.set(cv2.CAP_PROP_BUFFERSIZE, 1)

        if not self.cap_l.isOpened():
            self.get_logger().error(f"Cannot open left stream: {self.left_url}")
        if not self.cap_r.isOpened():
            self.get_logger().error(f"Cannot open right stream: {self.right_url}")

        self.timer = self.create_timer(1.0 / self.fps, self.timer_callback)
        self.get_logger().info("Stereo ESP32 Node Started.")

    def get_dummy_camera_info(self, frame_id, width, height):
        msg = CameraInfo()
        msg.header.frame_id = frame_id
        msg.width = width
        msg.height = height
        msg.distortion_model = "plumb_bob"
        msg.d = [0.0, 0.0, 0.0, 0.0, 0.0]
        msg.k = [float(width), 0.0, float(width/2), 0.0, float(width), float(height/2), 0.0, 0.0, 1.0]
        msg.r = [1.0, 0.0, 0.0, 0.0, 1.0, 0.0, 0.0, 0.0, 1.0]
        msg.p = [float(width), 0.0, float(width/2), 0.0, 0.0, float(width), float(height/2), 0.0, 0.0, 0.0, 1.0, 0.0]
        return msg

    def timer_callback(self):
        # Read frames synchronously as fast as possible to minimize delay
        ret_l, frame_l = self.cap_l.read()
        ret_r, frame_r = self.cap_r.read()

        if ret_l and ret_r:
            # Common timestamp to FORCE synchronization for RTAB-Map
            t = self.get_clock().now().to_msg()
            
            # Left Image
            img_msg_l = self.bridge.cv2_to_imgmsg(frame_l, encoding="bgr8")
            img_msg_l.header.stamp = t
            img_msg_l.header.frame_id = self.frame_id_left

            # Right Image
            img_msg_r = self.bridge.cv2_to_imgmsg(frame_r, encoding="bgr8")
            img_msg_r.header.stamp = t
            img_msg_r.header.frame_id = self.frame_id_right

            # Camera Info Left
            info_l = self.get_dummy_camera_info(self.frame_id_left, frame_l.shape[1], frame_l.shape[0])
            info_l.header.stamp = t

            # Camera Info Right
            info_r = self.get_dummy_camera_info(self.frame_id_right, frame_r.shape[1], frame_r.shape[0])
            info_r.header.stamp = t

            self.pub_img_l.publish(img_msg_l)
            self.pub_info_l.publish(info_l)
            self.pub_img_r.publish(img_msg_r)
            self.pub_info_r.publish(info_r)
        else:
            self.get_logger().warn("Failed to read from one or both cameras. Reconnecting...")
            self.cap_l.release()
            self.cap_r.release()
            time.sleep(1.0)
            self.cap_l = cv2.VideoCapture(self.left_url)
            self.cap_r = cv2.VideoCapture(self.right_url)

def main(args=None):
    rclpy.init(args=args)
    node = StereoESP32Node()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.cap_l.release()
        node.cap_r.release()
        node.destroy_node()
        rclpy.shutdown()

if __name__ == '__main__':
    main()
