#!/usr/bin/env python3
import rclpy
from rclpy.node import Node

from geometry_msgs.msg import Twist
from sensor_msgs.msg import Image
from cv_bridge import CvBridge

import cv2
import numpy as np


class RedStop(Node):
    def __init__(self):
        super().__init__("red_stop")

        # Params simples à modifier
        self.image_topic = "/drone/front/image_raw"   # ou /drone/bottom/image_raw
        self.red_ratio_threshold = 0.03               # 3% de l'image en rouge => stop
        self.min_area_px = 800                        # anti-bruit: pixels rouges minimum
        self.publish_rate_hz = 10.0                   # fréquence d'envoi du stop

        self.bridge = CvBridge()

        self.cmd_pub = self.create_publisher(Twist, "/drone/cmd_vel", 10)
        self.sub = self.create_subscription(Image, self.image_topic, self.cb_image, 10)

        self.stop_active = False
        self.timer = self.create_timer(1.0 / self.publish_rate_hz, self.cb_timer)

        self.get_logger().info(f"RedStop: listening on {self.image_topic}")

    def cb_image(self, msg: Image):
        # Convert ROS Image -> OpenCV BGR
        frame = self.bridge.imgmsg_to_cv2(msg, desired_encoding="bgr8")

        # HSV
        hsv = cv2.cvtColor(frame, cv2.COLOR_BGR2HSV)

        # Rouge = deux plages en HSV (autour de 0° et 180°)
        lower1 = np.array([0, 120, 80])
        upper1 = np.array([10, 255, 255])
        lower2 = np.array([170, 120, 80])
        upper2 = np.array([180, 255, 255])

        mask1 = cv2.inRange(hsv, lower1, upper1)
        mask2 = cv2.inRange(hsv, lower2, upper2)
        mask = cv2.bitwise_or(mask1, mask2)

        # Nettoyage morpho (anti bruit)
        kernel = np.ones((5, 5), np.uint8)
        mask = cv2.morphologyEx(mask, cv2.MORPH_OPEN, kernel, iterations=1)
        mask = cv2.morphologyEx(mask, cv2.MORPH_DILATE, kernel, iterations=1)

        red_pixels = int(cv2.countNonZero(mask))
        total_pixels = mask.shape[0] * mask.shape[1]
        red_ratio = red_pixels / float(total_pixels)

        # Condition d'arrêt
        self.stop_active = (red_pixels >= self.min_area_px) and (red_ratio >= self.red_ratio_threshold)

    def cb_timer(self):
        # Si rouge détecté -> publie stop en continu
        if self.stop_active:
            self.cmd_pub.publish(Twist())
            # Log pas trop spam
            self.get_logger().warn("RED DETECTED -> STOP (cmd_vel=0)")

def main():
    rclpy.init()
    node = RedStop()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        rclpy.shutdown()

if __name__ == "__main__":
    main()
