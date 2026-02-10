import time
import rclpy
from rclpy.node import Node

from sensor_msgs.msg import Image
from geometry_msgs.msg import Twist
from std_msgs.msg import Bool

from cv_bridge import CvBridge
import cv2
import numpy as np


class OrangeMission(Node):
    """
    PATROL  : avance lentement + tourne (patrouille)
    TRACK   : détecte l'orange, se centre et s'approche
    CONFIRM : stop quand assez proche
    SIGNAL  : publie LED ON qq secondes puis OFF
    DONE    : stop
    """

    def __init__(self):
        super().__init__("orange_mission")

        # Topics (tes topics confirmés)
        self.declare_parameter("image_topic", "/drone/front/image_raw")
        self.declare_parameter("cmd_vel_topic", "/drone/cmd_vel")
        self.declare_parameter("led_topic", "/detection_led")

        # HSV orange (tolérant)
        self.declare_parameter("h_min", 0)
        self.declare_parameter("h_max", 35)
        self.declare_parameter("s_min", 40)
        self.declare_parameter("s_max", 255)
        self.declare_parameter("v_min", 40)
        self.declare_parameter("v_max", 255)

        # PATROL
        self.declare_parameter("patrol_lin_x", 0.10)
        self.declare_parameter("patrol_yaw", 0.25)

        # TRACK (commande)
        self.declare_parameter("kp_yaw", 0.003)
        self.declare_parameter("max_yaw", 0.8)
        self.declare_parameter("forward_speed", 0.25)
        self.declare_parameter("center_tol_ratio", 0.08)

        # Détection / distance
        self.declare_parameter("min_area", 900)
        self.declare_parameter("target_area", 20000)

        # SIGNAL
        self.declare_parameter("signal_duration_s", 3.0)

        self.image_topic = self.get_parameter("image_topic").value
        self.cmd_vel_topic = self.get_parameter("cmd_vel_topic").value
        self.led_topic = self.get_parameter("led_topic").value

        self.bridge = CvBridge()

        self.cmd_pub = self.create_publisher(Twist, self.cmd_vel_topic, 10)
        self.led_pub = self.create_publisher(Bool, self.led_topic, 10)
        self.sub = self.create_subscription(Image, self.image_topic, self.on_image, 10)

        self.state = "PATROL"
        self.last_seen_time = 0.0
        self.signal_start = None

        self.have_target = False
        self.error_x = 0.0
        self.area = 0.0
        self.img_w = 640

        self.timer = self.create_timer(0.05, self.on_tick)  # 20 Hz

        self.get_logger().info(f"Image : {self.image_topic}")
        self.get_logger().info(f"CmdVel: {self.cmd_vel_topic}")
        self.get_logger().info(f"LED   : {self.led_topic}")
        self.get_logger().info("State = PATROL")

    def on_image(self, msg: Image):
        frame = self.bridge.imgmsg_to_cv2(msg, desired_encoding="bgr8")
        _, w, _ = frame.shape
        self.img_w = w

        hsv = cv2.cvtColor(frame, cv2.COLOR_BGR2HSV)

        h_min = int(self.get_parameter("h_min").value)
        h_max = int(self.get_parameter("h_max").value)
        s_min = int(self.get_parameter("s_min").value)
        s_max = int(self.get_parameter("s_max").value)
        v_min = int(self.get_parameter("v_min").value)
        v_max = int(self.get_parameter("v_max").value)

        mask = cv2.inRange(
            hsv,
            np.array([h_min, s_min, v_min], dtype=np.uint8),
            np.array([h_max, s_max, v_max], dtype=np.uint8),
        )

        kernel = np.ones((5, 5), np.uint8)
        mask = cv2.morphologyEx(mask, cv2.MORPH_OPEN, kernel, iterations=1)
        mask = cv2.morphologyEx(mask, cv2.MORPH_CLOSE, kernel, iterations=2)

        contours, _ = cv2.findContours(mask, cv2.RETR_EXTERNAL, cv2.CHAIN_APPROX_SIMPLE)
        if not contours:
            self.have_target = False
            return

        c = max(contours, key=cv2.contourArea)
        area = float(cv2.contourArea(c))
        if area < float(self.get_parameter("min_area").value):
            self.have_target = False
            return

        M = cv2.moments(c)
        if M["m00"] == 0:
            self.have_target = False
            return

        cx = float(M["m10"] / M["m00"])
        self.error_x = cx - (w / 2.0)
        self.area = area
        self.have_target = True
        self.last_seen_time = time.time()

        if self.state == "PATROL":
            self.state = "TRACK"
            self.get_logger().info("Orange detected -> State = TRACK")

    def on_tick(self):
        now = time.time()

        # Si on perd la cible en TRACK > 1s => retour PATROL
        if self.state == "TRACK" and (not self.have_target) and (now - self.last_seen_time > 1.0):
            self.state = "PATROL"
            self.get_logger().info("Lost target -> State = PATROL")

        if self.state == "PATROL":
            self.do_patrol()
        elif self.state == "TRACK":
            self.do_track()
        elif self.state == "CONFIRM":
            self.publish_stop()
            self.state = "SIGNAL"
            self.signal_start = now
            self.led_pub.publish(Bool(data=True))
            self.get_logger().info("State = SIGNAL (LED ON)")
        elif self.state == "SIGNAL":
            self.publish_stop()
            dur = float(self.get_parameter("signal_duration_s").value)
            if self.signal_start is not None and (now - self.signal_start) >= dur:
                self.led_pub.publish(Bool(data=False))
                self.state = "DONE"
                self.get_logger().info("LED OFF -> State = DONE")
        elif self.state == "DONE":
            self.publish_stop()

    def do_patrol(self):
        t = Twist()
        t.linear.x = float(self.get_parameter("patrol_lin_x").value)
        t.angular.z = float(self.get_parameter("patrol_yaw").value)
        self.cmd_pub.publish(t)

    def do_track(self):
        if not self.have_target:
            t = Twist()
            t.angular.z = 0.35
            self.cmd_pub.publish(t)
            return

        kp = float(self.get_parameter("kp_yaw").value)
        max_yaw = float(self.get_parameter("max_yaw").value)
        fwd = float(self.get_parameter("forward_speed").value)

        yaw = -kp * self.error_x
        yaw = max(-max_yaw, min(max_yaw, yaw))

        center_tol = float(self.get_parameter("center_tol_ratio").value) * self.img_w
        centered = abs(self.error_x) < center_tol

        t = Twist()
        t.linear.x = fwd if centered else (0.35 * fwd)
        t.angular.z = yaw
        self.cmd_pub.publish(t)

        if self.area >= float(self.get_parameter("target_area").value):
            self.get_logger().info("Close enough -> State = CONFIRM")
            self.state = "CONFIRM"

    def publish_stop(self):
        self.cmd_pub.publish(Twist())


def main():
    rclpy.init()
    node = OrangeMission()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    node.publish_stop()
    node.destroy_node()
    rclpy.shutdown()


if __name__ == "__main__":
    main()

