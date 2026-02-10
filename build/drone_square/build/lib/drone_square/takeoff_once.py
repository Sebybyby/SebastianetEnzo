#!/usr/bin/env python3
import time

import rclpy
from rclpy.node import Node
from std_msgs.msg import Empty


class TakeoffOnce(Node):
    def __init__(self):
        super().__init__("takeoff_once")
        self.duration = float(self.declare_parameter("duration", 2.5).value)
        self.pre_land = float(self.declare_parameter("pre_land", 1.0).value)
        self.pre_reset = bool(self.declare_parameter("pre_reset", True).value)
        self.rate_hz = float(self.declare_parameter("rate_hz", 20.0).value)
        self.topic = self.declare_parameter("topic", "/drone/takeoff").value
        self.pub = self.create_publisher(Empty, self.topic, 10)
        self.land_topic = self.declare_parameter("land_topic", "/drone/land").value
        self.reset_topic = self.declare_parameter("reset_topic", "/drone/reset").value
        self.land_pub = self.create_publisher(Empty, self.land_topic, 10)
        self.reset_pub = self.create_publisher(Empty, self.reset_topic, 10)

    def run(self):
        if self.pre_reset:
            self.reset_pub.publish(Empty())
            rclpy.spin_once(self, timeout_sec=0.0)
            time.sleep(0.2)

        if self.pre_land > 0.0:
            end_land = time.time() + self.pre_land
            while time.time() < end_land and rclpy.ok():
                self.land_pub.publish(Empty())
                rclpy.spin_once(self, timeout_sec=0.0)
                time.sleep(0.05)

        end = time.time() + self.duration
        dt = 1.0 / max(1.0, self.rate_hz)
        while time.time() < end and rclpy.ok():
            self.pub.publish(Empty())
            rclpy.spin_once(self, timeout_sec=0.0)
            time.sleep(dt)


def main():
    rclpy.init()
    node = TakeoffOnce()
    try:
        node.run()
    finally:
        node.destroy_node()
        rclpy.shutdown()


if __name__ == "__main__":
    main()
