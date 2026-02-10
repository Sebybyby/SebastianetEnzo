#!/usr/bin/env python3
import sys
import termios
import tty

import rclpy
from rclpy.node import Node
from std_msgs.msg import Bool


class WaitForSpace(Node):
    def __init__(self):
        super().__init__("wait_for_space")
        self.topic = self.declare_parameter("start_topic", "/mission/start").value
        self.pub = self.create_publisher(Bool, self.topic, 10)

    def _getch(self):
        fd = sys.stdin.fileno()
        old = termios.tcgetattr(fd)
        try:
            tty.setraw(fd)
            ch = sys.stdin.read(1)
        finally:
            termios.tcsetattr(fd, termios.TCSADRAIN, old)
        return ch

    def run(self):
        self.get_logger().info("Press SPACE to start the mission")
        while rclpy.ok():
            ch = self._getch()
            if ch == " ":
                msg = Bool()
                msg.data = True
                self.pub.publish(msg)
                self.get_logger().info("Mission start published")
                break


def main():
    rclpy.init()
    node = WaitForSpace()
    try:
        node.run()
    finally:
        node.destroy_node()
        rclpy.shutdown()


if __name__ == "__main__":
    main()
