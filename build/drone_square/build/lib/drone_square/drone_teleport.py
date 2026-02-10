#!/usr/bin/env python3
import time

import rclpy
from rclpy.node import Node
from gazebo_msgs.srv import SetEntityState
from gazebo_msgs.msg import EntityState


class DroneTeleport(Node):
    def __init__(self):
        super().__init__("drone_teleport")
        self.model_name = self.declare_parameter("model_name", "drone").value
        self.x = float(self.declare_parameter("x", 0.0).value)
        self.y = float(self.declare_parameter("y", 0.0).value)
        self.z = float(self.declare_parameter("z", 0.45).value)
        self.attempts = int(self.declare_parameter("attempts", 10).value)
        self.delay = float(self.declare_parameter("delay", 0.3).value)
        self.cli = self.create_client(SetEntityState, "/gazebo/set_entity_state")

    def run(self):
        while not self.cli.wait_for_service(timeout_sec=1.0):
            self.get_logger().info("Waiting for /gazebo/set_entity_state...")

        for i in range(self.attempts):
            state = EntityState()
            state.name = str(self.model_name)
            state.pose.position.x = float(self.x)
            state.pose.position.y = float(self.y)
            state.pose.position.z = float(self.z)
            state.pose.orientation.w = 1.0

            req = SetEntityState.Request()
            req.state = state
            future = self.cli.call_async(req)
            rclpy.spin_until_future_complete(self, future)

            ok = False
            if future.result() is not None:
                ok = bool(future.result().success)
                self.get_logger().info(
                    f"Teleport attempt {i+1}/{self.attempts}: {future.result().success} {future.result().status_message}"
                )
            if ok:
                break
            time.sleep(self.delay)


def main():
    rclpy.init()
    node = DroneTeleport()
    try:
        node.run()
    finally:
        node.destroy_node()
        rclpy.shutdown()


if __name__ == "__main__":
    main()
