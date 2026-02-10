#!/usr/bin/env python3
import time

import rclpy
from rclpy.node import Node
from std_msgs.msg import Bool
from gazebo_msgs.srv import SpawnEntity, SetEntityState
from gazebo_msgs.msg import EntityState


class LandingIndicator(Node):
    def __init__(self):
        super().__init__("landing_indicator")
        self.topic = self.declare_parameter(
            "landing_allowed_topic", "/landing_allowed"
        ).value
        self.x = float(self.declare_parameter("x", 0.0).value)
        self.y = float(self.declare_parameter("y", 0.0).value)
        self.z = float(self.declare_parameter("z", 0.3).value)
        self.red_name = self.declare_parameter("red_name", "landing_red").value
        self.green_name = self.declare_parameter("green_name", "landing_green").value

        self.sub = self.create_subscription(Bool, self.topic, self._on_msg, 10)
        self.spawn_cli = self.create_client(SpawnEntity, "/spawn_entity")
        self.set_state_cli = self.create_client(
            SetEntityState, "/gazebo/set_entity_state"
        )

        self.spawned = False
        self.allowed = False
        self.get_logger().info("LandingIndicator ready")

    def _sdf_box(self, name, r, g, b):
        return f"""
<sdf version='1.6'>
  <model name='{name}'>
    <static>true</static>
    <link name='link'>
      <collision name='collision'>
        <geometry>
          <box>
            <size>0.3 0.3 0.1</size>
          </box>
        </geometry>
      </collision>
      <visual name='visual'>
        <geometry>
          <box>
            <size>0.3 0.3 0.1</size>
          </box>
        </geometry>
        <material>
          <ambient>{r} {g} {b} 1</ambient>
          <diffuse>{r} {g} {b} 1</diffuse>
        </material>
      </visual>
    </link>
  </model>
</sdf>
""".strip()

    def _wait_services(self):
        while not self.spawn_cli.wait_for_service(timeout_sec=1.0):
            self.get_logger().info("Waiting for /spawn_entity...")
        while not self.set_state_cli.wait_for_service(timeout_sec=1.0):
            self.get_logger().info("Waiting for /gazebo/set_entity_state...")

    def _spawn(self, name, sdf):
        req = SpawnEntity.Request()
        req.name = name
        req.xml = sdf
        req.robot_namespace = name
        req.reference_frame = "world"
        req.initial_pose.position.x = float(self.x)
        req.initial_pose.position.y = float(self.y)
        req.initial_pose.position.z = float(self.z)
        return self.spawn_cli.call_async(req)

    def _set_state(self, name, z):
        state = EntityState()
        state.name = name
        state.pose.position.x = float(self.x)
        state.pose.position.y = float(self.y)
        state.pose.position.z = float(z)
        state.pose.orientation.w = 1.0
        req = SetEntityState.Request()
        req.state = state
        return self.set_state_cli.call_async(req)

    def _ensure_spawned(self):
        if self.spawned:
            return
        self._wait_services()
        f1 = self._spawn(self.red_name, self._sdf_box(self.red_name, 0.9, 0.1, 0.1))
        f2 = self._spawn(
            self.green_name, self._sdf_box(self.green_name, 0.1, 0.9, 0.1)
        )
        rclpy.spin_until_future_complete(self, f1)
        rclpy.spin_until_future_complete(self, f2)
        self.spawned = True
        self._apply_state()

    def _apply_state(self):
        if not self.spawned:
            return
        if self.allowed:
            # green up, red down
            f1 = self._set_state(self.green_name, self.z)
            f2 = self._set_state(self.red_name, -2.0)
        else:
            # red up, green down
            f1 = self._set_state(self.red_name, self.z)
            f2 = self._set_state(self.green_name, -2.0)
        rclpy.spin_until_future_complete(self, f1)
        rclpy.spin_until_future_complete(self, f2)

    def _on_msg(self, msg: Bool):
        self.allowed = bool(msg.data)
        self._ensure_spawned()
        self._apply_state()

    def run(self):
        # keep node alive
        while rclpy.ok():
            rclpy.spin_once(self, timeout_sec=0.1)
            time.sleep(0.05)


def main():
    rclpy.init()
    node = LandingIndicator()
    try:
        node.run()
    finally:
        node.destroy_node()
        rclpy.shutdown()


if __name__ == "__main__":
    main()
