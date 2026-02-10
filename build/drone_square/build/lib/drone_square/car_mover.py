#!/usr/bin/env python3
import math
import time
import random

import rclpy
from rclpy.node import Node
from rclpy.qos import QoSProfile, ReliabilityPolicy, DurabilityPolicy

from geometry_msgs.msg import Pose, PoseArray
from std_msgs.msg import Bool
from gazebo_msgs.srv import SpawnEntity, SetEntityState
from gazebo_msgs.msg import EntityState


class CarMover(Node):
    def __init__(self):
        super().__init__("car_mover")

        # Params
        self.pylons_topic = self.declare_parameter(
            "pylons_topic", "/pylons/poses"
        ).value
        self.car_name = self.declare_parameter("car_name", "car").value
        self.z_base = float(self.declare_parameter("z_base", 0.0).value)
        self.speed = float(self.declare_parameter("speed", 1.0).value)
        self.slalom_offset = float(
            self.declare_parameter("slalom_offset", 1.5).value
        )
        self.car_height = float(self.declare_parameter("car_height", 0.5).value)
        self.seed = int(self.declare_parameter("seed", -1).value)
        self.publish_topic = self.declare_parameter(
            "car_topic", "/car/pose"
        ).value
        self.done_topic = self.declare_parameter(
            "done_topic", "/car/done"
        ).value

        # Random
        self.rng = random.Random()
        if self.seed >= 0:
            self.rng.seed(self.seed)

        # Subscribers
        pylons_qos = QoSProfile(
            depth=1,
            reliability=ReliabilityPolicy.RELIABLE,
            durability=DurabilityPolicy.TRANSIENT_LOCAL,
        )
        self.pylons_sub = self.create_subscription(
            PoseArray, self.pylons_topic, self._on_pylons, pylons_qos
        )

        # Publishers
        self.car_pub = self.create_publisher(Pose, self.publish_topic, 10)
        done_qos = QoSProfile(
            depth=1,
            reliability=ReliabilityPolicy.RELIABLE,
            durability=DurabilityPolicy.TRANSIENT_LOCAL,
        )
        self.done_pub = self.create_publisher(Bool, self.done_topic, done_qos)

        # Gazebo services
        self.spawn_cli = self.create_client(SpawnEntity, "/spawn_entity")
        self.set_state_cli = self.create_client(
            SetEntityState, "/gazebo/set_entity_state"
        )

        # State
        self.pylons = []
        self.have_pylons = False
        self.waypoints = []
        self.cur_index = 0
        self.pose = Pose()
        self.active = False
        self.done = False

        self.get_logger().info("CarMover ready")

    def _on_pylons(self, msg: PoseArray):
        if not msg.poses:
            return
        self.pylons = [(p.position.x, p.position.y) for p in msg.poses]
        self.have_pylons = True

    def _sdf_for_car(self):
        size_x = 1.6
        size_y = 0.9
        size_z = self.car_height
        return f"""
<sdf version='1.6'>
  <model name='{self.car_name}'>
    <static>false</static>
    <link name='link'>
      <inertial>
        <mass>5.0</mass>
        <inertia>
          <ixx>0.5</ixx>
          <iyy>0.6</iyy>
          <izz>0.8</izz>
          <ixy>0.0</ixy>
          <ixz>0.0</ixz>
          <iyz>0.0</iyz>
        </inertia>
      </inertial>
      <collision name='collision'>
        <geometry>
          <box>
            <size>{size_x} {size_y} {size_z}</size>
          </box>
        </geometry>
      </collision>
      <visual name='visual'>
        <geometry>
          <box>
            <size>{size_x} {size_y} {size_z}</size>
          </box>
        </geometry>
        <material>
          <ambient>0.9 0.1 0.1 1</ambient>
          <diffuse>0.9 0.1 0.1 1</diffuse>
          <specular>0.3 0.3 0.3 1</specular>
        </material>
      </visual>
    </link>
  </model>
</sdf>
""".strip()

    def _wait_for_services(self):
        while not self.spawn_cli.wait_for_service(timeout_sec=1.0):
            self.get_logger().info("Waiting for /spawn_entity...")
        while not self.set_state_cli.wait_for_service(timeout_sec=1.0):
            self.get_logger().info("Waiting for /gazebo/set_entity_state...")

    def _spawn_car(self, x, y, z):
        req = SpawnEntity.Request()
        req.name = self.car_name
        req.xml = self._sdf_for_car()
        req.robot_namespace = self.car_name
        req.reference_frame = "world"
        req.initial_pose.position.x = float(x)
        req.initial_pose.position.y = float(y)
        req.initial_pose.position.z = float(z)
        return self.spawn_cli.call_async(req)

    def _set_state(self, x, y, z):
        state = EntityState()
        state.name = self.car_name
        state.pose.position.x = float(x)
        state.pose.position.y = float(y)
        state.pose.position.z = float(z)
        state.pose.orientation.w = 1.0
        req = SetEntityState.Request()
        req.state = state
        return self.set_state_cli.call_async(req)

    def _principal_axis(self):
        xs = [p[0] for p in self.pylons]
        ys = [p[1] for p in self.pylons]
        var_x = (max(xs) - min(xs)) if xs else 1.0
        var_y = (max(ys) - min(ys)) if ys else 1.0
        if var_x >= var_y:
            return (1.0, 0.0), (0.0, 1.0), True
        return (0.0, 1.0), (-1.0, 0.0), False

    def _build_slalom_waypoints(self):
        if not self.pylons:
            return []
        axis, perp, sort_by_x = self._principal_axis()
        if sort_by_x:
            pylons = sorted(self.pylons, key=lambda p: p[0])
        else:
            pylons = sorted(self.pylons, key=lambda p: p[1])

        waypoints = []
        side = 1.0
        for (px, py) in pylons:
            wx = px + perp[0] * self.slalom_offset * side
            wy = py + perp[1] * self.slalom_offset * side
            waypoints.append((wx, wy))
            side *= -1.0
        return waypoints

    def _publish_pose(self, x, y, z):
        self.pose.position.x = float(x)
        self.pose.position.y = float(y)
        self.pose.position.z = float(z)
        self.pose.orientation.w = 1.0
        self.car_pub.publish(self.pose)

    def run(self):
        self._wait_for_services()

        # Wait pylons
        end = time.time() + 5.0
        while not self.have_pylons and time.time() < end and rclpy.ok():
            rclpy.spin_once(self, timeout_sec=0.1)

        self.waypoints = self._build_slalom_waypoints()
        if not self.waypoints:
            self.get_logger().error("No pylons received, cannot build slalom")
            return

        start_x, start_y = self.waypoints[0]
        start_z = self.z_base + (self.car_height / 2.0) + 0.05

        future = self._spawn_car(start_x, start_y, start_z)
        rclpy.spin_until_future_complete(self, future)
        if future.result() is not None:
            self.get_logger().info(
                f"Spawn car: {future.result().success} {future.result().status_message}"
            )
        else:
            self.get_logger().error("Spawn car failed (no result)")

        self.pose.position.x = float(start_x)
        self.pose.position.y = float(start_y)
        self.pose.position.z = float(start_z)
        self.pose.orientation.w = 1.0

        self.active = True
        dt = 1.0 / 30.0
        self.get_logger().info(f"Slalom waypoints: {len(self.waypoints)}")

        while rclpy.ok() and self.active:
            if self.cur_index >= len(self.waypoints):
                self.done = True
                done_msg = Bool()
                done_msg.data = True
                self.done_pub.publish(done_msg)
                self.get_logger().info("Car slalom completed")
                break

            tx, ty = self.waypoints[self.cur_index]
            dx = tx - self.pose.position.x
            dy = ty - self.pose.position.y
            dist = math.hypot(dx, dy)
            if dist < 0.2:
                self.cur_index += 1
                continue

            step = min(self.speed / 30.0, dist)
            nx = self.pose.position.x + (dx / dist) * step
            ny = self.pose.position.y + (dy / dist) * step

            future = self._set_state(nx, ny, start_z)
            rclpy.spin_until_future_complete(self, future)
            self._publish_pose(nx, ny, start_z)
            time.sleep(dt)


def main():
    rclpy.init()
    node = CarMover()
    try:
        node.run()
    finally:
        node.destroy_node()
        rclpy.shutdown()


if __name__ == "__main__":
    main()
