#!/usr/bin/env python3
import math
import random

import rclpy
from rclpy.node import Node
from rclpy.qos import QoSProfile, ReliabilityPolicy, DurabilityPolicy

from geometry_msgs.msg import Pose, PoseArray
from gazebo_msgs.srv import SpawnEntity


class PylonSpawner(Node):
    def __init__(self):
        super().__init__("pylon_spawner")

        self.count = int(self.declare_parameter("count", 3).value)
        self.use_fixed = bool(self.declare_parameter("use_fixed", True).value)
        self.fixed_positions = list(
            self.declare_parameter(
                "fixed_positions",
                [0.0, 2.0, 2.5, 0.0, 0.0, -2.5],
            ).value
        )
        self.x_min = float(self.declare_parameter("x_min", -6.0).value)
        self.x_max = float(self.declare_parameter("x_max", 6.0).value)
        self.y_min = float(self.declare_parameter("y_min", -6.0).value)
        self.y_max = float(self.declare_parameter("y_max", 6.0).value)
        self.min_separation = float(
            self.declare_parameter("min_separation", 2.0).value
        )
        self.height = float(self.declare_parameter("height", 3.0).value)
        self.radius = float(self.declare_parameter("radius", 0.2).value)
        self.z_base = float(self.declare_parameter("z_base", 0.0).value)
        self.seed = int(self.declare_parameter("seed", -1).value)
        self.topic = self.declare_parameter(
            "pylons_topic", "/pylons/poses"
        ).value

        self.rng = random.Random()
        if self.seed >= 0:
            self.rng.seed(self.seed)

        qos = QoSProfile(
            depth=1,
            reliability=ReliabilityPolicy.RELIABLE,
            durability=DurabilityPolicy.TRANSIENT_LOCAL,
        )
        self.pylons_pub = self.create_publisher(PoseArray, self.topic, qos)
        self.cli = self.create_client(SpawnEntity, "/spawn_entity")

        self.get_logger().info("PylonSpawner ready")

    def _make_pose(self, x, y, z):
        p = Pose()
        p.position.x = float(x)
        p.position.y = float(y)
        p.position.z = float(z)
        p.orientation.w = 1.0
        return p

    def _generate_positions(self):
        if self.use_fixed and len(self.fixed_positions) >= 2:
            pts = self.fixed_positions
            positions = []
            for i in range(0, len(pts) - 1, 2):
                positions.append((float(pts[i]), float(pts[i + 1])))
            return positions[: self.count]

        positions = []
        max_tries = 2000
        tries = 0
        while len(positions) < self.count and tries < max_tries:
            tries += 1
            x = self.rng.uniform(self.x_min, self.x_max)
            y = self.rng.uniform(self.y_min, self.y_max)
            ok = True
            for (ox, oy) in positions:
                if math.hypot(x - ox, y - oy) < self.min_separation:
                    ok = False
                    break
            if ok:
                positions.append((x, y))
        return positions

    def _sdf_for_pylon(self, name):
        return f"""
<sdf version='1.6'>
  <model name='{name}'>
    <static>true</static>
    <link name='link'>
      <collision name='collision'>
        <geometry>
          <cylinder>
            <radius>{self.radius:.3f}</radius>
            <length>{self.height:.3f}</length>
          </cylinder>
        </geometry>
      </collision>
      <visual name='visual'>
        <geometry>
          <cylinder>
            <radius>{self.radius:.3f}</radius>
            <length>{self.height:.3f}</length>
          </cylinder>
        </geometry>
        <material>
          <ambient>0.6 0.6 0.6 1</ambient>
          <diffuse>0.6 0.6 0.6 1</diffuse>
          <specular>0.2 0.2 0.2 1</specular>
        </material>
      </visual>
    </link>
  </model>
</sdf>
""".strip()

    def _spawn_one(self, name, pose):
        req = SpawnEntity.Request()
        req.name = name
        req.xml = self._sdf_for_pylon(name)
        req.robot_namespace = name
        req.reference_frame = "world"
        req.initial_pose = pose
        return self.cli.call_async(req)

    def run(self):
        while not self.cli.wait_for_service(timeout_sec=1.0):
            self.get_logger().info("Waiting for /spawn_entity service...")

        positions = self._generate_positions()
        if len(positions) < self.count:
            self.get_logger().warn(
                f"Only generated {len(positions)}/{self.count} pylons"
            )

        z_center = self.z_base + self.height / 2.0
        pose_array = PoseArray()
        pose_array.header.frame_id = "world"

        futures = []
        for i, (x, y) in enumerate(positions, start=1):
            pose = self._make_pose(x, y, z_center)
            pose_array.poses.append(pose)
            name = f"pylon_{i}"
            futures.append(self._spawn_one(name, pose))

        for f in futures:
            rclpy.spin_until_future_complete(self, f)

        self.pylons_pub.publish(pose_array)
        self.get_logger().info(
            f"Spawned {len(positions)} pylons and published positions"
        )


def main():
    rclpy.init()
    node = PylonSpawner()
    try:
        node.run()
    finally:
        node.destroy_node()
        rclpy.shutdown()


if __name__ == "__main__":
    main()
