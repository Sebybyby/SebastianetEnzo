#!/usr/bin/env python3
import math
import random

import rclpy
from rclpy.node import Node
from rclpy.qos import QoSProfile, ReliabilityPolicy, DurabilityPolicy

from geometry_msgs.msg import Pose, PoseArray
from gazebo_msgs.srv import SpawnEntity


class BoxSpawner(Node):
    def __init__(self):
        super().__init__("box_spawner")

        # Params
        self.count = int(self.declare_parameter("count", 4).value)
        self.x_min = float(self.declare_parameter("x_min", -6.0).value)
        self.x_max = float(self.declare_parameter("x_max", 6.0).value)
        self.y_min = float(self.declare_parameter("y_min", -6.0).value)
        self.y_max = float(self.declare_parameter("y_max", 6.0).value)
        self.min_separation = float(
            self.declare_parameter("min_separation", 2.0).value
        )
        self.use_fixed = bool(self.declare_parameter("use_fixed", True).value)
        self.fixed_positions = list(
            self.declare_parameter(
                "fixed_positions",
                [-2.5, 2.5, 2.5, 2.5, 2.5, -2.5, -2.5, -2.5],
            ).value
        )
        self.size_x = float(self.declare_parameter("size_x", 1.0).value)
        self.size_y = float(self.declare_parameter("size_y", 1.0).value)
        self.size_z = float(self.declare_parameter("size_z", 0.4).value)
        self.z_base = float(self.declare_parameter("z_base", 0.0).value)
        self.seed = int(self.declare_parameter("seed", -1).value)
        self.topic = self.declare_parameter(
            "boxes_topic", "/boxes/poses"
        ).value

        # Random
        self.rng = random.Random()
        if self.seed >= 0:
            self.rng.seed(self.seed)

        # Publisher (latched)
        qos = QoSProfile(
            depth=1,
            reliability=ReliabilityPolicy.RELIABLE,
            durability=DurabilityPolicy.TRANSIENT_LOCAL,
        )
        self.boxes_pub = self.create_publisher(PoseArray, self.topic, qos)

        # Gazebo spawn service
        self.cli = self.create_client(SpawnEntity, "/spawn_entity")

        self.get_logger().info("BoxSpawner ready")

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

    def _digit_segments(self, digit):
        # 7-seg style on top face (a,b,c,d,e,f,g)
        # Coordinates are centered on the box top
        seg_len = min(self.size_x, self.size_y) * 0.6
        seg_thick = seg_len * 0.15
        seg_height = 0.04
        z = self.size_z / 2.0 + 0.03

        # segment centers
        a = (0.0, seg_len / 2.0, z)
        b = (seg_len / 2.0, seg_len / 4.0, z)
        c = (seg_len / 2.0, -seg_len / 4.0, z)
        d = (0.0, -seg_len / 2.0, z)
        e = (-seg_len / 2.0, -seg_len / 4.0, z)
        f = (-seg_len / 2.0, seg_len / 4.0, z)
        g = (0.0, 0.0, z)

        segs = {
            "a": (a, (seg_len, seg_thick, seg_height)),
            "b": (b, (seg_thick, seg_len / 2.0, seg_height)),
            "c": (c, (seg_thick, seg_len / 2.0, seg_height)),
            "d": (d, (seg_len, seg_thick, seg_height)),
            "e": (e, (seg_thick, seg_len / 2.0, seg_height)),
            "f": (f, (seg_thick, seg_len / 2.0, seg_height)),
            "g": (g, (seg_len, seg_thick, seg_height)),
        }

        digit_map = {
            "1": ["b", "c"],
            "2": ["a", "b", "g", "e", "d"],
            "3": ["a", "b", "g", "c", "d"],
            "4": ["f", "g", "b", "c"],
        }
        return [segs[s] for s in digit_map.get(str(digit), [])]

    def _sdf_for_box(self, name, label):
        seg_visuals = ""
        for idx, (pos, size) in enumerate(self._digit_segments(label), start=1):
            px, py, pz = pos
            sx, sy, sz = size
            seg_visuals += f"""
      <visual name='seg_{idx}'>
        <pose>{px:.3f} {py:.3f} {pz:.3f} 0 0 0</pose>
        <geometry>
          <box>
            <size>{sx:.3f} {sy:.3f} {sz:.3f}</size>
          </box>
        </geometry>
        <material>
          <ambient>0.05 0.05 0.05 1</ambient>
          <diffuse>0.05 0.05 0.05 1</diffuse>
        </material>
      </visual>"""
        return f"""
<sdf version='1.6'>
  <model name='{name}'>
    <static>true</static>
    <link name='link'>
      <collision name='collision'>
        <geometry>
          <box>
            <size>{self.size_x:.3f} {self.size_y:.3f} {self.size_z:.3f}</size>
          </box>
        </geometry>
      </collision>
      <visual name='visual'>
        <geometry>
          <box>
            <size>{self.size_x:.3f} {self.size_y:.3f} {self.size_z:.3f}</size>
          </box>
        </geometry>
        <material>
          <ambient>0.95 0.95 0.95 1</ambient>
          <diffuse>0.95 0.95 0.95 1</diffuse>
          <specular>0.2 0.2 0.2 1</specular>
        </material>
      </visual>
{seg_visuals}
    </link>
  </model>
</sdf>
""".strip()

    def _spawn_one(self, name, pose, label):
        req = SpawnEntity.Request()
        req.name = name
        req.xml = self._sdf_for_box(name, label)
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
                f"Only generated {len(positions)}/{self.count} boxes"
            )

        z_center = self.z_base + self.size_z / 2.0
        pose_array = PoseArray()
        pose_array.header.frame_id = "world"

        futures = []
        for i, (x, y) in enumerate(positions, start=1):
            pose = self._make_pose(x, y, z_center)
            pose_array.poses.append(pose)
            name = f"box_{i}"
            futures.append(self._spawn_one(name, pose, label=str(i)))
            self.get_logger().info(f"Box {i}: x={x:.2f} y={y:.2f}")

        for f in futures:
            rclpy.spin_until_future_complete(self, f)

        self.boxes_pub.publish(pose_array)
        self.get_logger().info(
            f"Spawned {len(positions)} boxes and published positions"
        )


def main():
    rclpy.init()
    node = BoxSpawner()
    try:
        node.run()
    finally:
        node.destroy_node()
        rclpy.shutdown()


if __name__ == "__main__":
    main()
