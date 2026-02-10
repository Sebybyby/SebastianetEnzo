#!/usr/bin/env python3
import time, math, sys, select, tty, termios

import rclpy
from rclpy.node import Node
from geometry_msgs.msg import Twist, Pose
from std_msgs.msg import Empty
from rclpy.qos import QoSProfile, ReliabilityPolicy, DurabilityPolicy


class SquareFlight(Node):
    def __init__(self):
        super().__init__("square_flight")

        # pubs
        self.cmd_pub = self.create_publisher(Twist, "/drone/cmd_vel", 10)
        self.takeoff_pub = self.create_publisher(Empty, "/drone/takeoff", 10)
        self.land_pub = self.create_publisher(Empty, "/drone/land", 10)
        self.reset_pub = self.create_publisher(Empty, "/drone/reset", 10)

        # sub pose
        qos = QoSProfile(depth=10, reliability=ReliabilityPolicy.RELIABLE, durability=DurabilityPolicy.VOLATILE)
        self.pose_sub = self.create_subscription(Pose, "/drone/gt_pose", self._on_pose, qos)

        # état
        self.have_pose = False
        self.x = self.y = self.z = 0.0
        self.yaw = 0.0

        # params simples
        self.dt = 1.0 / 30.0
        self.z_hover = 1.2
        self.k_xy = 0.9
        self.k_z = 0.8
        self.k_yaw = 1.0
        self.max_vxy = 2.0
        self.max_vz = 1.2
        self.max_wz = 2.4
        self.xy_tol = 0.12
        self.z_tol = 0.08

        # landing
        self.xy_tol_land = 0.07
        self.z_tol_land = 0.05
        self.z_land_offset = 0.01

        # box: z=centre (tes captures), box height=0.4 => z_top=0.4
        box_size_z = 0.4
        self.boxes = [
            (-2.5,  2.5, 0.2 + box_size_z/2),  # box1 top
            ( 2.5,  2.5, 0.2 + box_size_z/2),  # box2 top
            ( 2.5, -2.5, 0.2 + box_size_z/2),  # box3 top
            (-2.5, -2.5, 0.2 + box_size_z/2),  # box4 top
        ]

        # pylônes (entre box1-2, 2-3, 3-4)
        self.pylons = [
            (0.0, 2.0, 1.5),
            (2.5, 0.0, 1.5),
            (0.0, -2.5, 1.5),
        ]
        self.avoid_enabled = True
        self.avoid_radius = 1.6
        self.avoid_gain = 1.3
        self.detour_margin = 0.6

        self.get_logger().info("SquareFlight prêt. Appuie sur 'D' pour démarrer.")

        # clavier (raw)
        self.fd = sys.stdin.fileno()
        self.old = termios.tcgetattr(self.fd)
        tty.setcbreak(self.fd)

    def destroy_node(self):
        try:
            termios.tcsetattr(self.fd, termios.TCSADRAIN, self.old)
        except Exception:
            pass
        super().destroy_node()

    def _on_pose(self, msg: Pose):
        self.x = msg.position.x
        self.y = msg.position.y
        self.z = msg.position.z
        q = msg.orientation
        self.yaw = self._yaw_from_quat(q.x, q.y, q.z, q.w)
        self.have_pose = True

    def _yaw_from_quat(self, x, y, z, w):
        siny_cosp = 2.0 * (w*z + x*y)
        cosy_cosp = 1.0 - 2.0 * (y*y + z*z)
        return math.atan2(siny_cosp, cosy_cosp)

    def _wrap_pi(self, a):
        while a > math.pi: a -= 2*math.pi
        while a < -math.pi: a += 2*math.pi
        return a

    def _clamp(self, v, lo, hi):
        return max(lo, min(hi, v))

    def _key_pressed(self):
        return select.select([sys.stdin], [], [], 0.0)[0]

    def _stop(self, t=0.25):
        end = time.time() + t
        while time.time() < end and rclpy.ok():
            self._cmd(0, 0, 0, 0)
            rclpy.spin_once(self, timeout_sec=0.0)
            time.sleep(self.dt)

    def _cmd(self, vx, vy, vz, wz):
        msg = Twist()
        msg.linear.x = float(vx)
        msg.linear.y = float(vy)
        msg.linear.z = float(vz)
        msg.angular.z = float(wz)
        self.cmd_pub.publish(msg)

    def takeoff(self):
        self.reset_pub.publish(Empty())
        for _ in range(25):
            self.land_pub.publish(Empty())
            time.sleep(0.02)

        for _ in range(40):
            self.takeoff_pub.publish(Empty())
            time.sleep(0.02)

        self._stop(0.3)

    def land(self):
        self._stop(0.2)
        for _ in range(40):
            self.land_pub.publish(Empty())
            time.sleep(0.02)
        self._stop(0.3)

    def go_to(self, tx, ty, tz, timeout=35.0, land_mode=False):
        xy_tol = self.xy_tol_land if land_mode else self.xy_tol
        z_tol  = self.z_tol_land  if land_mode else self.z_tol

        end = time.time() + timeout
        while rclpy.ok() and time.time() < end:
            dx, dy, dz = tx - self.x, ty - self.y, tz - self.z
            if math.hypot(dx, dy) < xy_tol and abs(dz) < z_tol:
                self._stop(0.25)
                return True

            # vitesses monde + évitement pylônes
            ax = ay = 0.0
            if self.avoid_enabled:
                for (px, py, _pz) in self.pylons:
                    rx = self.x - px
                    ry = self.y - py
                    dist = math.hypot(rx, ry)
                    if dist < self.avoid_radius and dist > 1e-3:
                        strength = self.avoid_gain * (self.avoid_radius - dist) / dist
                        ax += rx * strength
                        ay += ry * strength

            vx_w, vy_w = self.k_xy*dx + ax, self.k_xy*dy + ay
            v = math.hypot(vx_w, vy_w)
            if v > 1e-6:
                s = min(v, self.max_vxy)/v
                vx_w, vy_w = vx_w*s, vy_w*s
            vz = self._clamp(self.k_z*dz, -self.max_vz, self.max_vz)

            yaw_t = math.atan2(dy, dx)
            wz = self._clamp(self.k_yaw*self._wrap_pi(yaw_t - self.yaw), -self.max_wz, self.max_wz)

            # monde -> corps
            cy, sy = math.cos(self.yaw), math.sin(self.yaw)
            vx = cy*vx_w + sy*vy_w
            vy = -sy*vx_w + cy*vy_w

            self._cmd(vx, vy, vz, wz)
            rclpy.spin_once(self, timeout_sec=0.0)
            time.sleep(self.dt)

        self.get_logger().warn(f"Timeout go_to({tx:.2f},{ty:.2f},{tz:.2f})")
        self._stop(0.3)
        return False

    def _detour_if_needed(self, tx, ty):
        # simple detour: if target line passes too close to a pylon, offset sideways
        sx, sy = self.x, self.y
        dx, dy = tx - sx, ty - sy
        seg_len2 = dx*dx + dy*dy
        if seg_len2 < 1e-6:
            return None

        best = None
        for (px, py, _pz) in self.pylons:
            # projection of pylon onto segment
            t = ((px - sx)*dx + (py - sy)*dy) / seg_len2
            t = max(0.0, min(1.0, t))
            cx = sx + t*dx
            cy = sy + t*dy
            dist = math.hypot(px - cx, py - cy)
            if dist < self.avoid_radius:
                best = (px, py, dist)
                break

        if not best:
            return None

        px, py, _ = best
        # perpendicular offset away from pylon
        nx, ny = -dy, dx
        nlen = math.hypot(nx, ny)
        if nlen < 1e-6:
            return None
        nx, ny = nx / nlen, ny / nlen
        # choose side that increases distance from pylon
        side = 1.0 if ((sx - px)*nx + (sy - py)*ny) > 0 else -1.0
        ox = px + nx * side * (self.avoid_radius + self.detour_margin)
        oy = py + ny * side * (self.avoid_radius + self.detour_margin)
        return (ox, oy)

    def run(self):
        # attendre pose
        t0 = time.time()
        while not self.have_pose and time.time() - t0 < 6.0 and rclpy.ok():
            rclpy.spin_once(self, timeout_sec=0.1)
        if not self.have_pose:
            self.get_logger().error("Pas de pose /drone/gt_pose")
            return

        # attendre D
        self.get_logger().info("Appuie sur 'D' (dans ce terminal).")
        while rclpy.ok():
            if self._key_pressed():
                ch = sys.stdin.read(1)
                if ch.lower() == "d":
                    break
            rclpy.spin_once(self, timeout_sec=0.05)

        # mission
        self.takeoff()
        self.go_to(self.x, self.y, self.z_hover, timeout=10.0)

        for i, (bx, by, z_top) in enumerate(self.boxes, start=1):
            self.get_logger().info(f"BOX {i}: go ({bx},{by})")
            detour = self._detour_if_needed(bx, by)
            if detour:
                dx, dy = detour
                self.get_logger().info(f"Detour via ({dx:.2f}, {dy:.2f})")
                self.go_to(dx, dy, self.z_hover, timeout=35.0)
            self.go_to(bx, by, self.z_hover, timeout=40.0)
            self.go_to(bx, by, z_top + self.z_land_offset, timeout=30.0, land_mode=True)
            self.land()
            if i < 4:
                self.takeoff()
                self.go_to(self.x, self.y, self.z_hover, timeout=10.0)

        self.get_logger().info("Fini ✅")


def main():
    rclpy.init()
    node = SquareFlight()
    try:
        node.run()
    except KeyboardInterrupt:
        node.land()
    finally:
        node.destroy_node()
        rclpy.shutdown()


if __name__ == "__main__":
    main()
