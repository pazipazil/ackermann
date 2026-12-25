"""B2 to B1 autonomous driving for the recorded Gazebo garage."""

import math
import pickle
import signal
import time

import numpy as np
import open3d as o3d
import rclpy
from geometry_msgs.msg import PointStamped, PoseStamped, TransformStamped, Twist
from nav_msgs.msg import Odometry, Path
from rclpy.node import Node
from rclpy.qos import DurabilityPolicy, QoSProfile
from rclpy.signals import SignalHandlerOptions
from sensor_msgs.msg import Imu, PointCloud2
from sensor_msgs_py.point_cloud2 import read_points_numpy
from std_msgs.msg import ColorRGBA, Empty, String
from tf2_ros import TransformBroadcaster
from visualization_msgs.msg import Marker

from localize import Localizer
from plan import DATA, SHIFT, plan
from steering import RMIN, optimize


# plan sets up the local PCT native libraries and import path.
from run_ros2_interactive import make_pc2, sphere_marker, traj_to_path  # isort: skip

FRAME = "garage_map"
clock = time.monotonic


class Navigator(Node):
    def __init__(self):
        super().__init__("garage_navigation")
        with open(DATA / "garage.pickle", "rb") as handle:
            self.grid = pickle.load(handle)
        self.cloud = o3d.io.read_point_cloud(
            str(DATA / "garage.pcd")
        ).voxel_down_sample(0.085)
        self.loc = Localizer(self.cloud)
        self.tf = TransformBroadcaster(self)
        latched = QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL)
        self.vel = self.create_publisher(Twist, "/cmd_vel", 1)
        self.state = self.create_publisher(String, "/garage/status", latched)
        self.path_pub = self.create_publisher(Path, "/pct_path", latched)
        self.marker = self.create_publisher(Marker, "/garage/markers", 5)
        self.map_pub = self.create_publisher(PointCloud2, "/garage/cloud", latched)
        self.map_pub.publish(
            make_pc2(self, np.asarray(self.cloud.points, dtype=np.float32), frame=FRAME)
        )
        self.live = self.create_publisher(PointCloud2, "/garage/live", 1)
        self.create_subscription(Imu, "/imu/data", self.imu, 5)
        self.create_subscription(Odometry, "/odom_wheel", self.odom, 10)
        self.create_subscription(PointCloud2, "/points_raw", self.scan, 1)
        self.create_subscription(PointStamped, "/clicked_point", self.point, 1)
        self.create_subscription(PoseStamped, "/goal_pose", self.pose, 1)
        self.create_subscription(
            Empty, "/garage/cancel", lambda _: self.stop("CANCELLED"), 1
        )
        self.goal = self.route = self.raw = None
        self.barriers = []
        self.request = None
        self.fresh = {}
        self.hits = None
        self.status = ""
        self.last_log = 0
        self.last_change = 0
        self.last_scan = -1
        self.clear = 0
        self.log = None
        self.create_timer(0.05, self.control)
        self.report("LOCALIZING")

    def report(self, text):
        if text != self.status:
            self.status = text
            self.state.publish(String(data=text))
            self.get_logger().info(text)

    def imu(self, m):
        self.loc.orient(m.orientation)
        self.fresh["imu"] = clock()

    def odom(self, m):
        self.loc.advance(m)
        self.fresh["wheel"] = clock()

    def scan(self, m):
        if "imu" not in self.fresh:
            return
        points = read_points_numpy(m, field_names=["x", "y", "z"], skip_nans=True)
        points = points[np.linalg.norm(points, axis=1) < 8]
        self.hits = self.loc.scan(points)
        self.fresh["scan"] = clock()
        if self.loc.updates % 4 == 0:
            if self.route is not None:
                forward = self.route[::-1]
                height = self.hits[:, 2] - np.interp(
                    self.hits[:, 0], forward[:, 0], forward[:, 2]
                )
                mask = (
                    (height > 0.17)
                    & (height < 1.0)
                    & (
                        abs(
                            self.hits[:, 1]
                            - np.interp(self.hits[:, 0], forward[:, 0], forward[:, 1])
                        )
                        < 2.0
                    )
                )
                self.live.publish(
                    make_pc2(self, self.hits[mask].astype(np.float32), frame=FRAME)
                )

    def point(self, m):
        self.accept(m.header.frame_id, m.point)

    def pose(self, m):
        self.accept(m.header.frame_id, m.pose.position)

    def accept(self, frame, p):
        self.stop("SELECTING")
        if frame != FRAME or not np.isfinite([p.x, p.y, p.z]).all() or abs(p.z) > 0.25:
            self.report("REJECTED: select B1 floor in garage_map")
            return
        self.request = np.array([p.x, p.y, p.z])
        self.get_logger().info(f"B1 goal in {FRAME}: {self.request.round(3)}")

    def stop(self, reason):
        self.vel.publish(Twist())
        self.request = self.goal = self.route = None
        if self.log:
            self.log.close()
            self.log = None
        if reason != "ARRIVED":
            self.path_pub.publish(traj_to_path([], self, FRAME))
        self.report(reason)

    def show(self):
        header = self.get_clock().now().to_msg()
        t = TransformStamped()
        t.header.stamp = header
        t.header.frame_id = FRAME
        t.child_frame_id = "garage_rear_axle"
        (
            t.transform.translation.x,
            t.transform.translation.y,
            t.transform.translation.z,
        ) = map(float, self.loc.xyz)
        q = t.transform.rotation
        q.x, q.y, q.z, q.w = map(float, self.loc.rot.as_quat())
        self.tf.sendTransform(t)
        car = Marker()
        car.header.frame_id = t.child_frame_id
        car.header.stamp = header
        car.type = Marker.CUBE
        car.pose.orientation.w = 1.0
        car.pose.position.x = 0.30
        car.pose.position.z = 0.22
        car.scale.x, car.scale.y, car.scale.z = 0.88, 0.58, 0.42
        car.color = ColorRGBA(g=1.0, b=0.25, a=1.0)
        self.marker.publish(car)
        for ident, x, z, text in [
            (10, 1, 1.65, "B1    SELECT FLOOR"),
            (11, 29, -1.1, "B2    START"),
            (12, 15, 2.0, self.status.split(":")[0]),
        ]:
            label = Marker()
            label.header.frame_id = FRAME
            label.header.stamp = header
            label.id = ident
            label.type = Marker.TEXT_VIEW_FACING
            label.pose.orientation.w = 1.0
            label.pose.position.x = float(x)
            label.pose.position.y = 2.5
            label.pose.position.z = float(z)
            label.text = text
            label.scale.z = 0.58
            label.color = ColorRGBA(r=1.0, g=1.0, b=1.0, a=1.0)
            self.marker.publish(label)
        if self.goal is not None:
            self.marker.publish(
                sphere_marker(self.goal, self, 3, ColorRGBA(r=1.0, g=0.2, a=1.0), FRAME)
            )
        elif self.status != "ARRIVED":
            marker = Marker()
            marker.header.frame_id = FRAME
            marker.ns = "pct_clicks"
            marker.id = 3
            marker.action = Marker.DELETE
            self.marker.publish(marker)

    def solve(self, new):
        self.vel.publish(Twist())
        start = self.loc.xyz.copy()
        if new:
            self.goal, self.request = self.request, None
            if (
                self.goal[0] >= start[0] - 1.5
                or abs(math.cos(self.loc.yaw)) < 0.55
                or math.cos(self.loc.yaw) > 0
            ):
                raise ValueError("Select an upper goal ahead of the vehicle")
            self.barriers = []
            self.raw = plan(self.grid, start, self.goal, save=False)
            self.log = open(DATA / "uphill.csv", "w", buffering=1)
            self.log.write("time,x,y,z,yaw,error,v,w,detours\n")
        self.route = optimize(
            self.raw,
            start,
            self.goal,
            self.grid,
            SHIFT,
            heading=self.loc.yaw,
            barriers=self.barriers,
        )
        self.arc = np.r_[
            0, np.cumsum(np.linalg.norm(np.diff(self.route[:, :2], axis=0), axis=1))
        ]
        msg = traj_to_path(self.route, self, FRAME)
        for p, a in zip(msg.poses, self.route[:, 3]):
            p.pose.orientation.z = float(np.sin(a / 2))
            p.pose.orientation.w = float(np.cos(a / 2))
        self.path_pub.publish(msg)
        np.savetxt(
            DATA / "uphill_route.csv", self.route, delimiter=",", header="x,y,z,yaw,k"
        )
        self.report("TRACKING" if new else "DETOUR")
        self.last_change = clock()

    def obstacle(self):
        # Use predicted road elevation so the approaching uphill surface is
        # not mistaken for an obstacle. Only count returns in the swept lane.
        p = self.hits
        route = self.route[::-1]
        delta = self.loc.xyz[0] - p[:, 0]
        p = p[(delta > 0.47) & (delta < 5.4) & (p[:, 0] > self.goal[0] - 0.85)]
        z = p[:, 2] - np.interp(p[:, 0], route[:, 0], route[:, 2])
        p = p[(z > 0.165) & (z < 0.92)]
        y = np.interp(p[:, 0], route[:, 0], route[:, 1])
        blocked = p[np.abs(p[:, 1] - y) < 0.52]
        if len(blocked) < 5:
            return None
        near = np.percentile(blocked[:, 0], 95)
        group = p[
            (p[:, 0] > near - 0.7)
            & (p[:, 0] < near + 0.12)
            & (abs(p[:, 1] - np.median(blocked[:, 1])) < 1.15)
        ]
        if not len(group):
            return None
        return (
            near - 0.85,
            near + 0.06,
            float(group[:, 1].min()) - 0.08,
            float(group[:, 1].max()) + 0.08,
        )

    def control(self):
        now = clock()
        if (
            len(self.fresh) < 3
            or now - min(self.fresh.values()) > 0.45
            or self.loc.inliers < 120
        ):
            self.vel.publish(Twist())
            self.report("LOCALIZING")
            return
        self.show()
        if self.request is not None:
            self.report("PLANNING")
            try:
                self.solve(True)
            except (ValueError, RuntimeError) as exc:
                self.stop("REJECTED: " + str(exc))
            return
        if self.route is None:
            if self.status == "LOCALIZING":
                self.report("READY: select B1 with Publish Point")
            return
        if self.last_scan == self.loc.updates:
            return
        self.last_scan = self.loc.updates
        block = self.obstacle()
        if block:
            self.vel.publish(Twist())
            self.clear = 0
            if now - self.last_change > 1 and self.loc.xyz[0] - block[1] > 2.8:
                self.last_change = now
                previous = self.barriers.copy()
                # Fuse repeat observations of the same crate before choosing a side.
                self.barriers = [
                    b for b in previous if b[1] < block[0] or b[0] > block[1]
                ]
                for b in previous:
                    if b not in self.barriers:
                        block = (
                            min(b[0], block[0]),
                            max(b[1], block[1]),
                            min(b[2], block[2]),
                            max(b[3], block[3]),
                        )
                self.barriers.append(block)
                self.get_logger().info(f"Obstacle {block}")
                try:
                    self.solve(False)
                    return
                except (ValueError, RuntimeError) as exc:
                    self.barriers = previous
                    self.get_logger().warn(str(exc))
            self.report("BLOCKED: waiting for clearance")
            return
        if self.status.startswith("BLOCKED"):
            self.clear += 1
            if self.clear < 6:
                return
        self.report("DETOUR" if self.barriers else "TRACKING")
        rear = self.loc.xyz
        dist = np.linalg.norm(self.route[:, :2] - rear[:2], axis=1)
        i = np.argmin(dist)
        remaining = dist[-1]
        if dist[i] > 0.38 or abs(rear[2] - self.route[i, 2]) > 0.28:
            self.stop("OFF ROUTE")
            return
        if remaining < 0.105 and abs(rear[2] - self.goal[2]) < 0.24:
            self.get_logger().info(f"Goal error {remaining:.3f} m, pose {rear}")
            self.stop("ARRIVED")
            return
        j = min(len(dist) - 1, np.searchsorted(self.arc, self.arc[i] + 0.78))
        dx, dy = self.route[j, :2] - rear[:2]
        yaw = self.loc.yaw
        if dx * math.cos(yaw) + dy * math.sin(yaw) <= 0:
            self.stop("MISSED TARGET")
            return
        k = 2 * (dy * math.cos(yaw) - dx * math.sin(yaw)) / max(0.01, dx * dx + dy * dy)
        msg = Twist()
        msg.linear.x = float(np.clip(0.75 * remaining, 0.12, 0.65))
        msg.angular.z = float(msg.linear.x * np.clip(k, -0.95 / RMIN, 0.95 / RMIN))
        self.vel.publish(msg)
        self.log.write(
            ",".join(
                map(
                    str,
                    [
                        self.loc.t,
                        *rear,
                        yaw,
                        dist[i],
                        msg.linear.x,
                        msg.angular.z,
                        len(self.barriers),
                    ],
                )
            )
            + "\n"
        )
        if now - self.last_log > 2:
            self.get_logger().info(f"XYZ {rear.round(3)}, error {dist[i]:.3f}")
            self.last_log = now


if __name__ == "__main__":
    rclpy.init(signal_handler_options=SignalHandlerOptions.NO)
    signal.signal(signal.SIGINT, signal.default_int_handler)
    signal.signal(signal.SIGTERM, signal.default_int_handler)
    node = Navigator()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        if rclpy.ok():
            node.stop("STOPPED")
        node.destroy_node()
        rclpy.try_shutdown()
