"""Visualize the three-floor benchmark without publishing any control commands."""

import sys
from pathlib import Path

import numpy as np
import open3d as o3d
import rclpy
from geometry_msgs.msg import TransformStamped
from nav_msgs.msg import Path as RosPath
from rclpy.qos import DurabilityPolicy, QoSProfile
from sensor_msgs.msg import PointCloud2
from tf2_ros import StaticTransformBroadcaster

folder = Path(__file__).resolve().parent
sys.path.insert(0, str(folder.parents[1] / "PCT_planner"))
from run_ros2_interactive import make_pc2, traj_to_path

rclpy.init()
node = rclpy.create_node("three_floor_preview")
frame = "three_floor"
tf = StaticTransformBroadcaster(node)
origin = TransformStamped()
origin.header.frame_id = frame
origin.child_frame_id = "garage_origin"
origin.header.stamp = node.get_clock().now().to_msg()
origin.transform.rotation.w = 1.0
tf.sendTransform(origin)
qos = QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL)
cloud = o3d.io.read_point_cloud(str(folder / "parking_garage.pcd"))
xyz = np.asarray(cloud.points, dtype=np.float32)
run = Path(sys.argv[1]) if len(sys.argv) > 1 else None
route = np.loadtxt(
    run / "drive.csv" if run else folder / "candidate.csv", delimiter=","
)
node.create_publisher(PointCloud2, "/three_floor/cloud", qos).publish(
    make_pc2(node, xyz, frame=frame)
)
node.create_publisher(RosPath, "/three_floor/candidate", qos).publish(
    traj_to_path(route, node, frame)
)
if run:
    trace = node.create_publisher(RosPath, "/three_floor/actual", qos)
    planned = node.create_publisher(RosPath, "/three_floor/drive", qos)
    latest = [0, 0]

    def refresh():
        for i, (name, pub) in enumerate([("drive", planned), ("truth", trace)]):
            f = run / (name + ".csv")
            if not f.exists() or f.stat().st_size == 0:
                continue
            stamp = f.stat().st_mtime_ns
            if stamp == latest[i]:
                continue
            try:
                data = np.loadtxt(f, delimiter=",", ndmin=2)
            except ValueError:
                continue
            if not data.size:
                continue
            xyz = data[:, i : i + 3].copy()
            xyz[:, 2] += 0.08 if i else 0.04
            pub.publish(traj_to_path(xyz, node, frame))
            latest[i] = stamp

    node.create_timer(0.5, refresh)
try:
    rclpy.spin(node)
except (KeyboardInterrupt, rclpy.executors.ExternalShutdownException):
    pass
finally:
    node.destroy_node()
    rclpy.try_shutdown()
