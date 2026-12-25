"""Publish the archived LiDAR map and PCT result; never publish velocity."""

import sys
from pathlib import Path

import numpy as np
import open3d as o3d
import rclpy
from geometry_msgs.msg import TransformStamped
from nav_msgs.msg import Path as RosPath
from rclpy.qos import DurabilityPolicy, QoSProfile
from sensor_msgs.msg import PointCloud2
from std_msgs.msg import ColorRGBA
from tf2_ros import StaticTransformBroadcaster
from visualization_msgs.msg import Marker

ROOT = Path(__file__).resolve().parent
sys.path.insert(0, str(ROOT.parent / "PCT_planner"))
from run_ros2_interactive import make_pc2, sphere_marker, traj_to_path


def main():
    rclpy.init()
    node = rclpy.create_node("garage_route_preview")
    frame = "garage_map"
    qos = QoSProfile(depth=4, durability=DurabilityPolicy.TRANSIENT_LOCAL)
    tf = StaticTransformBroadcaster(node)
    transform = TransformStamped()
    transform.header.frame_id = frame
    transform.child_frame_id = "garage_survey_origin"
    transform.header.stamp = node.get_clock().now().to_msg()
    transform.transform.rotation.w = 1.0
    tf.sendTransform(transform)
    pub = node.create_publisher(PointCloud2, "/garage/cloud", qos)
    markers = node.create_publisher(Marker, "/garage/markers", qos)
    cloud = o3d.io.read_point_cloud(str(ROOT / "data/garage.pcd")).voxel_down_sample(
        0.08
    )
    pub.publish(make_pc2(node, np.asarray(cloud.points, dtype=np.float32), frame=frame))
    for file, topic in [("pct", "/garage/gpmp"), ("route", "/pct_path")]:
        a = np.loadtxt(ROOT / f"data/{file}.csv", delimiter=",")
        msg = traj_to_path(a, node, frame=frame)
        yaw = (
            a[:, 3]
            if file == "route"
            else np.arctan2(np.gradient(a[:, 1]), np.gradient(a[:, 0]))
        )
        for pose, angle in zip(msg.poses, yaw):
            pose.pose.orientation.z = float(np.sin(angle / 2))
            pose.pose.orientation.w = float(np.cos(angle / 2))
        node.create_publisher(RosPath, topic, qos).publish(msg)
    for i, (p, col) in enumerate(zip(a[[0, -1]], [(0.0, 1.0, 0.25), (1.0, 0.2, 0.1)])):
        markers.publish(
            sphere_marker(
                p, node, i, ColorRGBA(r=col[0], g=col[1], b=col[2], a=1.0), frame
            )
        )
        label = sphere_marker(
            p, node, i + 2, ColorRGBA(r=1.0, g=1.0, b=1.0, a=1.0), frame
        )
        label.type = Marker.TEXT_VIEW_FACING
        label.text = ["B1  START", "B2  GOAL"][i]
        label.pose.position.z += 1.1
        label.scale.z = 0.58
        markers.publish(label)
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        rclpy.try_shutdown()


if __name__ == "__main__":
    main()
