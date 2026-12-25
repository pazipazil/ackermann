"""Gazebo-only closed-loop rear-axle tracking test with simulator feedback."""

import math
import pickle
import time
from pathlib import Path

import numpy as np
import rclpy
from gazebo_msgs.msg import ModelStates
from geometry_msgs.msg import Twist

from steering import RMIN, validate

DATA = Path(__file__).resolve().parent / "data"


def main():
    route = np.loadtxt(DATA / "route.csv", delimiter=",")
    with open(DATA / "garage.pickle", "rb") as handle:
        validate(route, pickle.load(handle), 4.0)
    xy = route[:, :2]
    s = np.r_[0, np.cumsum(np.linalg.norm(np.diff(xy, axis=0), axis=1))]
    rclpy.init()
    node = rclpy.create_node("garage_tracking_test")
    pub = node.create_publisher(Twist, "/cmd_vel", 10)
    states = []

    def callback(msg):
        if "ackermann_robot" in msg.name:
            pose = msg.pose[msg.name.index("ackermann_robot")]
            p, q = pose.position, pose.orientation
            yaw = math.atan2(
                2 * (q.w * q.z + q.x * q.y), 1 - 2 * (q.y * q.y + q.z * q.z)
            )
            states.append(
                (p.x - 0.30449 * math.cos(yaw), p.y - 0.30449 * math.sin(yaw), p.z, yaw)
            )

    node.create_subscription(ModelStates, "/garage/model_states", callback, 1)
    log = []
    began = time.monotonic()
    seen = 0
    last = began
    try:
        while True:
            rclpy.spin_once(node, timeout_sec=0.2)
            now = time.monotonic()
            if now - began > 160 or now - last > (1 if log else 25):
                raise RuntimeError("Lost Gazebo state or timed out")
            if seen == len(states):
                continue
            seen = len(states)
            last = now
            x, y, z, yaw = states[-1]
            rear = np.array([x, y])
            if not log and np.linalg.norm(rear - xy[0]) > 0.25:
                raise RuntimeError("Restart the simulation at the B1 spawn")
            errors = np.linalg.norm(xy - rear, axis=1)
            i = np.argmin(errors)
            remaining = np.linalg.norm(xy[-1] - rear)
            if errors[i] > 0.4 or abs(z - route[i, 2]) > 0.35:
                raise RuntimeError(f"Off path at {states[-1]}")
            if remaining < 0.10 and abs(z + 2.7) < 0.12:
                pub.publish(Twist())
                print(
                    "PASS B2 rear axle",
                    states[-1],
                    "XY error",
                    remaining,
                    "peak sample distance",
                    max(row[4] for row in log),
                )
                break
            target = min(len(xy) - 1, np.searchsorted(s, s[i] + 0.82))
            dx, dy = xy[target] - rear
            curvature = (
                2
                * (dy * math.cos(yaw) - dx * math.sin(yaw))
                / max(0.01, dx * dx + dy * dy)
            )
            msg = Twist()
            msg.linear.x = float(np.clip(0.65 * remaining, 0.13, 0.70))
            msg.angular.z = float(
                msg.linear.x * np.clip(curvature, -0.95 / RMIN, 0.95 / RMIN)
            )
            pub.publish(msg)
            log.append([x, y, z, yaw, errors[i], msg.linear.x, msg.angular.z])
            if len(log) % 60 == 1:
                print(np.round(log[-1], 3), flush=True)
    finally:
        pub.publish(Twist())
        np.savetxt(
            DATA / "tracking.csv",
            log,
            delimiter=",",
            header="rear_x,rear_y,z,yaw,xy_error,v,w",
        )
        node.destroy_node()
        rclpy.try_shutdown()


if __name__ == "__main__":
    main()
