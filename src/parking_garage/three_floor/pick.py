"""Use RViz's pose tool on a top-down projection of one selected deck."""

import subprocess
import numpy as np
import rclpy
from geometry_msgs.msg import PoseStamped
from nav_msgs.msg import OccupancyGrid
from rclpy.qos import DurabilityPolicy, QoSProfile
from terrain import RES, ORIGIN, ROOT
from hybrid import margin


def choose(floor, grid):
    rclpy.init(args=[])
    node = rclpy.create_node("garage_goal_picker")
    qos = QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL)
    pub = node.create_publisher(OccupancyGrid, "/three_floor/deck", qos)
    msg = OccupancyGrid()
    msg.header.frame_id = "three_floor"
    msg.info.resolution = RES
    msg.info.width, msg.info.height = grid.shape
    msg.info.origin.position.x, msg.info.origin.position.y = ORIGIN - RES / 2
    msg.info.origin.orientation.w = 1.0
    msg.data = np.where(grid.T >= 0.63, 0, 100).astype(np.int8).ravel().tolist()
    result = []

    def receive(pose):
        if pose.header.frame_id != msg.header.frame_id:
            return
        p = pose.pose.position
        q = pose.pose.orientation
        angle = 2 * np.arctan2(q.z, q.w)
        state = np.array([[p.x, p.y, angle]])
        if (
            not np.isfinite(state).all()
            or margin(grid, state) < 0.63
            or (floor == 1 and np.hypot(p.x, p.y) < 0.5)
        ):
            print("目标过近或车身空间不足，请重新选点。", flush=True)
            return
        result.extend([p.x, p.y, float(np.degrees(angle))])

    node.create_subscription(PoseStamped, "/goal_pose", receive, 1)
    proc = subprocess.Popen(["rviz2", "-d", str(ROOT / "pick.rviz")])
    try:
        print(
            f"已选 {floor}F。用 RViz 的 2D Goal Pose 在白色区域按下并拖动，松开确认停车朝向。",
            flush=True,
        )
        msg.header.stamp = node.get_clock().now().to_msg()
        pub.publish(msg)
        while rclpy.ok() and not result:
            if proc.poll() is not None:
                raise SystemExit("RViz 已关闭，取消导航")
            rclpy.spin_once(node, timeout_sec=0.2)
        if not result:
            raise SystemExit("取消导航")
        return result
    finally:
        proc.terminate()
        try:
            proc.wait(timeout=4)
        except subprocess.TimeoutExpired:
            proc.kill()
            proc.wait()
        node.destroy_node()
        rclpy.try_shutdown()
