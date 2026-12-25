"""Send Building floor points through RViz's ROS interface and verify a fresh Path."""
import pickle
import time
import numpy as np
import rclpy
from geometry_msgs.msg import PointStamped
from nav_msgs.msg import Path

START = (-9., 4., 0.)
GOAL = (-6., -2., 4.5)


def main():
    rclpy.init()
    node = rclpy.create_node('building_path_test')
    pub = node.create_publisher(PointStamped, '/clicked_point', 10)
    received = []
    node.create_subscription(Path, '/pct_path', received.append, 10)
    deadline = time.monotonic() + 45
    try:
        while not pub.get_subscription_count() or not node.count_publishers('/pct_path'):
            if time.monotonic() > deadline:
                raise TimeoutError('PCT node not ready')
            rclpy.spin_once(node, timeout_sec=0.1)
        time.sleep(0.5)
        for xyz in (START, GOAL):
            msg = PointStamped()
            msg.header.frame_id = 'map'
            msg.header.stamp = node.get_clock().now().to_msg()
            msg.point.x, msg.point.y, msg.point.z = xyz
            pub.publish(msg)
            time.sleep(0.2)
        deadline = time.monotonic() + 8
        while not received:
            if time.monotonic() > deadline:
                raise TimeoutError('No new /pct_path')
            rclpy.spin_once(node, timeout_sec=0.1)
        path = received[-1]
        points = [p.pose.position for p in path.poses]
        a = np.array([(p.x, p.y, p.z) for p in points])
        if len(a) < 3 or path.header.frame_id != 'map' or not np.isfinite(a).all():
            raise ValueError('Invalid Path')
        steps = np.diff(a, axis=0)
        dz = abs(steps[:, 2]).max()
        print(f'{len(a)} poses, {a[0]} -> {a[-1]}, length {np.linalg.norm(steps,axis=1).sum():.3f} m, max |dz| {dz:.3f} m')
        # GPMP reference height 0.1 m plus transTrajGrid2Map offset 0.5 m.
        expected = np.array([START, GOAL]) + [0., 0., 0.6]
        if np.linalg.norm(a[[0,-1]] - expected, axis=1).max() > 0.3 or dz > 0.5:
            raise ValueError('Endpoint mismatch or vertical jump')
        # Compare the trajectory to the nearest mapped surface under each pose.
        with open('rsc/tomogram/building2_9.pickle', 'rb') as f:
            data = pickle.load(f)
        ground = data['data'][3].astype(float)
        cells = np.rint((a[:, :2] - data['center']) / data['resolution']).astype(int)
        cells += np.array(ground.shape[1:]) // 2
        if (cells < 0).any() or (cells >= ground.shape[1:]).any():
            raise ValueError('Path leaves map')
        floors = ground[:, cells[:, 0], cells[:, 1]]
        nearest = np.nanargmin(abs(floors - (a[:, 2] - 0.6)), axis=0)
        surface = floors[nearest, np.arange(len(a))]
        rise = abs(np.diff(surface)).max()
        print(f'Ground {surface[0]:.2f} -> {surface[-1]:.2f} m, max ground step {rise:.3f} m')
        if (not np.allclose(surface[[0,-1]], [0, 4.5], atol=0.1)
                or not np.any(np.isclose(surface, 2.25, atol=0.05)) or rise > 0.2):
            raise ValueError('Unexpected floor transition')
        np.savetxt('rsc/building_path.csv', a, delimiter=',', header='x,y,z', comments='')
        print('PASS: /pct_path from 1F to 2F')
    finally:
        node.destroy_node()
        rclpy.try_shutdown()


if __name__ == '__main__':
    main()
