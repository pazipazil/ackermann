"""Independent ground truth recorder. No control output."""

import rclpy, numpy as np, time
from gazebo_msgs.msg import ModelStates

rclpy.init()
n = rclpy.create_node("independent_observer")


def state(m):
    if "ackermann_robot" not in m.name:
        return
    p = m.pose[m.name.index("ackermann_robot")]
    q = p.orientation
    a = np.arctan2(2 * q.z * q.w + 2 * q.x * q.y, 1 - 2 * (q.y * q.y + q.z * q.z))
    print(
        time.monotonic(),
        p.position.x - 0.30449 * np.cos(a),
        p.position.y - 0.30449 * np.sin(a),
        p.position.z,
        a,
        sep=",",
        flush=True,
    )


n.create_subscription(ModelStates, "/audit/model_states", state, 1)
try:
    rclpy.spin(n)
except (KeyboardInterrupt, rclpy.executors.ExternalShutdownException):
    pass
