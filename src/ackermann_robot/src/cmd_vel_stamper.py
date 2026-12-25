#!/usr/bin/env python3
import rclpy
from rclpy.node import Node
from geometry_msgs.msg import Twist, TwistStamped

class CmdVelStamper(Node):
    def __init__(self):
        super().__init__('cmd_vel_stamper')
        
        # 订阅 Nav2 发出的普通 Twist 消息
        self.sub = self.create_subscription(
            Twist,
            '/cmd_vel',
            self.cmd_vel_callback,
            10)
            
        # 发布控制器需要的 TwistStamped 消息
        # 注意：这里的话题名要对应控制器订阅的话题，通常是 /控制器名/reference
        self.pub = self.create_publisher(
            TwistStamped,
            '/ackermann_steering_controller/reference',
            10)

    def cmd_vel_callback(self, msg):
        stamped_msg = TwistStamped()
        # 加上当前时间戳
        stamped_msg.header.stamp = self.get_clock().now().to_msg()
        stamped_msg.header.frame_id = 'base_link' # 或者是 base_footprint
        stamped_msg.twist = msg
        
        self.pub.publish(stamped_msg)

def main(args=None):
    rclpy.init(args=args)
    node = CmdVelStamper()
    rclpy.spin(node)
    node.destroy_node()
    rclpy.shutdown()

if __name__ == '__main__':
    main()