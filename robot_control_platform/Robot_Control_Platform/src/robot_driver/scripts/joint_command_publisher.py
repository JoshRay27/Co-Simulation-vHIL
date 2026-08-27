#!/usr/bin/env python3
import rclpy
from rclpy.node import Node

from robot_msgs.msg import JointCommand

class JointCommandPublisher(Node):
    def __init__(self):
        super().__init__('joint_command_publisher')
        self.publisher_ = self.create_publisher(JointCommand, 'joint_commands', 10)
        self.timer_ = self.create_timer(1.0, self.publish_command)
        self.counter_ = 0

    def publish_command(self):
        msg = JointCommand()
        msg.header.stamp = self.get_clock().now().to_msg()
        self.publisher_.publish(msg)
        self.get_logger().info(
            f'Published command #{self.counter_}: targets={msg.targets}, gripper={msg.gripper_pos:.2f}'
        )
        self.counter_ += 1


def main(args=None):
    rclpy.init(args=args)
    node = JointCommandPublisher()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        rclpy.shutdown()


if __name__ == '__main__':
    main()
