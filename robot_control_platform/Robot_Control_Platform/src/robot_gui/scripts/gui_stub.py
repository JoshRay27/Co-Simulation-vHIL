#!/usr/bin/env python3
import rclpy
from rclpy.node import Node

from robot_msgs.msg import JointCommand
from std_msgs.msg import String


class RobotGuiStub(Node):
    def __init__(self):
        super().__init__('robot_gui_stub')
        self.subscription_ = self.create_subscription(
            JointCommand,
            'joint_commands',
            self.listener_callback,
            10,
        )
        self.publisher_ = self.create_publisher(String, 'gui_status', 10)
        self.get_logger().info('GUI stub ready. Listening for joint_commands.')

    def listener_callback(self, msg: JointCommand):
        self.get_logger().info(
            f'GUI stub received targets={msg.targets}, gripper={msg.gripper_pos:.2f}'
        )
        status_msg = String()
        status_msg.data = (
            f'GUI stub received command with gripper={msg.gripper_pos:.2f}'
        )
        self.publisher_.publish(status_msg)


def main(args=None):
    rclpy.init(args=args)
    node = RobotGuiStub()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        rclpy.shutdown()


if __name__ == '__main__':
    main()
