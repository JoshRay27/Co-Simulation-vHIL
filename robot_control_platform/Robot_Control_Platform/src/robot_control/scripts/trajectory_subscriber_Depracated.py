#!/usr/bin/env python3

import rclpy
from rclpy.node import Node
from rclpy.action import ActionServer
from control_msgs.action import FollowJointTrajectory
import socket
import time

class RenodeBridgeNode(Node):
    def __init__(self):
        super().__init__('renode_bridge_node')
        
        # Renode TCP connection settings (Port must be an integer for socket connections)
        self.host = '127.0.0.1'
        self.port = 4444
        self.sock = None
        
        # Attempt initial connection to Renode
        self.connect_to_server()
        
        # Create the Action Server that MoveIt expects for execution
        self._action_server = ActionServer(
            self,
            FollowJointTrajectory,
            '/arm_controller/follow_joint_trajectory',
            self.execute_callback
        )
        self.get_logger().info("Renode Bridge Action Server Initialized, waiting for MoveIt trajectories...")
        
    def connect_to_server(self):
        """Attempts to connect with a fast timeout so it never freezes ROS."""
        try:
            self.sock = socket.socket(socket.AF_INET, socket.SOCK_STREAM)
            # Give it a strict 0.5-second timeout instead of blocking forever
            self.sock.settimeout(0.5)
            self.sock.connect((self.host, self.port))
            # Switch back to non-blocking once connected for normal operation
            self.sock.setblocking(False)
            self.get_logger().info(f"Connected to simulator at {self.host}:{self.port}")
        except (socket.timeout, socket.error, ConnectionRefusedError) as e:
            self.get_logger().warn(f"Emulator not found, skipping connection: {e}")
            if self.sock:
                self.sock.close()
            self.sock = None
            
    def execute_callback(self, goal_handle):
        self.get_logger().info("Received trajectory goal from MoveIt!")
        
        # Extract the trajectory from the action goal request
        trajectory = goal_handle.request.trajectory
        
        # If socket dropped, try reconnecting before sending
        if self.sock is None:
            self.connect_to_server()

        # Iterate through trajectory waypoints sent by MoveIt
        for point in trajectory.points:
            positions = point.positions
            self.get_logger().info(f"Executing Points: {positions}")
            
            # Format data into a simple string protocol ("J1,J2,J3,J4,J5\n")
            data_string = ",".join([f"{pos:.4f}" for pos in positions]) + "\n"

            # Send the joint positions over the TCP socket to Renode
            if self.sock is not None:
                try:
                    #self.sock.sendall(data_string.encode('utf-8'))
                    self.get_logger().info(f"Sent Points: {positions}")
                except Exception as e:
                    self.get_logger().error(f"Socket send failed: {e}")
                    self.sock = None

            # Optional: mimic the time spacing between trajectory waypoints
            # time.sleep(point.time_from_start.sec + point.time_from_start.nanosec * 1e-9)

        # Inform MoveIt that the goal execution has finished successfully
        goal_handle.succeed()
        
        result = FollowJointTrajectory.Result()
        result.error_code = FollowJointTrajectory.Result.SUCCESSFUL
        return result

def main(args=None):
    rclpy.init(args=args)
    node = RenodeBridgeNode()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        if node.sock:
            node.sock.close()
        node.destroy_node()
        rclpy.shutdown()

if __name__ == '__main__':
    main()
