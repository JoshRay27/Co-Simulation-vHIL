#!/usr/bin/env python3
import rclpy
from rclpy.node import Node
from robot_msgs.msg import JointCommand
from sensor_msgs.msg import JointState
from rclpy.action import ActionServer
from control_msgs.action import FollowJointTrajectory
from std_msgs.msg import String
import serial
import struct
import socket
import math
import time

class JointCommandSubscriber(Node):
    def __init__(self):
        super().__init__('joint_command_subscriber')
        self.subscription_joint = self.create_subscription(
            JointCommand,
            'joint_commands',
            self.listener_callback,
            10,
        )
        self.subscription_command = self.create_subscription(
            String,
            'system_commands',
            self.sys_cmd_callback,
            10,
        )
        self.subscription_joint_state = self.create_subscription(
            JointState,
            'joint_states',
            self.joint_state_callback,
            10,
        )
        # Create the Action Server that MoveIt expects for execution
        self._action_server = ActionServer(
            self,
            FollowJointTrajectory,
            '/arm_controller/follow_joint_trajectory',
            self.execute_callback
        )
        self.get_logger().info("Renode Bridge Action Server Initialized, waiting for MoveIt trajectories...")
        
        self.get_logger().info('Listening for joint commands on /joint_commands')
        self.declare_parameter('serial_port', '/dev/ttyUSB0')
        self.declare_parameter('baud_rate', 115200)
        self.declare_parameter("port", 4444)
        self.ser = None
        self.sock = None
        
        self.create_timer(5.0, self.connection_timer_callback)

        self.latest_joint_positions = {}


    def listener_callback(self, msg: JointCommand):
        targets = list(msg.targets)
        if len(targets) != 5:
            targets += [0.0] * (5 - len(targets))  # Pad with zeros if less than 5 targets
        
        gripper = msg.gripper_pos

        self.get_logger().info(
            f'Received targets={msg.targets}, gripper={msg.gripper_pos:.2f}'
        )
        
    def joint_state_callback(self, msg: JointState):
        for name, position in zip(msg.name, msg.position):
            self.latest_joint_positions[name] = position * (180/ math.pi)
                
    def destroy_node(self):
        if self.ser and self.ser.is_open:
            self.ser.close()
            self.get_logger().info('Serial connection closed.')
        
        if self.sock:
            self.sock.shutdown(socket.SHUT_RDWR)
            self.sock.close()
            self.get_logger().info('Socket connection closed.')
        super().destroy_node()

    def connection_timer_callback(self):
        if self.ser is None:
            serial_port = None #self.get_parameter('serial_port').value
            baud_rate = self.get_parameter('baud_rate').value
            if serial_port:
                try:
                    self.ser = serial.Serial(serial_port, baud_rate, timeout=1)
                    self.get_logger().info(f'Connected to physical hardware on {serial_port}')
                except Exception as e:
                    self.get_logger().warn(f'Could not open {serial_port}: {e}')
            else:
                self.get_logger().debug('No serial device found waiting...')
                
        if self.sock is None:
            try:
                self.sock = socket.socket(socket.AF_INET, socket.SOCK_STREAM)
                self.sock.settimeout(1.0)
                port_num = self.get_parameter('port').value
                self.sock.connect(('127.0.0.1', port_num))
                self.get_logger().info('Connected to emulator!')
            except Exception:
                self.sock = None
                self.get_logger().warn('Emulator not found, retrying in 5s...')
     
    
    def sys_cmd_callback(self, msg: String):
        command = msg.data
        self.get_logger().info(f'Received system command: {command}')
        
        # Translate the string command into the 6-byte hex payload
        # Based on your table: 'R', 'R', 1 is "Robot Run ON"
        # Adjust logic below to match your specific Table 3.3 mappings
        
        payload = None
        if command == "ROBOT_ON":
            char1 = "R".encode('ascii')
            char2 = "R".encode('ascii')
            payload = struct.pack("<cci", char1, char2, 1)
        elif command == "ROBOT_OFF":
            char1 = "R".encode('ascii')
            char2 = "R".encode('ascii')
            payload = struct.pack("<cci", char1, char2, 0)
        elif command == "MOTOR_ON":
            char1 = "M".encode('ascii')
            char2 = "O".encode('ascii')
            payload = struct.pack("<cci", char1, char2, 1)
        elif command == "MOTOR_OFF":
            char1 = "M".encode('ascii')
            char2 = "O".encode('ascii')
            payload = struct.pack("<cci", char1, char2, 0)
        else:
            command = command.strip().split(" ")
            char1 = command[0][0].encode('ascii')
            char2 = command[0][1].encode('ascii')
            param = int(command[1]) if command[1] is not None else 0
            payload = struct.pack("<cci", char1, char2, param)
            
        if payload:
            # Send to physical Board
            if self.ser and self.ser.is_open:
                self.ser.write(payload)
                self.ser.flush()
            
            # Send to emulator
            if self.sock:
                try:
                    self.sock.sendall(payload)
                    self.get_logger().info(f"Sent payload: {payload} on port: {self.get_parameter('port').value}")
                except Exception as e:
                    self.get_logger().error(f"Socket error: {e}")
                    self.sock = None

    def execute_callback(self, goal_handle):
        self.get_logger().info("Received trajectory goal from MoveIt!")
        
        # Extract the trajectory from the action goal request
        trajectory = goal_handle.request.trajectory
        
        last_time = 0.0
        # Iterate through trajectory waypoints sent by MoveIt
        final_point = trajectory.points[-1]
        positions = list(final_point.positions)
        
        # Calculate the total duration for the move
        total_duration = final_point.time_from_start.sec + (final_point.time_from_start.nanosec * 1e-9)
        
        # Convert radians to degrees (matching your hardware scale)
        for i in range(min(5, len(positions))):
            positions[i] = positions[i] * (180.0 / math.pi)

        self.get_logger().info(f"Executing Final Target: {positions} over {total_duration:.2f} seconds")
        
        # Send the final command to your hardware/emulator
        j = 1
        for pos in positions:
            length = 8 if j == 5 else 5 
            for i in range(length):
                char1 = f'{j}'.encode('ascii')
                if i == 0:
                    data_string = f"{j}i {int(self.latest_joint_positions.get(f'Joint_{j}', 0.0)*1000000)}"
                    char2 = 'i'.encode('ascii')
                    param = int(self.latest_joint_positions.get(f'Joint_{j}', 0.0)*1000000)
                elif i == 1:
                    data_string = f"{j}m {int(pos * 1000000)}"
                    char2 = 'm'.encode('ascii')
                    param = int(pos*1000000)
                elif i == 2:
                    # Pass the total duration (or scale it to ms) as the movement period
                    data_string = f"{j}p {int(total_duration * 5000)}"
                    char2 = 'p'.encode('ascii')
                    param = int(total_duration * 5000)
                elif i == 3:
                    data_string = f"{j}e 0"
                    char2 = 'e'.encode('ascii')
                    param = 0
                elif i == 4:
                    data_string = f"{j}u 1"
                    char2 = 'u'.encode('ascii')
                    param = 1
                elif i == 5:
                    data_string = f"RM 8"
                    char1 = "R".encode('ascii')
                    char2 = "M".encode('ascii')
                    param = 8
                elif i == 6:
                    data_string = f"MO 1"
                    char1 = "M".encode('ascii')
                    char2 = "O".encode('ascii')
                    param = 1
                elif i == 7:
                    data_string = f"RR 1"
                    char1 = "R".encode('ascii')
                    char2 = "R".encode('ascii')
                    param = 1
                    
                if self.sock is not None:
                    try:
                        payload = struct.pack("<cci", char1, char2, param)
                        self.sock.sendall(payload)
                        self.get_logger().info(f"Sent: {data_string} | HEX: {payload}")
                        time.sleep(1)
                    except Exception as e:
                        self.get_logger().error(f"Socket send failed: {e}")
                        self.sock = None
            j += 1
            
        # Pause execution to allow the hardware/emulator time to reach the goal
        if total_duration > 0:
            time.sleep(total_duration)
            # Optional: mimic the time spacing between trajectory waypoints
            # time.sleep(point.time_from_start.sec + point.time_from_start.nanosec * 1e-9)

        # Inform MoveIt that the goal execution has finished successfully
        goal_handle.succeed()
        
        result = FollowJointTrajectory.Result()
        result.error_code = FollowJointTrajectory.Result.SUCCESSFUL
        return result
   
def main(args=None):
    rclpy.init(args=args)
    node = JointCommandSubscriber()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        rclpy.shutdown()


if __name__ == '__main__':
    main()
