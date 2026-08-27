#!/usr/bin/env python3
import rclpy
from rclpy.node import Node
from sensor_msgs.msg import JointState
from std_msgs.msg import String
from robot_msgs.msg import Telemetry
import socket
import json
import struct
import math

class TelemetryPublisher(Node):
    def __init__(self):
        super().__init__('telemetry_publisher')
        self.publisher_ = self.create_publisher(Telemetry, 'arm_current_data', 10)
        
        # Publisher for RViz / robot_state_publisher
        self.joint_state_pub = self.create_publisher(JointState, 'joint_states', 10)
        
        # 1. These names MUST exactly match the <joint name="..."> in your URDF!
        self.joint_map = {
            1: 'Joint_1',
            2: 'Joint_2',
            3: 'Joint_3',
            4: 'Joint_4',
            5: 'Joint_5'
        }
        
        self.angle_conversion_factor = math.pi / 180
        # Store the latest positions so we can publish all joints at once
        self.current_joint_positions = {k: 0.0 for k in self.joint_map.values()}
        
        timer_period = 0.016
        self.timer = self.create_timer(timer_period, self.timer_callback)
        
        self.host = "127.0.0.1"
        self.port = 5555        
        self.sock = None
        self.buffer = ""
        
        self.connect_to_server()
        self.byte_buffer = bytearray()
        
        self.expected_joint_id = 1
        
    def connect_to_server(self):
        """Attempts to connect to the Isaac Sim TCP server non-blockingly."""
        try:
            self.sock = socket.socket(socket.AF_INET, socket.SOCK_STREAM)
            self.sock.setblocking(False)
            self.sock.connect_ex((self.host, self.port))
            self.get_logger().info(f"Connected to simulator at {self.host}:{self.port}")
        except Exception as e:
            self.get_logger().warn(f"Connection attempt failed: {e}")
            self.sock = None

    def timer_callback(self):
        # 1. Try to reconnect if not connected
        if self.sock is None:
            self.connect_to_server()
            self.get_logger().info(f"Reconnected to simulator at {self.host}:{self.port}")
            return
 
        # 2. Receive data from the simulation server
        try:
          while True:
                data = self.sock.recv(2048)  # Grab raw chunks from Renode UART6
                
                if not data:
                    break
                self.byte_buffer.extend(data)
        except (BlockingIOError, socket.error):
            # No data ready right now, perfectly normal for non-blocking sockets
            pass
        except Exception as e:
            self.get_logger().error(f"Socket error: {e}")
            if self.sock:
                self.sock.close()
            self.sock = None
            return
            
        # Always process in complete 72-byte blocks to preserve stream framing
        while len(self.byte_buffer) >= 72:
            joint_id = self.byte_buffer[3]
                 
            if joint_id != self.expected_joint_id:
                del self.byte_buffer[0]
                continue
                        
                        
            packet_to_send = self.byte_buffer[:72]
            hex_string =" ".join(f"{b:02X}" for b in packet_to_send)
            #self.get_logger().info(f"RAW HEX ({len(hex_string)} bytes): {hex_string}")
            msg = self.parse_telemetry_packet(packet_to_send)
            if msg is not None:
                self.publisher_.publish(msg)
                        
                # 2. Update our internal state and publish to RViz
                if joint_id in self.joint_map:
                    joint_name = self.joint_map[joint_id]
                    # Apply conversion to get Radians
                    angle = msg.angle / 10000000.0
                    if angle > 180:
                       angle_temp = angle - 360.0
                    else:
                       angle_temp = angle
                              
                    angle_rad = float(angle_temp) * self.angle_conversion_factor
                    self.current_joint_positions[joint_name] = angle_rad
                        
                        
                del self.byte_buffer[:72]
            else:
                self.get_logger().warn(f"Failed to parse packet for joint {joint_id}")
                del self.byte_buffer[:72]
            if joint_id == 5:
                # 3. Publish JointStates ONCE per timer loop execution (~60 Hz rate limit)
                #self.publish_joint_states()
                temp = 1

            self.expected_joint_id = (joint_id % 5) + 1
            
        self.publish_joint_states()
        
    def publish_joint_states(self):
        """Constructs and publishes the standard JointState message for RViz"""
        js = JointState()
        js.header.stamp = self.get_clock().now().to_msg()
        
        # Populate the arrays from our dictionary
        js.name = list(self.current_joint_positions.keys())
        js.position = list(self.current_joint_positions.values())
        
        self.joint_state_pub.publish(js)
            
    def parse_telemetry_packet(self, packet):
        if len(packet) != 72:
            print(f"Error: Packet is {len(packet)} bytes long. Expected exactly 72.")
            return None
        fmt_string = ">B B B B I i i i i i i h h h h B B B B h h h h i i i i i"
        try: 
            unpacked_data = struct.unpack(fmt_string, packet)
            msg = Telemetry()
            
            jid = int(unpacked_data[3])
            if not (1<= jid <=5):
                return None
            
            # Define the big-endian struct format string matching your C array offsets
            # > = Big Endian format
            # B = uint8_t (1 byte)
            # b = int8_t  (1 byte)
            # i = int32_t (4 bytes)
            # h = int16_t (2 bytes)
            # H = uint16_t(2 bytes)
            # x = padding/unused byte
            
            # Mapping structure layout from firmware source:
            # [0:3]   -> 3 Bytes: Minutes, Seconds, Cycle Index (B, B, B)
            msg.time = [
                int(unpacked_data[0]),
                int(unpacked_data[1]),
                int(unpacked_data[2])
            ]
                
            # [3]     -> 1 Byte:  Joint ID (B)
            msg.joint_id = int(unpacked_data[3])
            # [4:16]  -> 3 Int32s: Angle, Speed, Acceleration (i, i, i)
            #msg.angle = max(-2147483648, min(2147483647,int(unpacked_data[4])))
            msg.angle =int(unpacked_data[4])
            msg.speed = int(unpacked_data[5])
            msg.acceleration = int(unpacked_data[6])
            # [16:32] -> 4 Int32s: Hall 1-4 B-Flux values (i, i, i, i)
            msg.hall_flux = [
                 int(unpacked_data[7]), 
                 int(unpacked_data[8]), 
                 int(unpacked_data[9]), 
                 int(unpacked_data[10])
            ]
            # [32:40] -> 4 Int16s: Hall 1-4 T values (h, h, h, h)
            msg.hall_temp = [
                int(unpacked_data[11]), 
                int(unpacked_data[12]), 
                int(unpacked_data[13]), 
                int(unpacked_data[14])
            ]
            # [40:44] -> 4 Bytes:  Hall 1-4 CRC Statistics (B, B, B, B)
            msg.hall_crc = [
                int(unpacked_data[15]), 
                int(unpacked_data[16]), 
                int(unpacked_data[17]), 
                int(unpacked_data[18])
            ]
            # [44:48] -> 2 Int16s: MRC 1 & 2 Duty Cycles (h, h)
            msg.mrc_duties = [
                int(unpacked_data[19]), 
                int(unpacked_data[20])
            ]
            # [48:52] -> 2 Int16s: MRC 1 & 2 Measured Currents (h, h)
            msg.mrc_currents = [
                int(unpacked_data[21]), 
                int(unpacked_data[22])
            ]
            # [52:72] -> 5 Int32s: Target Angle, Motor Period, Test Values 1-3 (i, i, i, i, i)
            msg.target_angle = int(unpacked_data[23])
            msg.motor_period = int(unpacked_data[24])
            msg.test_values = [
                int(unpacked_data[25]), 
                int(unpacked_data[26]), 
                int(unpacked_data[27])
            ]
    
            return msg

        except Exception as e:
            print(f"Parsing error: {e}")
            return None
            
def main(args=None):
    rclpy.init(args=args)
    node = TelemetryPublisher()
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
