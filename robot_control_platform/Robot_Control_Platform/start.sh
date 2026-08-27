#!/bin/bash

echo "Cleaning up old ROS 2 nodes..."
pkill -9 -f joint_command_subscriber
pkill -9 -f robot_state_publisher
pkill -9 -f move_group

# Give the OS a split second to release ports (like 4444 and 5555)
sleep 1

echo "Launching simulation stack..."
ros2 launch robot_control robot_control.launch.py
