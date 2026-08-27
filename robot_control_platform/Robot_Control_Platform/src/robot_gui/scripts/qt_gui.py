#!/usr/bin/env python3
import os
os.environ['PYQTGRAPH_QT_LIB'] = 'PySide6'
import sys
import threading
import math

from PySide6.QtWidgets import (QApplication, QMainWindow, QWidget, QVBoxLayout, 
                             QHBoxLayout, QSlider, QLabel, QPushButton, 
                             QTextEdit, QCheckBox, QGroupBox, QSizePolicy, QGridLayout)
from PySide6.QtCore import Qt, Signal, Slot, QPointF
from PySide6.QtCharts import QChart, QChartView, QLineSeries
from PySide6.QtGui import QPen, QColor

import rclpy
from rclpy.node import Node
from robot_msgs.msg import JointCommand
from robot_msgs.msg import Telemetry
from sensor_msgs.msg import JointState
from std_msgs.msg import String


class RobotROS2Node(Node):
    """
    Background ROS 2 Node handling communication.
    Runs on a separate thread to keep the GUI responsive.
    """
    def __init__(self, gui_window):
        super().__init__('robot_qt_gui')
        self.gui = gui_window
        
        # Publishers and Subscribers
        self.publisher_ = self.create_publisher(JointCommand, 'joint_commands', 10)
        self.system_pub = self.create_publisher(String, 'system_commands', 10)
        self.telemetry_sub = self.create_subscription(Telemetry, 'arm_current_data', self.telemetry_callback, 10)
        
        self.get_logger().info("ROS 2 Gui Node Initialized.")

    def publish_joint_command(self, joints, gripper):
        msg = JointCommand()
        msg.header.stamp = self.get_clock().now().to_msg()
        msg.targets = joints
        msg.gripper_pos = gripper
        self.publisher_.publish(msg)

    def publish_system_command(self, cmd_string):
        msg = String()
        msg.data = cmd_string
        self.system_pub.publish(msg)
     
    def telemetry_callback(self, msg: Telemetry):
         # Safely emit the message data to the Qt Thread
        try:
            self.gui.telemetry_signal.emit(msg)
        except Exception as e:
            print(f"Error emitting signal: {e}")


class RobotGuiApp(QMainWindow):
    # Qt Signal to safely transfer data from the ROS thread to the UI thread
    status_signal = Signal(str)
    telemetry_signal = Signal(object)
    joint_data_signal = Signal(list)
    
    def __init__(self):
        super().__init__()
        self.setWindowTitle("USRI 5DOF Robot Controller")
        self.resize(1300, 800)
        
        # ROS 2 Node instance placeholder
        self.ros_node = None
        
        # Connect our cross-thread signal
        self.status_signal.connect(self.handle_incoming_status)
        self.telemetry_signal.connect(self.handle_incoming_status)
        
        self.init_ui()

    def init_ui(self):
        # Main layout
        central_widget = QWidget()
        self.setCentralWidget(central_widget)
        main_layout = QHBoxLayout(central_widget)

        left_widget = QWidget()
        left_layout = QVBoxLayout(left_widget)
        left_widget.setFixedWidth(420)
        
        right_widget = QWidget()
        right_layout = QVBoxLayout(right_widget)
        
        # Joint Sliders Group
        joints_group = QGroupBox("Joint Positions (Degrees)")
        joints_layout = QVBoxLayout()
        
        self.sliders = []
        self.labels = []
        self.joint_angles = [0.0] * 5
        self.mrc_duties = [[0.0, 0.0] for _ in range(5)]
        
        for i in range(5):
            row = QHBoxLayout()
            label = QLabel(f"Joint {i+1}: 0.0° (0.00 rad)")
            label.setMinimumWidth(180)
            
            slider = QSlider(Qt.Horizontal)
            slider.setMinimum(-90)
            slider.setMaximum(90)
            slider.setValue(0)
            slider.valueChanged.connect(self.update_slider_labels)
            
            row.addWidget(label)
            row.addWidget(slider)
            joints_layout.addLayout(row)
            
            self.sliders.append(slider)
            self.labels.append(label)
            
        joints_group.setLayout(joints_layout)
        left_layout.addWidget(joints_group)

        # Gripper Group
        gripper_group = QGroupBox("Gripper")
        gripper_layout = QHBoxLayout()
        self.gripper_label = QLabel("Gripper: Closed (0.00)")
        self.gripper_label.setMinimumWidth(180)
        self.gripper_slider = QSlider(Qt.Horizontal)
        self.gripper_slider.setMinimum(0)
        self.gripper_slider.setMaximum(100)
        self.gripper_slider.setValue(0)
        self.gripper_slider.valueChanged.connect(self.update_slider_labels)
        
        gripper_layout.addWidget(self.gripper_label)
        gripper_layout.addWidget(self.gripper_slider)
        gripper_group.setLayout(gripper_layout)
        left_layout.addWidget(gripper_group)

        # Control Options (Live Send vs Manual Send)
        controls_row = QHBoxLayout()
        self.live_send_checkbox = QCheckBox("Live Broadcaster")
        self.send_button = QPushButton("Send Command Package")
        self.send_button.clicked.connect(self.send_explicit_command)
        
        for slider in self.sliders:
            slider.valueChanged.connect(self.live_broadcast_check)
        self.gripper_slider.valueChanged.connect(self.live_broadcast_check)

        controls_row.addWidget(self.live_send_checkbox)
        controls_row.addWidget(self.send_button)
        left_layout.addLayout(controls_row)
        
        # System Control Section
        status_group = QGroupBox("System Control")
        status_layout = QHBoxLayout()
        
        self.run_btn = QPushButton("Robot ON")
        self.run_btn.setCheckable(True)
        self.run_btn.clicked.connect(self.toggle_robot_run)
        
        self.motor_btn = QPushButton("Motor ON")
        self.motor_btn.setCheckable(True)
        self.motor_btn.clicked.connect(self.toggle_motor)
        
        status_layout.addWidget(self.run_btn)
        status_layout.addWidget(self.motor_btn)
        status_group.setLayout(status_layout)
        left_layout.addWidget(status_group)
        
        # Manual Command Section     
        manual_group = QGroupBox("Manual Command")
        manual_layout = QHBoxLayout()
        self.cmd_input = QTextEdit()
        self.cmd_input.setMaximumHeight(30)
        self.send_cmd_btn = QPushButton("Send")
        self.send_cmd_btn.clicked.connect(self.send_manual_text)
        
        manual_layout.addWidget(self.cmd_input)
        manual_layout.addWidget(self.send_cmd_btn)
        manual_group.setLayout(manual_layout)
        left_layout.addWidget(manual_group)
        
        # Joint Target Sections
        self.current_target_group = QGroupBox("Current Joint Targets")
        current_target_layout = QGridLayout()
        
        self.target_labels= {}
        
        for i in range(1,6):
            name_label = QLabel(f"Joint {i}:")
            name_label.setStyleSheet("font-weight: bold;")
            
            val_label = QLabel("0.00")
            val_label.setStyleSheet("color: #333333")
            
            current_target_layout.addWidget(name_label, i-1,0)
            current_target_layout.addWidget(val_label, i-1,1)
            
            self.target_labels[i] = val_label
        
        self.current_target_group.setLayout(current_target_layout)
        left_layout.addWidget(self.current_target_group)
        
        ## Position Graph Section (Using native PyQtCharts)
        self.positionGraph_group = QGroupBox("Joint Positions")
        positionGraph_layout = QVBoxLayout()
        
        self.chart = QChart()
        self.chart.setTitle("Joint Angle History")
        self.chart.setAnimationOptions(QChart.NoAnimation)
        
        self.series_list = []
        colors = [QColor(255, 0, 0), QColor(0, 255, 0), QColor(0, 0, 255), 
                 QColor(255, 0, 255), QColor(0, 255, 255)]
        
        for i in range(5):
            series = QLineSeries()
            series.setName(f"Joint {i+1}")
            pen = QPen(colors[i])
            pen.setWidth(2)
            series.setPen(pen)
            self.chart.addSeries(series)
            self.series_list.append(series)
            
        self.chart.createDefaultAxes()
        self.chart.axes(Qt.Horizontal)[0].setRange(0, 100)
        self.chart.axes(Qt.Vertical)[0].setRange(-180, 180)
        
        self.chart_view = QChartView(self.chart)
        self.chart_view.setRenderHint(self.chart_view.renderHints().Antialiasing)
        self.chart_view.setMinimumHeight(200)
        self.chart_view.setSizePolicy(QSizePolicy.Expanding, QSizePolicy.Expanding)
        
        positionGraph_layout.addWidget(self.chart_view)
        self.positionGraph_group.setLayout(positionGraph_layout)
        right_layout.addWidget(self.positionGraph_group)
        
        # History buffers
        self.data_history = [[] for _ in range(5)]
        self.duty_history = [[] for _ in range(10)]  # 5 joints * 2 duties = 10 series
        self.time_counter = 0
        
        # Create Chart and Series for 5 DOFs Clutch Duties
        self.dutiesGraph_group = QGroupBox("MRC Duties")
        dutiesGraph_layout = QVBoxLayout()
        
        self.chart_duty = QChart()
        self.chart_duty.setTitle("MRC Duty History")
        self.chart_duty.setAnimationOptions(QChart.NoAnimation)
        
        self.duties_list = []
        colors_duty = [[QColor(255, 0, 0), QColor(127, 0, 0)], [QColor(0, 255, 0), QColor(0, 127, 0)], [QColor(0, 0, 255),  QColor(0, 0, 127)],
                 [QColor(255, 0, 255),  QColor(127, 0, 127)], [QColor(0, 255, 255), QColor(0, 127, 127)]]
        
        for i in range(5):
             for j in range(2):
                 series_duty = QLineSeries()
                 series_duty.setName(f"Duty J{i+1} - {j+1}")
                 pen_duty = QPen(colors_duty[i][j])
                 if j == 1:
                     pen_duty.setStyle(Qt.DashLine)  # Differentiate duty 1 and duty 2 visually
                 pen_duty.setWidth(2)
                 series_duty.setPen(pen_duty)
                 self.chart_duty.addSeries(series_duty)
                 self.duties_list.append(series_duty)
        
        self.chart_duty.createDefaultAxes()
        self.chart_duty.axes(Qt.Horizontal)[0].setRange(0, 100)
        self.chart_duty.axes(Qt.Vertical)[0].setRange(-2000, 2000)
        
        self.chart_duty_view = QChartView(self.chart_duty)
        self.chart_duty_view.setRenderHint(self.chart_duty_view.renderHints().Antialiasing)
        self.chart_duty_view.setMinimumHeight(200)  # Fixed typo from setMinimimHeight
        self.chart_duty_view.setSizePolicy(QSizePolicy.Expanding, QSizePolicy.Expanding)
        
        dutiesGraph_layout.addWidget(self.chart_duty_view)
        self.dutiesGraph_group.setLayout(dutiesGraph_layout)  # Fixed typo from ,setLayout
        right_layout.addWidget(self.dutiesGraph_group)

        # Telemetry Display Area
        telemetry_group = QGroupBox("Telemetry Feed (/gui_status)")
        telemetry_layout = QVBoxLayout()
        self.console = QTextEdit()
        self.console.setReadOnly(True)
        self.console.setStyleSheet("background-color: #1e1e1e; color: #00ff00; font-family: monospace;")
        telemetry_layout.addWidget(self.console)
        telemetry_group.setLayout(telemetry_layout)
        left_layout.addWidget(telemetry_group)
        
        main_layout.addWidget(left_widget, stretch=1)
        main_layout.addWidget(right_widget, stretch=2)

    def update_slider_labels(self):
        for i, slider in enumerate(self.sliders):
            deg = slider.value()
            rad = math.radians(deg)
            self.labels[i].setText(f"Joint {i+1}: {deg:+.1f}° ({rad:+.2f} rad)")
            
        grip_val = self.gripper_slider.value() / 100.0
        state = "Open" if grip_val > 0.5 else "Closed"
        self.gripper_label.setText(f"Gripper: {state} ({grip_val:.2f})")

    def get_joint_values_rad(self):
        return [math.radians(slider.value()) for slider in self.sliders]

    def get_gripper_value(self):
        return self.gripper_slider.value() / 100.0

    def live_broadcast_check(self):
        if self.live_send_checkbox.isChecked() and self.ros_node:
            self.ros_node.publish_joint_command(self.get_joint_values_rad(), self.get_gripper_value())

    def send_explicit_command(self):
        if self.ros_node:
            self.ros_node.publish_joint_command(self.get_joint_values_rad(), self.get_gripper_value())
            self.console.append("<font color='yellow'>Sent manual command package.</font>")

    @Slot(object)
    def handle_incoming_status(self, msg: Telemetry):
        angle = msg.angle / 10000000.0
        idx = msg.joint_id - 1
        if angle > 180:
            self.joint_angles[idx] = angle - 360.0
        else:
            self.joint_angles[idx] = angle
        target_angle = msg.target_angle / 1e7
        self.mrc_duties[idx][0] = msg.mrc_duties[0]
        self.mrc_duties[idx][1] = msg.mrc_duties[1]
        self.target_labels[idx+1].setText(f"{target_angle:.3f}")
        self.console.append(f"[Incoming] Joint {idx+1} | Angle: {self.joint_angles[idx]}")
        
        if msg.joint_id == 5:
            self.update_graphs(self.joint_angles, self.mrc_duties)
        
    def toggle_robot_run(self):
        cmd = "ROBOT_ON" if self.run_btn.isChecked() else "ROBOT_OFF"
        self.run_btn.setText("Robot ON" if not self.run_btn.isChecked() else "Robot OFF")
        self.ros_node.publish_system_command(cmd)
        self.console.append(f"<font color='orange'>System: {cmd}</font>")
        
    def toggle_motor(self):
        cmd = "MOTOR_ON" if self.motor_btn.isChecked() else "MOTOR_OFF"
        self.motor_btn.setText("Motor ON" if not self.motor_btn.isChecked() else "Motor OFF")
        self.ros_node.publish_system_command(cmd)
        self.console.append(f"<font color='orange'>System: {cmd}</font>")
    
    def send_manual_text(self):
        text = self.cmd_input.toPlainText().strip()
        if text and self.ros_node:
            self.ros_node.publish_system_command(text)
            self.console.append(f"<font color='cyan'>Sent: {text}</font>")
            self.cmd_input.clear()
    
    def update_graphs(self, joints, duties):
        self.time_counter += 1
        
        # 1. Update Position History & Chart Series
        for i in range(5):
            self.data_history[i].append((self.time_counter, joints[i]))
            if len(self.data_history[i]) > 100:
                self.data_history[i].pop(0)
            
            points = [QPointF(x, y) for x, y in self.data_history[i]]
            self.series_list[i].replace(points)
            
        # 2. Update Duty History & Chart Series (5 joints * 2 duties = 10 series)
        series_idx = 0
        for i in range(5):
            for j in range(2):
                self.duty_history[series_idx].append((self.time_counter, duties[i][j]))
                if len(self.duty_history[series_idx]) > 100:
                    self.duty_history[series_idx].pop(0)
                
                duty_points = [QPointF(x, y) for x, y in self.duty_history[series_idx]]
                self.duties_list[series_idx].replace(duty_points)
                series_idx += 1
            
        # 3. Dynamically adjust horizontal axes windows for both charts
        if self.time_counter > 100:
            self.chart.axes(Qt.Horizontal)[0].setRange(self.time_counter - 100, self.time_counter)
            self.chart_duty.axes(Qt.Horizontal)[0].setRange(self.time_counter - 100, self.time_counter)


def main():
    rclpy.init()

    app = QApplication(sys.argv)
    gui = RobotGuiApp()

    ros_node = RobotROS2Node(gui)
    gui.ros_node = ros_node

    ros_thread = threading.Thread(target=rclpy.spin, args=(ros_node,), daemon=True)
    ros_thread.start()

    gui.show()
    exit_code = app.exec()

    ros_node.destroy_node()
    rclpy.shutdown()
    sys.exit(exit_code)


if __name__ == '__main__':
    main()
