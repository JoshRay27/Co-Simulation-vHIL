from launch import LaunchDescription
from launch_ros.actions import Node
import os
from ament_index_python.packages import get_package_share_directory
from launch.actions import TimerAction, IncludeLaunchDescription
from launch.launch_description_sources import PythonLaunchDescriptionSource
import yaml

def generate_launch_description():
    package_name = 'robot_description'
    pkg_share = get_package_share_directory(package_name)
    urdf_path = os.path.join(pkg_share, 'urdf', 'robot_description.urdf')
    
    with open(urdf_path, 'r') as infp:
        robot_desc = infp.read()
    
    moveit_config_package = 'movit_config'
    moveit_config_share = get_package_share_directory(moveit_config_package)
    rviz_config_file = os.path.join(moveit_config_share, 'config', 'moveit.rviz')
    
    # 1. Load the SRDF (Semantic Description) file
    # Note: Adjust 'robot_description.srdf' if your SRDF file has a different filename
    srdf_path = os.path.join(moveit_config_share, 'config', 'robot_description.srdf')
    with open(srdf_path, 'r') as infp:
        robot_description_semantic = infp.read()
        
    # 2. Load the kinematics.yaml configuration
    kinematics_yaml_path = os.path.join(moveit_config_share, 'config', 'kinematics.yaml')
    with open(kinematics_yaml_path, 'r') as infp:
        kinematics_config = yaml.safe_load(infp)

    move_group_launch = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(
            os.path.join(moveit_config_share, 'launch', 'move_group.launch.py')
        ),
        launch_arguments={'use_sim_time': 'false'}.items()
    )
    
    # Define RViz with a delayed action, Nvidia GLX binding, and required MoveIt parameters
    delayed_rviz = TimerAction(
        period=3.0,  # Wait 3 seconds for Isaac Sim & nodes to claim context
        actions=[
            Node(
                package='rviz2',
                executable='rviz2',
                name='rviz2',
                output='screen',
                arguments=['-d', rviz_config_file],
                parameters=[
                    {'robot_description': robot_desc},
                    {'robot_description_semantic': robot_description_semantic},
                    kinematics_config,
                    {'use_sim_time': False}
                ],
                additional_env={
                    '__GLX_VENDOR_LIBRARY_NAME': 'nvidia',  # Force Nvidia driver cleanly
                    'OGRE_RTT_MODE': 'FBO',                # Frame Buffer Object mode for RTX
                }
            )
        ]
    )
    
    return LaunchDescription([
        Node(
            package='robot_state_publisher',
            executable='robot_state_publisher',
            name='robot_state_publisher',
            output='screen',
            parameters=[{'robot_description': robot_desc}]
        ),
        
        move_group_launch,
        
        Node(
            package='robot_control',
            executable='joint_command_subscriber.py',
            output='screen',
            name='joint_command_subscriber',
            emulate_tty=True,
        ),
        Node(
            package='robot_gui',
            executable='qt_gui.py',
            output='screen',
            name='robot_qt_gui',
            emulate_tty=True,
        ),
        Node(
            package='robot_driver',
            executable='telemetry_publisher.py',
            output='screen',
            name='telemetry_publisher',
            emulate_tty=True,
        ),
        # Launch RViz2 with parameters
        delayed_rviz
    ])
