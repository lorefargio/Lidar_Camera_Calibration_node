import os
from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, IncludeLaunchDescription, GroupAction
from launch.conditions import IfCondition, UnlessCondition
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node

def generate_launch_description():
    pkg_share = get_package_share_directory('lidar_camera_calibration_node')
    
    # Arguments
    perform_intrinsic_cmd = DeclareLaunchArgument(
        'perform_intrinsic_calibration',
        default_value='false',
        description='Whether to run the camera intrinsic calibration tool'
    )

    # 1. Intrinsic Calibration Mode
    intrinsic_calibration_node = Node(
        package='camera_calibration',
        executable='cameracalibrator',
        name='cameracalibrator',
        condition=IfCondition(LaunchConfiguration('perform_intrinsic_calibration')),
        arguments=['--size', '9x6', '--square', '0.05'],
        remappings=[('image', '/zed/zed_node/rgb/color/rect/image')]
    )

    # 2. Extrinsic Calibration Mode
    extrinsic_calibration_node = Node(
        package='lidar_camera_calibration_node',
        executable='calibration_node',
        name='lidar_camera_calibration_node',
        condition=UnlessCondition(LaunchConfiguration('perform_intrinsic_calibration')),
        parameters=[os.path.join(pkg_share, 'config', 'params.yaml')],
        output='screen'
    )

    rviz_node = Node(
        package='rviz2',
        executable='rviz2',
        name='rviz2',
        condition=UnlessCondition(LaunchConfiguration('perform_intrinsic_calibration')),
        arguments=['-d', os.path.join(pkg_share, 'rviz', 'calibration.rviz')]
    )

    return LaunchDescription([
        perform_intrinsic_cmd,
        intrinsic_calibration_node,
        extrinsic_calibration_node,
        rviz_node
    ])
