import os
from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.conditions import IfCondition, UnlessCondition
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node

def generate_launch_description():
    pkg_share = get_package_share_directory('lidar_camera_calibration_node')
    
    # Arguments
    perform_intrinsic_cmd = DeclareLaunchArgument(
        'perform_intrinsic',
        default_value='false',
        description='Whether to run the camera intrinsic calibration tool'
    )

    snapshot_dir_cmd = DeclareLaunchArgument(
        'snapshot_dir',
        default_value='',
        description='Path to the directory containing snapshots for offline calibration'
    )

    # 1. Intrinsic Calibration Mode
    intrinsic_calibration_node = Node(
        package='camera_calibration',
        executable='cameracalibrator',
        name='cameracalibrator',
        condition=IfCondition(LaunchConfiguration('perform_intrinsic')),
        arguments=['--size', '10x7', '--square', '0.025'],
        remappings=[('image', '/zed/zed_node/rgb/color/rect/image')]
    )

    # 2. Extrinsic Calibration Mode
    extrinsic_calibration_node = Node(
        package='lidar_camera_calibration_node',
        executable='calibration_node',
        name='lidar_camera_calibration_node',
        condition=UnlessCondition(LaunchConfiguration('perform_intrinsic')),
        parameters=[
            os.path.join(pkg_share, 'config', 'params.yaml'),
            {'snapshot_dir': LaunchConfiguration('snapshot_dir')}
        ],
        output='screen'
    )

    return LaunchDescription([
        perform_intrinsic_cmd,
        snapshot_dir_cmd,
        intrinsic_calibration_node,
        extrinsic_calibration_node
    ])
