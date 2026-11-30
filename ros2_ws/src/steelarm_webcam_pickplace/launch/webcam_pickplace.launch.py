from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node
import os


def generate_launch_description():
    config = os.path.join(get_package_share_directory('steelarm_webcam_pickplace'),
                          'config', 'webcam_pickplace.yaml')
    return LaunchDescription([
        DeclareLaunchArgument('webcam_dry_run', default_value='true'),
        DeclareLaunchArgument('adapter_dry_run', default_value='true'),
        Node(package='steelarm_webcam_pickplace', executable='webcam_pickplace',
             name='webcam_pickplace', output='screen',
             parameters=[config, {'dry_run': LaunchConfiguration('webcam_dry_run')}]),
        Node(package='steelarm_webcam_pickplace', executable='pickplace_arm_adapter',
             name='pickplace_arm_adapter', output='screen',
             parameters=[config, {'dry_run': LaunchConfiguration('adapter_dry_run')}]),
    ])
