"""Start grab_command_node with config/params.yaml. It only checks Grab commands. It never moves the arm."""
import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch_ros.actions import Node


def generate_launch_description():
    params = os.path.join(get_package_share_directory("arm_pointer"), "config", "params.yaml")
    return LaunchDescription([
        Node(package="arm_pointer", executable="grab_command_node", parameters=[params], output="screen"),
    ])
