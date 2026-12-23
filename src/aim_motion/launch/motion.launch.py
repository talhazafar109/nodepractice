"""Motion node only"""
import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node
from launch_ros.parameter_descriptions import ParameterValue


def generate_launch_description():
    config = os.path.join(get_package_share_directory("aim_motion"), "config", "motion.yaml")
    return LaunchDescription([
        DeclareLaunchArgument("config", default_value=config),
        DeclareLaunchArgument("log_csv", default_value="", description="write a tuning log here"),
        Node(package="aim_motion", executable="motion_node", name="motion", output="screen",
             parameters=[LaunchConfiguration("config"),
                         {"log_csv": ParameterValue(LaunchConfiguration("log_csv"), value_type=str)}]),
    ])
