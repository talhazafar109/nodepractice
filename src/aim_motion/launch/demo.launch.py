"""Motion node + fake robot"""
import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, IncludeLaunchDescription
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node
from launch_ros.parameter_descriptions import ParameterValue


def generate_launch_description():
    motion = os.path.join(get_package_share_directory("aim_motion"), "launch", "motion.launch.py")
    number = lambda name: ParameterValue(LaunchConfiguration(name), value_type=float)  # noqa: E731
    return LaunchDescription([
        DeclareLaunchArgument("log_csv", default_value="/tmp/motion.csv"),
        DeclareLaunchArgument("scale", default_value="1.0", description="0.85 = motors run 15% slow"),
        DeclareLaunchArgument("drift", default_value="0.0", description="sideways slide, m/s"),
        IncludeLaunchDescription(PythonLaunchDescriptionSource(motion),
                                 launch_arguments={"log_csv": LaunchConfiguration("log_csv")}.items()),
        Node(package="aim_motion", executable="fake_robot", output="screen",
             parameters=[{"scale": number("scale"), "drift": number("drift")}]),
    ])
