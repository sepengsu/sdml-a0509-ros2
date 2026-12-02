"""Start Data Getter with the A0509 driver's default ROS domains."""

from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node

from sim_real_gap_getting import DEFAULT_REAL_DOMAIN_ID, DEFAULT_VIRTUAL_DOMAIN_ID


def generate_launch_description():
    return LaunchDescription([
        DeclareLaunchArgument("virtual_domain_id", default_value=str(DEFAULT_VIRTUAL_DOMAIN_ID)),
        DeclareLaunchArgument("real_domain_id", default_value=str(DEFAULT_REAL_DOMAIN_ID)),
        DeclareLaunchArgument("virtual_namespace", default_value="/"),
        DeclareLaunchArgument("tab", default_value="virtual", choices=["virtual", "real"]),
        Node(
            package="sim_real_gap_getting",
            executable="data_getter",
            arguments=[
                "--virtual-domain", LaunchConfiguration("virtual_domain_id"),
                "--real-domain", LaunchConfiguration("real_domain_id"),
                "--namespace", LaunchConfiguration("virtual_namespace"),
                "--tab", LaunchConfiguration("tab"),
            ],
            output="screen",
        ),
    ])
