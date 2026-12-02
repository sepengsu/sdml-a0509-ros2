"""Explicit read-only real RT bringup in a domain separate from MuJoCo."""

from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, GroupAction, IncludeLaunchDescription, SetEnvironmentVariable
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration, PathJoinSubstitution
from launch_ros.substitutions import FindPackageShare

from sim_real_gap_getting import DEFAULT_REAL_DOMAIN_ID


def generate_launch_description():
    real_domain = LaunchConfiguration("real_domain_id")
    upstream = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(PathJoinSubstitution([
            FindPackageShare("a0509_dynamics_experiment"), "launch", "real_rt.launch.py"])),
        launch_arguments={
            "host": LaunchConfiguration("host"),
            "rt_host": LaunchConfiguration("rt_host"),
            "gripper_type": LaunchConfiguration("gripper_type"),
            "mdpg_mount_xyz": LaunchConfiguration("mdpg_mount_xyz"),
            "mdpg_mount_rpy": LaunchConfiguration("mdpg_mount_rpy"),
        }.items(),
    )
    return LaunchDescription([
        DeclareLaunchArgument("real_domain_id", default_value=str(DEFAULT_REAL_DOMAIN_ID)),
        DeclareLaunchArgument("host", default_value="192.168.137.100"),
        DeclareLaunchArgument("rt_host", default_value="192.168.137.50"),
        DeclareLaunchArgument("gripper_type", default_value="none"),
        DeclareLaunchArgument("mdpg_mount_xyz", default_value="TODO_MEASURE"),
        DeclareLaunchArgument("mdpg_mount_rpy", default_value="TODO_MEASURE"),
        GroupAction([
            SetEnvironmentVariable("ROS_DOMAIN_ID", real_domain),
            upstream,
        ]),
    ])
