from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node


def generate_launch_description():
    config = [
        DeclareLaunchArgument("biblioteca"),
        DeclareLaunchArgument("scan", default_value="/scan"),
        DeclareLaunchArgument("depth", default_value="/oak/stereo/image_raw"),
        DeclareLaunchArgument("imu", default_value="/oak/imu/data"),
        Node(package="aether_e02", executable="navegacion", output="screen",
             parameters=[{"biblioteca": LaunchConfiguration("biblioteca")}],
             remappings=[("scan",LaunchConfiguration("scan")),
                         ("camera/stereo/depth",LaunchConfiguration("depth")),
                         ("camera/imu",LaunchConfiguration("imu"))]),
    ]
    return LaunchDescription(config)
