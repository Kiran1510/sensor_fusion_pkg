from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node


def generate_launch_description():
    return LaunchDescription([
        DeclareLaunchArgument("alpha", default_value="0.98",
                              description="Complementary filter coefficient"),
        DeclareLaunchArgument("max_dt", default_value="1.0",
                              description="Max allowed time gap between messages (s)"),
        Node(
            package="sensor_fusion_pkg",
            executable="fused_data",
            name="fused_data",
            output="screen",
            parameters=[{
                "alpha": LaunchConfiguration("alpha"),
                "max_dt": LaunchConfiguration("max_dt"),
            }],
        ),
    ])
