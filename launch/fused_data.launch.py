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
        DeclareLaunchArgument("gravity", default_value="9.81",
                              description="Gravitational acceleration (m/s^2)"),
        DeclareLaunchArgument("depth_scale", default_value="1.0",
                              description="Scale factor applied to raw depth readings (e.g. 0.001 for mm, 0.01 for cm)"),
        Node(
            package="sensor_fusion_pkg",
            executable="fused_data",
            name="fused_data",
            output="screen",
            parameters=[{
                "alpha": LaunchConfiguration("alpha"),
                "max_dt": LaunchConfiguration("max_dt"),
                "gravity": LaunchConfiguration("gravity"),
                "depth_scale": LaunchConfiguration("depth_scale"),
            }],
        ),
    ])
