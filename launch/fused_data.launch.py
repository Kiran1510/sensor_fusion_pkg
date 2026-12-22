from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node
from launch_ros.parameter_descriptions import ParameterValue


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
        DeclareLaunchArgument("use_header_stamps", default_value="false",
                              description="Use header stamps: subscribe to /depth/stamped and also publish /vertical_velocity/stamped"),
        DeclareLaunchArgument("frame_id", default_value="odom",
                              description="frame_id of /vertical_velocity/stamped (only used with use_header_stamps)"),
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
                "use_header_stamps": LaunchConfiguration("use_header_stamps"),
                #launch parses argument values as YAML, so force a string or a numeric frame_id becomes an int
                "frame_id": ParameterValue(LaunchConfiguration("frame_id"), value_type=str),
            }],
        ),
    ])
