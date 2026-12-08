#!/usr/bin/env python

from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import ComposableNodeContainer
from launch_ros.descriptions import ComposableNode
from launch_ros.parameter_descriptions import ParameterValue

LAUNCH_ARGUMENTS = [
    ("fqdn", "qb2", str, "Hostname or IP address of the Qb2"),
    (
        "serial_number",
        "",
        str,
        "Serial number of the Qb2 from the device label, required with an application key",
    ),
    (
        "application_key",
        "",
        str,
        "Application key created on the Account page of the Qb2, required if user management is activated",
    ),
    ("frame_id", "lidar", str, "TF frame of the point cloud"),
    ("point_cloud_topic", "/bf/points_raw", str, "Topic the point cloud is published on"),
    (
        "use_measurement_timestamp",
        "false",
        bool,
        "Stamp the point cloud with the measurement time of the Qb2 instead of the receive time, "
        "needs a synchronized device clock",
    ),
    ("publish_intensity", "true", bool, "Add the intensity field to the point cloud"),
    ("publish_point_id", "true", bool, "Add the point_id field to the point cloud"),
]


def generate_launch_description():
    container = ComposableNodeContainer(
        name="blickfeld_qb2_component",
        namespace="",
        package="rclcpp_components",
        executable="component_container",
        composable_node_descriptions=[
            ComposableNode(
                package="blickfeld_qb2_ros2_driver",
                plugin="blickfeld::ros_interop::Qb2Driver",
                name="blickfeld_qb2_driver",
                parameters=[
                    {
                        name: ParameterValue(LaunchConfiguration(name), value_type=value_type)
                        for name, _, value_type, _ in LAUNCH_ARGUMENTS
                    }
                ],
            ),
        ],
        output="screen",
    )
    arguments = [
        DeclareLaunchArgument(name, default_value=default_value, description=description)
        for name, default_value, _, description in LAUNCH_ARGUMENTS
    ]
    return LaunchDescription([*arguments, container])
