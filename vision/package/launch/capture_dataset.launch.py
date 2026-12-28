from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node


def generate_launch_description():
    return LaunchDescription([
        DeclareLaunchArgument("camera_index", default_value="1"),
        DeclareLaunchArgument("camera_device", default_value=""),
        DeclareLaunchArgument(
            "output_dir", default_value="/home/orangepi/code/dataset_images"),
        DeclareLaunchArgument("interval_ms", default_value="100"),
        Node(
            package="track_robot",
            executable="dataset_capture_node",
            name="dataset_capture",
            output="screen",
            parameters=[{
                "camera_index": LaunchConfiguration("camera_index"),
                "camera_device": LaunchConfiguration("camera_device"),
                "output_dir": LaunchConfiguration("output_dir"),
                "interval_ms": LaunchConfiguration("interval_ms"),
            }],
        ),
    ])
