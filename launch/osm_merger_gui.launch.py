from launch import LaunchDescription
from launch_ros.actions import Node


def generate_launch_description():
    return LaunchDescription(
        [
            Node(
                package="ros2_osm_tools",
                executable="osm_merger_gui_node",
                name="osm_merger_gui_node",
                output="screen",
                parameters=[
                    {
                        "auto_offset": True,
                        "default_offset": 1000000,
                        "default_output_name": "merged_lanelet2_map.osm",
                    }
                ],
            )
        ]
    )
