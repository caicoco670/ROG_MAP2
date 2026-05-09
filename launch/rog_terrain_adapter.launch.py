from launch import LaunchDescription
from launch_ros.actions import Node
from launch.actions import DeclareLaunchArgument
from launch.substitutions import LaunchConfiguration
import os
from ament_index_python.packages import get_package_share_directory


def generate_launch_description():
    rog_map_dir = get_package_share_directory("rog_map")
    params_file = LaunchConfiguration("params_file")
    use_sim_time = LaunchConfiguration("use_sim_time")

    declare_params_cmd = DeclareLaunchArgument(
        "params_file",
        default_value=os.path.join(rog_map_dir, "config", "rog_map_params.yaml"),
        description="Full path to ROG-Map parameter file.",
    )

    declare_use_sim_time_cmd = DeclareLaunchArgument(
        "use_sim_time",
        default_value="true",
        description="Use simulation clock.",
    )

    rog_terrain_node = Node(
        package="rog_map",
        executable="rog_terrain_adapter",
        name="rog_terrain_adapter",
        output="screen",
        parameters=[params_file, {"use_sim_time": use_sim_time}],
        remappings=[
            ("lidar_odometry", "lidar_odometry"),
            ("registered_scan", "cloud_registered"),
            ("terrain_map", "terrain_map"),
            ("terrain_map_ext", "terrain_map_ext"),
        ],
    )

    ld = LaunchDescription()
    ld.add_action(declare_params_cmd)
    ld.add_action(declare_use_sim_time_cmd)
    ld.add_action(rog_terrain_node)
    return ld
