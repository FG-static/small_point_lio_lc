from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.conditions import IfCondition
from launch.substitutions import LaunchConfiguration, PathJoinSubstitution
from launch_ros.actions import Node
from launch_ros.parameter_descriptions import ParameterValue
from launch_ros.substitutions import FindPackageShare


def generate_launch_description():
    package_share = FindPackageShare("small_point_lio_map_tools")
    default_costmap_config = PathJoinSubstitution(
        [package_share, "config", "nav2_local_costmap.yaml"]
    )
    use_sim_time = LaunchConfiguration("use_sim_time")
    costmap_config = LaunchConfiguration("costmap_config")
    autostart = LaunchConfiguration("autostart")
    enable_portal_transit = LaunchConfiguration("enable_portal_transit")
    clock_parameter = {
        "use_sim_time": ParameterValue(use_sim_time, value_type=bool)
    }
    return LaunchDescription(
        [
            DeclareLaunchArgument(
                "use_sim_time",
                default_value="true",
                description="Use /clock, for example during rosbag playback",
            ),
            DeclareLaunchArgument(
                "costmap_config",
                default_value=default_costmap_config,
                description="Local/global costmap and keepout filter-info parameters",
            ),
            DeclareLaunchArgument(
                "autostart",
                default_value="true",
                description="Activate the costmap lifecycle nodes",
            ),
            DeclareLaunchArgument(
                "enable_portal_transit",
                default_value="true",
                description="Run the portal transit state machine node",
            ),
            DeclareLaunchArgument(
                "enable_fake_form_adapter",
                default_value="false",
                description=(
                    "Run the debug fake form adapter (bag replay only; "
                    "do not use on the real robot)"
                ),
            ),
            Node(
                package="nav2_map_server",
                executable="costmap_filter_info_server",
                name="costmap_filter_info_server",
                output="screen",
                parameters=[costmap_config, clock_parameter],
            ),
            Node(
                package="nav2_costmap_2d",
                executable="nav2_costmap_2d",
                name="local_costmap",
                namespace="local_costmap",
                output="screen",
                parameters=[costmap_config, clock_parameter],
            ),
            Node(
                package="nav2_costmap_2d",
                executable="nav2_costmap_2d",
                name="global_costmap",
                namespace="global_costmap",
                output="screen",
                parameters=[costmap_config, clock_parameter],
            ),
            Node(
                package="nav2_lifecycle_manager",
                executable="lifecycle_manager",
                name="lifecycle_manager_terrain_nav",
                output="screen",
                parameters=[
                    clock_parameter,
                    {
                        "autostart": ParameterValue(
                            autostart, value_type=bool
                        ),
                        "bond_timeout": 4.0,
                        "node_names": [
                            "costmap_filter_info_server",
                            "local_costmap/local_costmap",
                            "global_costmap/global_costmap",
                        ],
                    },
                ],
            ),
            Node(
                package="small_point_lio_map_tools",
                executable="portal_transit_node",
                name="portal_transit_node",
                output="screen",
                parameters=[clock_parameter],
                condition=IfCondition(enable_portal_transit),
            ),
            Node(
                package="small_point_lio_map_tools",
                executable="fake_form_adapter_node",
                name="fake_form_adapter_node",
                output="screen",
                parameters=[clock_parameter],
                condition=IfCondition(enable_fake_form_adapter),
            ),
        ]
    )
