"""프로젝트 지도와 공통 설정으로 지도 서버·AMCL을 Nav2 컨테이너에 추가한다."""

from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.substitutions import LaunchConfiguration, PathJoinSubstitution
from launch_ros.actions import LoadComposableNodes
from launch_ros.descriptions import ComposableNode, ParameterFile
from launch_ros.substitutions import FindPackageShare


def generate_launch_description():
    project = FindPackageShare("unity_navigation")
    params = ParameterFile(LaunchConfiguration("params_file"))
    remappings = [("/tf", "tf"), ("/tf_static", "tf_static")]
    return LaunchDescription(
        [
            DeclareLaunchArgument(
                "map",
                default_value=PathJoinSubstitution(
                    [project, "maps", "mapping_20260914", "mapping.yaml"]
                ),
            ),
            DeclareLaunchArgument(
                "params_file",
                default_value=PathJoinSubstitution(
                    [project, "config", "diff_navigation_params.filled.yaml"]
                ),
            ),
            LoadComposableNodes(
                target_container="nav2_container",
                composable_node_descriptions=[
                    ComposableNode(
                        package="nav2_map_server",
                        plugin="nav2_map_server::MapServer",
                        name="map_server",
                        parameters=[params, {"yaml_filename": LaunchConfiguration("map")}],
                        remappings=remappings,
                    ),
                    ComposableNode(
                        package="nav2_amcl",
                        plugin="nav2_amcl::AmclNode",
                        name="amcl",
                        parameters=[params],
                        remappings=remappings,
                    ),
                    ComposableNode(
                        package="nav2_lifecycle_manager",
                        plugin="nav2_lifecycle_manager::LifecycleManager",
                        name="lifecycle_manager_localization",
                        parameters=[{"autostart": True, "node_names": ["map_server", "amcl"]}],
                    ),
                ],
            ),
        ]
    )
