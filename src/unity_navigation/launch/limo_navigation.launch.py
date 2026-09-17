"""저장 지도 기반 Nav2를 실행하고 필요한 경우 기존 WEGO 장비 구성을 포함한다."""

import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import (
    DeclareLaunchArgument,
    GroupAction,
    IncludeLaunchDescription,
    UnsetLaunchConfiguration,
)
from launch.conditions import IfCondition
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration, PathJoinSubstitution
from launch_ros.substitutions import FindPackageShare
from launch_ros.actions import Node
from launch_ros.descriptions import ParameterFile


def generate_launch_description():
    project = get_package_share_directory("unity_navigation")
    map_dir = os.path.join(project, "maps", "mapping_20260914")
    params = LaunchConfiguration("nav_params_file")

    def include(package_dir, filename, arguments):
        return GroupAction(
            scoped=True,
            actions=[
                IncludeLaunchDescription(
                    PythonLaunchDescriptionSource(os.path.join(package_dir, "launch", filename)),
                    launch_arguments=arguments.items(),
                )
            ],
        )

    return LaunchDescription(
        [
            DeclareLaunchArgument("map", default_value=os.path.join(map_dir, "mapping.yaml")),
            DeclareLaunchArgument(
                "nav_params_file",
                default_value=os.path.join(project, "config", "diff_navigation_params.filled.yaml"),
            ),
            DeclareLaunchArgument("degree", default_value="0.0"),
            DeclareLaunchArgument(
                "bringup_drivers",
                default_value="true",
                choices=["true", "false"],
                description="기존 WEGO 장비 드라이버를 함께 실행할지 여부",
            ),
            DeclareLaunchArgument("rviz", default_value="true"),
            DeclareLaunchArgument(
                "rviz_config", default_value=os.path.join(project, "rviz", "navigation.rviz")
            ),
            DeclareLaunchArgument("show_cloud", default_value="true"),
            DeclareLaunchArgument("cloud_file", default_value=os.path.join(map_dir, "mapping.pcd")),
            GroupAction(
                condition=IfCondition(LaunchConfiguration("bringup_drivers")),
                scoped=True,
                actions=[
                    # 상위 운영 YAML이 LiDAR의 동명 인자에 상속되지 않도록 분리한다.
                    UnsetLaunchConfiguration("params_file"),
                    IncludeLaunchDescription(
                        PythonLaunchDescriptionSource(
                            PathJoinSubstitution(
                                [FindPackageShare("wego"), "launch", "teleop_launch.py"]
                            )
                        ),
                        launch_arguments={
                            "degree": LaunchConfiguration("degree"),
                            "viz": "false",
                        }.items(),
                    ),
                ],
            ),
            Node(
                package="rclcpp_components",
                executable="component_container_isolated",
                name="nav2_container",
                parameters=[ParameterFile(params), {"autostart": True}],
                remappings=[("/tf", "tf"), ("/tf_static", "tf_static")],
                output="screen",
            ),
            include(
                project,
                "localization.launch.py",
                {
                    "map": LaunchConfiguration("map"),
                    "params_file": params,
                },
            ),
            include(
                project,
                "navigation_only_launch.filled.py",
                {
                    "params_file": params,
                },
            ),
            Node(
                package="rviz2",
                executable="rviz2",
                name="rviz2",
                arguments=["-d", LaunchConfiguration("rviz_config")],
                condition=IfCondition(LaunchConfiguration("rviz")),
                output="screen",
            ),
            Node(
                package="pcl_ros",
                executable="pcd_to_pointcloud",
                name="saved_cloud_publisher",
                parameters=[
                    {
                        "file_name": LaunchConfiguration("cloud_file"),
                        "tf_frame": "map",
                        "publishing_period_ms": 3000,
                    }
                ],
                condition=IfCondition(LaunchConfiguration("show_cloud")),
                output="screen",
            ),
        ]
    )
