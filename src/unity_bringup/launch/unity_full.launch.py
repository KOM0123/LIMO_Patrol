"""기존 운영·내비게이션 런치와 두 화면을 한 설정으로 연결한다."""

from pathlib import Path

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import (
    DeclareLaunchArgument,
    GroupAction,
    IncludeLaunchDescription,
    OpaqueFunction,
    SetEnvironmentVariable,
)
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration, PathJoinSubstitution
from launch_ros.actions import Node
from launch_ros.substitutions import FindPackageShare
from unity_utils.runtime_validation import resource_file, validate_runtime


def setup(context):
    def value(name):
        return LaunchConfiguration(name).perform(context)

    navigation = value("navigation") == "true"
    drivers = value("bringup_drivers") == "true"
    rear = value("rear_display") == "true"
    if drivers and not navigation:
        raise ValueError("bringup_drivers:=true는 navigation:=true와 함께 사용하세요.")
    config = validate_runtime(value("params_file"), rear, value("rear_trajectory"))
    nav_arguments = {}
    if navigation:
        nav_arguments = {
            name: str(resource_file(value(name))) for name in ("map", "nav_params_file")
        }

    def include(package, filename, arguments):
        source = Path(get_package_share_directory(package)) / "launch" / filename
        return GroupAction(
            scoped=True,
            actions=[
                IncludeLaunchDescription(
                    PythonLaunchDescriptionSource(str(source)), launch_arguments=arguments.items()
                )
            ],
        )

    # 장비 실행은 명시한 경우에만 포함한다. 별도 실행 중인 드라이버의 중복 기동을 막는다.
    if drivers:
        hardware = Path(get_package_share_directory("wego")) / "launch" / "teleop_launch.py"
        if not hardware.is_file():
            raise ValueError(f"WEGO 장비 런치가 없습니다: {hardware}")
    actions = [
        SetEnvironmentVariable("UNITY_RUNTIME_DIR", config["runtime_root"]),
        SetEnvironmentVariable("REAR_DEFAULT_TRAJECTORY", value("rear_trajectory")),
        include("unity_bringup", "unity_system.launch.py", {"params_file": config["params_file"]}),
    ]
    if navigation:
        actions.append(
            include(
                "unity_navigation",
                "limo_navigation.launch.py",
                {
                    **nav_arguments,
                    "bringup_drivers": value("bringup_drivers"),
                    "degree": value("degree"),
                    "rviz": value("rviz"),
                    "show_cloud": value("show_cloud"),
                },
            )
        )
    if rear:
        actions.append(
            Node(
                package="unity_display_ui",
                executable="unity_display_ui",
                parameters=[config["params_file"]],
                output="screen",
            )
        )
    return actions


def generate_launch_description():
    project = FindPackageShare("unity_navigation")
    return LaunchDescription(
        [
            DeclareLaunchArgument(
                "params_file", description="unity_prepare_runtime으로 생성한 실행 설정의 절대 경로"
            ),
            DeclareLaunchArgument(
                "map",
                default_value=PathJoinSubstitution(
                    [project, "maps", "mapping_20260914", "mapping.yaml"]
                ),
            ),
            DeclareLaunchArgument(
                "nav_params_file",
                default_value=PathJoinSubstitution(
                    [project, "config", "diff_navigation_params.filled.yaml"]
                ),
            ),
            *(
                DeclareLaunchArgument(name, default_value=default, choices=["true", "false"])
                for name, default in (
                    ("navigation", "true"),
                    ("bringup_drivers", "false"),
                    ("rear_display", "true"),
                    ("rviz", "false"),
                    ("show_cloud", "false"),
                )
            ),
            DeclareLaunchArgument(
                "degree", default_value="0.0", description="기존 WEGO 카메라 pitch 값(라디안)"
            ),
            DeclareLaunchArgument(
                "rear_trajectory",
                default_value="",
                description="후면 START의 경로 이름. 비워 두면 START 비활성",
            ),
            OpaqueFunction(function=setup),
        ]
    )
