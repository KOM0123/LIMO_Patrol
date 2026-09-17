"""이전 실행 경로도 공통 navigation launch를 사용한다."""

from launch import LaunchDescription
from launch.actions import IncludeLaunchDescription
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch_ros.substitutions import FindPackageShare
from launch.substitutions import PathJoinSubstitution


def generate_launch_description():
    return LaunchDescription(
        [
            IncludeLaunchDescription(
                PythonLaunchDescriptionSource(
                    PathJoinSubstitution(
                        [
                            FindPackageShare("unity_navigation"),
                            "launch",
                            "limo_navigation.launch.py",
                        ]
                    )
                )
            )
        ]
    )
