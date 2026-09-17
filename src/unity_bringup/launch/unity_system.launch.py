"""공통 파라미터로 운영 노드를 실행한다. 여러 내부 노드를 가진 화면 프로세스는 전역 이름을 강제하지 않는다."""

from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.substitutions import LaunchConfiguration, PathJoinSubstitution
from launch_ros.actions import Node
from launch_ros.substitutions import FindPackageShare


NODES = (
    ("unity_utils", "unity_limo_status_adapter"),
    ("unity_utils", "unity_startup_monitor"),
    ("unity_safety", "unity_safety_supervisor"),
    ("unity_safety", "unity_velocity_arbiter"),
    ("unity_mission", "unity_mission_manager"),
    ("unity_navigation", "unity_navigation_adapter"),
    ("unity_event", "unity_event_manager"),
    ("unity_vision", "unity_detection_merger"),
    ("unity_vision", "unity_detection_localizer"),
    ("unity_vision", "unity_detection_confirmer"),
    ("unity_vision", "unity_object_detector"),
    ("unity_audio", "unity_audio_notifier"),
    ("limo_yolo_detector", "yolo_detector"),
    ("unity_vision", "unity_yolo_detection_bridge"),
)


def generate_launch_description():
    default_params = PathJoinSubstitution(
        [
            FindPackageShare("unity_bringup"),
            "config",
            "unity_system_parameters.template.yaml",
        ]
    )
    params_file_arg = DeclareLaunchArgument(
        "params_file",
        default_value=default_params,
        description=(
            "Combined ROS parameter YAML for every node below. The "
            "packaged template is intentionally incomplete (see its own "
            "header comment) - copy it, fill in every TBD-* value, and "
            "point this argument at your copy before a real bringup."
        ),
    )
    params_file = LaunchConfiguration("params_file")

    return LaunchDescription(
        [
            params_file_arg,
            *(
                Node(
                    package=package,
                    executable=executable,
                    name=(None if package == "unity_ui" else executable),
                    parameters=[params_file],
                    output="screen",
                )
                for package, executable in NODES
            ),
        ]
    )
