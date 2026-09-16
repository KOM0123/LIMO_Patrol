"""Integration launch for every currently-implemented Unity node.

This launches every implemented node in config/system_skeleton.yaml
(unity_liquid_segmenter is still planned and not listed) with one shared
parameter file, including limo_yolo_detector - its own registered
executable is a bash wrapper that activates a conda env before exec'ing
the real node, but `ros2 run`/launch's Node action installs and invokes
it the same way as any console_scripts entry, so no special-casing is
needed here. It deliberately does NOT skip any implemented safety node,
and does NOT connect vendor driving around a missing one - see README.md.

The packaged config/unity_system_parameters.template.yaml is intentionally
incomplete: every real-world value nobody has confirmed yet (stop
distances, a completed map's paths, the real aligned-depth topic name,
...) is commented out there, not guessed. Launching with that template
as-is is expected to fail fast on the first node that needs one of those
values - that is each node's own existing fail-closed parameter check
doing its job, not a bug in this launch file. Copy the template, fill in
every TBD-* value once it is actually known, and pass your copy via the
params_file launch argument.

Not launched or verified against a real ROS graph / the real LIMO in this
session (see docs/24, docs/25). A clean `ros2 launch --show-args` dry
check is not evidence any node actually starts, let alone that the robot
is ready to drive - docs/23's next-task 5 (real map, Nav2 Keepout Filter,
footprint/inflation/braking, real detour) is still open.
"""

from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.substitutions import LaunchConfiguration, PathJoinSubstitution
from launch_ros.actions import Node
from launch_ros.substitutions import FindPackageShare

# (package, executable) for every node in system_skeleton.yaml whose
# implementation is not 'planned'. Node names are set explicitly below to
# match what each node already hardcodes in its own super().__init__(...),
# so this list is the single place that can drift from the source if a
# node is ever renamed - keep it in sync with system_skeleton.yaml.
NODES = (
    ('unity_utils', 'unity_limo_status_adapter'),
    ('unity_utils', 'unity_startup_monitor'),
    ('unity_safety', 'unity_safety_supervisor'),
    ('unity_safety', 'unity_velocity_arbiter'),
    ('unity_mission', 'unity_mission_manager'),
    ('unity_navigation', 'unity_navigation_adapter'),
    ('unity_event', 'unity_event_manager'),
    ('unity_vision', 'unity_3d_mapper'),
    ('unity_vision', 'unity_detection_localizer'),
    ('unity_vision', 'unity_detection_confirmer'),
    ('unity_vision', 'unity_object_detector'),
    ('unity_audio', 'unity_audio_notifier'),
    ('unity_ui', 'unity_ui'),
    ('limo_yolo_detector', 'yolo_detector'),
)


def generate_launch_description():
    default_params = PathJoinSubstitution([
        FindPackageShare('unity_bringup'),
        'config', 'unity_system_parameters.template.yaml',
    ])
    params_file_arg = DeclareLaunchArgument(
        'params_file', default_value=default_params,
        description=(
            'Combined ROS parameter YAML for every node below. The '
            'packaged template is intentionally incomplete (see its own '
            'header comment) - copy it, fill in every TBD-* value, and '
            'point this argument at your copy before a real bringup.'))
    params_file = LaunchConfiguration('params_file')

    return LaunchDescription([
        params_file_arg,
        *(Node(package=package, executable=executable, name=executable,
              parameters=[params_file], output='screen')
         for package, executable in NODES),
    ])
