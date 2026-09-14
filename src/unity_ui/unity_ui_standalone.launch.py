import os
from launch import LaunchDescription
from launch_ros.actions import Node
from ament_index_python.packages import get_package_share_directory

from launch.actions import IncludeLaunchDescription
from launch.substitutions import PathJoinSubstitution
from launch_ros.substitutions import FindPackageShare

from launch_ros.descriptions import ParameterFile
from nav2_common.launch import RewrittenYaml

def generate_launch_description():
    project_dir = os.path.dirname(os.path.abspath(__file__))
    wego_share_dir = get_package_share_directory('wego')
    wego_nav_share_dir = get_package_share_directory('wego_2d_nav')

    # setting for rviz configuration path
    rviz_file_name = 'navigation.rviz'
    rviz_config_path = os.path.join(wego_share_dir, 'rviz', rviz_file_name)

    # set the parameters
    parameter_file_name = 'diff_navigation_params.yaml'
    parameter_file_path = os.path.join(
        project_dir, 'config', 'diff_navigation_params.yaml')

    # set the map yaml file
    map_file_path = os.path.join(
        project_dir, 'web', 'assets', 'rtabmap.yaml')

    # remapping tf topic
    remappings = [('/tf', 'tf'), ('/tf_static', 'tf_static')]

    # Bring up the complete LIMO hardware stack here as the known-good
    # navigation_integrated.launch.py does.  This starts the base in commanded
    # mode together with the robot TF, camera, lidar and EKF, so navigation does
    # not depend on a separately-started "sensor activation" launch.
    robot_launch = IncludeLaunchDescription(
        PathJoinSubstitution([
            FindPackageShare('wego'),
            'launch',
            'teleop_launch.py',
        ]),
        launch_arguments={
            'degree': '0.0',
            'viz': 'false',
        }.items(),
    )

    # set container for composable node
    nav2_container = Node(
        name='nav2_container',
        package='rclcpp_components',
        executable='component_container_isolated',
        parameters=[ParameterFile(parameter_file_path), {'autostart': True}],
        arguments=['--ros-args', '--log-level', 'info'],
        remappings=remappings,
        output='screen',
    )

    # For localization
    localization_launch = IncludeLaunchDescription(
        PathJoinSubstitution([
            FindPackageShare('wego_2d_nav'),
            'launch',
            'localization_launch.py',
        ]),
        launch_arguments={
            'map' : map_file_path,
            'params_file': parameter_file_path
        }.items()
    )

    # For navigation
    navigation_launch = IncludeLaunchDescription(
        PathJoinSubstitution([
            FindPackageShare('wego_2d_nav'),
            'launch',
            'navigation_only_launch.py',
        ]),
        launch_arguments={
            'params_file': parameter_file_path
        }.items()
    )

    # setting for rviz
    rviz_config_node = Node(
            package='rviz2',
            executable='rviz2',
            name='rviz2',
            output='screen',
            arguments=['-d', rviz_config_path],
        )

    return LaunchDescription([
        robot_launch,
        nav2_container,
        localization_launch,
        navigation_launch,
        rviz_config_node,
    ])
