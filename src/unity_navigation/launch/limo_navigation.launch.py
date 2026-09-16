"""Launch the LIMO base, saved team map, Nav2, RViz and optional 3D cloud.

All project-owned runtime assets resolve from the installed unity_navigation
package. No external home-directory map path is required.
"""

import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, GroupAction, IncludeLaunchDescription
from launch.conditions import IfCondition
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node
from launch_ros.descriptions import ParameterFile


def generate_launch_description():
    project = get_package_share_directory('unity_navigation')
    wego = get_package_share_directory('wego')
    nav = get_package_share_directory('wego_2d_nav')
    map_dir = os.path.join(project, 'maps', 'mapping_20260914')
    params = LaunchConfiguration('nav_params_file')

    def include(package_dir, filename, arguments):
        return GroupAction(scoped=True, actions=[IncludeLaunchDescription(
            PythonLaunchDescriptionSource(
                os.path.join(package_dir, 'launch', filename)),
            launch_arguments=arguments.items(),
        )])

    return LaunchDescription([
        DeclareLaunchArgument(
            'map', default_value=os.path.join(map_dir, 'Mapping.yaml')),
        DeclareLaunchArgument(
            'nav_params_file', default_value=os.path.join(
                project, 'config', 'diff_navigation_params.filled.yaml')),
        DeclareLaunchArgument('degree', default_value='0.0'),
        DeclareLaunchArgument('rviz', default_value='true'),
        DeclareLaunchArgument('rviz_config', default_value=os.path.join(
            wego, 'rviz', 'navigation.rviz')),
        DeclareLaunchArgument('show_cloud', default_value='true'),
        DeclareLaunchArgument(
            'cloud_file', default_value=os.path.join(map_dir, 'Mapping.pcd')),
        include(wego, 'teleop_launch.py', {
            'degree': LaunchConfiguration('degree'),
            'viz': 'false',
        }),
        Node(
            package='rclcpp_components',
            executable='component_container_isolated',
            name='nav2_container',
            parameters=[ParameterFile(params), {'autostart': True}],
            remappings=[('/tf', 'tf'), ('/tf_static', 'tf_static')],
            output='screen',
        ),
        include(nav, 'localization_launch.py', {
            'map': LaunchConfiguration('map'),
            'params_file': params,
        }),
        # Our own copy with the /cmd_vel remap fixed so
        # unity_velocity_arbiter is the sole real /cmd_vel publisher - see
        # navigation_only_launch.filled.py's header comment. The vendor
        # original still owns /cmd_vel directly and is not used here.
        include(project, 'navigation_only_launch.filled.py', {
            'params_file': params,
        }),
        Node(
            package='rviz2', executable='rviz2', name='rviz2',
            arguments=['-d', LaunchConfiguration('rviz_config')],
            condition=IfCondition(LaunchConfiguration('rviz')),
            output='screen',
        ),
        Node(
            package='pcl_ros', executable='pcd_to_pointcloud',
            name='saved_cloud_publisher',
            parameters=[{
                'file_name': LaunchConfiguration('cloud_file'),
                'tf_frame': 'map',
                'publishing_period_ms': 3000,
            }],
            condition=IfCondition(LaunchConfiguration('show_cloud')),
            output='screen',
        ),
    ])
