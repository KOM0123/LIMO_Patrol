# Vendor's own navigation_only_launch.py (wego_2d_nav) publishes Nav2's
# final velocity_smoother output directly onto /cmd_vel, and behavior_server
# publishes its recovery motions (spin/backup) straight to /cmd_vel too -
# both bypass unity_velocity_arbiter entirely, which owns the ONLY /cmd_vel
# publisher per its own docstring (07_IS.md section 1) and arbitrates
# manual/nav2/safety commands before the final publish. Discovered live
# 2026-09-16: two independent publishers on /cmd_vel meant our safety
# supervisor's stop decision and the dashboard's manual/e-stop path had no
# guaranteed effect on real motion (whichever node published last won).
#
# Fix: route BOTH controller_server's and behavior_server's raw output
# through velocity_smoother via an internal /cmd_vel_nav_raw hop, then land
# velocity_smoother's smoothed result on /cmd_vel_nav - the exact topic
# unity_velocity_arbiter already subscribes to (unity_safety/
# velocity_arbiter.py) - instead of directly on /cmd_vel. This is a copy of
# the vendor file with only the remappings changed; vendor/ itself is left
# untouched per project rule (docs/27).
import os
from launch import LaunchDescription
from launch.actions import GroupAction, DeclareLaunchArgument
from launch_ros.actions import Node, LoadComposableNodes
from ament_index_python.packages import get_package_share_directory
from launch_ros.descriptions import ComposableNode, ParameterFile
from nav2_common.launch import RewrittenYaml
from launch.substitutions import LaunchConfiguration

def generate_launch_description():
    wego_share_dir = get_package_share_directory('wego_2d_nav')

    # setting for parameter
    params_file = LaunchConfiguration('params_file')
 
    declare_params_file_cmd = DeclareLaunchArgument(
        'params_file',
        default_value=os.path.join(wego_share_dir, 'params', 'diff_navigation_params.yaml'),
        description='Full path to parameter yaml file to load')

    # for remapping tf topic 
    remappings = [('/tf', 'tf'), ('/tf_static', 'tf_static')]
    
    # set the lifecycle nodes
    lifecycle_nodes = [
        'controller_server',
        'smoother_server',
        'planner_server',
        'behavior_server',
        'bt_navigator',
        'waypoint_follower',
        'velocity_smoother'
    ]

    load_composable_nodes = GroupAction(
        actions=[
            LoadComposableNodes(
                target_container='nav2_container',
                composable_node_descriptions=[
                    ComposableNode( # loading controller server
                        package='nav2_controller',
                        plugin='nav2_controller::ControllerServer',
                        name='controller_server',
                        parameters=[ParameterFile(params_file)],
                        remappings=remappings + [('cmd_vel', 'cmd_vel_nav_raw')]
                    ),
                    ComposableNode( # smoother server
                        package='nav2_smoother',
                        plugin='nav2_smoother::SmootherServer',
                        name='smoother_server',
                        parameters=[ParameterFile(params_file)],
                        remappings=remappings
                    ),
                    ComposableNode(
                        package='nav2_planner',
                        plugin='nav2_planner::PlannerServer',
                        name='planner_server',
                        parameters=[ParameterFile(params_file)],
                        remappings=remappings
                    ),
                    ComposableNode(
                        package='nav2_behaviors',
                        plugin='behavior_server::BehaviorServer',
                        name='behavior_server',
                        parameters=[ParameterFile(params_file)],
                        # 2026-09-16 fix: recovery motions (spin/backup) also
                        # feed the smoother instead of publishing straight to
                        # /cmd_vel - see this file's header comment.
                        remappings=remappings + [('cmd_vel', 'cmd_vel_nav_raw')]
                    ),
                    ComposableNode(
                        package='nav2_bt_navigator',
                        plugin='nav2_bt_navigator::BtNavigator',
                        name='bt_navigator',
                        parameters=[ParameterFile(params_file)],
                        remappings=remappings
                    ),
                    ComposableNode(
                        package='nav2_waypoint_follower',
                        plugin='nav2_waypoint_follower::WaypointFollower',
                        name='waypoint_follower',
                        parameters=[ParameterFile(params_file)],
                        remappings=remappings
                    ),
                    ComposableNode(
                        package='nav2_velocity_smoother',
                        plugin='nav2_velocity_smoother::VelocitySmoother',
                        name='velocity_smoother',
                        parameters=[ParameterFile(params_file)],
                        # 2026-09-16 fix: consume the raw hop above, and
                        # land the smoothed result on /cmd_vel_nav (what
                        # unity_velocity_arbiter subscribes to) instead of
                        # the real /cmd_vel - see this file's header comment.
                        remappings=remappings +
                            [('cmd_vel', 'cmd_vel_nav_raw'), ('cmd_vel_smoothed', 'cmd_vel_nav')]
                    ),
                    ComposableNode( # set the lifecycle manager
                        package='nav2_lifecycle_manager',
                        plugin='nav2_lifecycle_manager::LifecycleManager',
                        name='lifecycle_manager_navigation',
                        parameters=[{
                            'autostart': True, 
                            'node_names': lifecycle_nodes}
                        ],
                    ),
                ],
            ),
        ],
    )
    
    return LaunchDescription([
        declare_params_file_cmd,
        load_composable_nodes,
    ])