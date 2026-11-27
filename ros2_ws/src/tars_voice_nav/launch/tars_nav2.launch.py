"""Clean 7-node Nav2 bringup for TARS (works cleanly on ROS 2 Humble & Jazzy)."""

import os
from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.conditions import IfCondition
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node


def generate_launch_description():
    tars_pkg = get_package_share_directory('tars_voice_nav')
    is_jazzy = os.environ.get('ROS_DISTRO', '').lower() == 'jazzy'

    default_map = os.path.join(
        tars_pkg, 'maps', 'tars_wards.yaml' if is_jazzy else 'tars_arena.yaml'
    )
    default_nav2_params = os.path.join(tars_pkg, 'config', 'nav2_params.yaml')
    default_rviz = os.path.join(tars_pkg, 'rviz', 'tars_navigation_map.rviz')

    use_sim_time_arg = DeclareLaunchArgument('use_sim_time', default_value='true')
    map_arg = DeclareLaunchArgument('map', default_value=default_map)
    nav2_params_arg = DeclareLaunchArgument(
        'nav2_params_file', default_value=default_nav2_params
    )
    launch_rviz_arg = DeclareLaunchArgument('launch_rviz', default_value='true')

    use_sim_time = LaunchConfiguration('use_sim_time')
    map_yaml = LaunchConfiguration('map')
    nav2_params_file = LaunchConfiguration('nav2_params_file')
    launch_rviz = LaunchConfiguration('launch_rviz')

    init_x = -2.7 if is_jazzy else 0.0
    init_y = -3.2 if is_jazzy else 0.0

    lifecycle_nodes = [
        'map_server',
        'amcl',
        'planner_server',
        'controller_server',
        'behavior_server',
        'bt_navigator',
        'waypoint_follower',
    ]

    map_server_node = Node(
        package='nav2_map_server',
        executable='map_server',
        name='map_server',
        output='screen',
        parameters=[
            nav2_params_file,
            {'use_sim_time': use_sim_time, 'yaml_filename': map_yaml},
        ],
    )

    amcl_node = Node(
        package='nav2_amcl',
        executable='amcl',
        name='amcl',
        output='screen',
        parameters=[
            nav2_params_file,
            {
                'use_sim_time': use_sim_time,
                'set_initial_pose': True,
                'initial_pose': {
                    'x': init_x,
                    'y': init_y,
                    'z': 0.0,
                    'yaw': 0.0,
                },
            },
        ],
    )

    planner_node = Node(
        package='nav2_planner',
        executable='planner_server',
        name='planner_server',
        output='screen',
        parameters=[nav2_params_file, {'use_sim_time': use_sim_time}],
    )

    controller_node = Node(
        package='nav2_controller',
        executable='controller_server',
        name='controller_server',
        output='screen',
        parameters=[
            nav2_params_file,
            {
                'use_sim_time': use_sim_time,
                'enable_stamped_cmd_vel': is_jazzy,
            },
        ],
    )

    behavior_node = Node(
        package='nav2_behaviors',
        executable='behavior_server',
        name='behavior_server',
        output='screen',
        parameters=[
            nav2_params_file,
            {
                'use_sim_time': use_sim_time,
                'enable_stamped_cmd_vel': is_jazzy,
            },
        ],
    )

    bt_navigator_node = Node(
        package='nav2_bt_navigator',
        executable='bt_navigator',
        name='bt_navigator',
        output='screen',
        parameters=[nav2_params_file, {'use_sim_time': use_sim_time}],
    )

    waypoint_follower_node = Node(
        package='nav2_waypoint_follower',
        executable='waypoint_follower',
        name='waypoint_follower',
        output='screen',
        parameters=[nav2_params_file, {'use_sim_time': use_sim_time}],
    )

    lifecycle_manager_node = Node(
        package='nav2_lifecycle_manager',
        executable='lifecycle_manager',
        name='lifecycle_manager_navigation',
        output='screen',
        parameters=[
            {
                'use_sim_time': use_sim_time,
                'autostart': True,
                'bond_timeout': 20.0,
                'node_names': lifecycle_nodes,
            }
        ],
    )

    rviz_node = Node(
        package='rviz2',
        executable='rviz2',
        name='rviz2',
        arguments=['-d', default_rviz],
        parameters=[{'use_sim_time': use_sim_time}],
        condition=IfCondition(launch_rviz),
        output='screen',
    )

    return LaunchDescription([
        use_sim_time_arg,
        map_arg,
        nav2_params_arg,
        launch_rviz_arg,
        map_server_node,
        amcl_node,
        planner_node,
        controller_node,
        behavior_node,
        bt_navigator_node,
        waypoint_follower_node,
        lifecycle_manager_node,
        rviz_node,
    ])
