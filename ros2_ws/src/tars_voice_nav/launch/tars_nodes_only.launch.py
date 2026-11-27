"""Launch file for TARS core ROS 2 nodes (voice, obstacle avoidance, Nav2 commander)."""

import os
from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.conditions import IfCondition
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node


def generate_launch_description():
    pkg_share = get_package_share_directory('tars_voice_nav')
    default_params = os.path.join(pkg_share, 'config', 'tars_params.yaml')
    is_jazzy = os.environ.get('ROS_DISTRO', '').lower() == 'jazzy'
    default_waypoints = os.path.join(
        pkg_share,
        'config',
        'waypoints_wards.yaml' if is_jazzy else 'waypoints.yaml',
    )

    use_sim_time_arg = DeclareLaunchArgument(
        'use_sim_time',
        default_value='true',
        description='Use simulation (Gazebo) clock if true',
    )
    use_mic_arg = DeclareLaunchArgument(
        'use_mic',
        default_value='true',
        description='Enable live microphone input via Vosk (false for text/CLI mode)',
    )
    enable_nav2_arg = DeclareLaunchArgument(
        'enable_nav2_commander',
        default_value='true',
        description='Launch the TARS Nav2 waypoint commander node',
    )
    use_stamped_arg = DeclareLaunchArgument(
        'use_stamped_cmd_vel',
        default_value='true' if is_jazzy else 'false',
        description='Publish TwistStamped on /cmd_vel (true for Jazzy, false for Humble)',
    )
    tars_params_file_arg = DeclareLaunchArgument(
        'tars_params_file',
        default_value=default_params,
        description='Path to TARS ROS 2 parameter YAML file',
    )
    waypoints_file_arg = DeclareLaunchArgument(
        'waypoints_file',
        default_value=default_waypoints,
        description='Path to named waypoints YAML file',
    )
    vosk_model_arg = DeclareLaunchArgument(
        'vosk_model_path',
        default_value='',
        description='Override path to Vosk model directory',
    )

    use_sim_time = LaunchConfiguration('use_sim_time')
    use_mic = LaunchConfiguration('use_mic')
    enable_nav2_commander = LaunchConfiguration('enable_nav2_commander')
    use_stamped_cmd_vel = LaunchConfiguration('use_stamped_cmd_vel')
    tars_params_file = LaunchConfiguration('tars_params_file')
    waypoints_file = LaunchConfiguration('waypoints_file')
    vosk_model_path = LaunchConfiguration('vosk_model_path')

    voice_node = Node(
        package='tars_voice_nav',
        executable='voice_command_node',
        name='voice_command_node',
        output='screen',
        parameters=[
            tars_params_file,
            {
                'use_sim_time': use_sim_time,
                'use_microphone': use_mic,
                'vosk_model_path': vosk_model_path,
            },
        ],
    )

    obstacle_node = Node(
        package='tars_voice_nav',
        executable='obstacle_avoidance_node',
        name='obstacle_avoidance_node',
        output='screen',
        parameters=[
            tars_params_file,
            {
                'use_sim_time': use_sim_time,
                'use_stamped_cmd_vel': use_stamped_cmd_vel,
            },
        ],
    )

    nav2_commander_node = Node(
        package='tars_voice_nav',
        executable='nav2_commander_node',
        name='nav2_commander_node',
        output='screen',
        condition=IfCondition(enable_nav2_commander),
        parameters=[
            tars_params_file,
            {
                'use_sim_time': use_sim_time,
                'waypoints_file': waypoints_file,
            },
        ],
    )

    telemetry_node = Node(
        package='tars_voice_nav',
        executable='telemetry_monitor_node',
        name='telemetry_monitor_node',
        output='screen',
        parameters=[
            tars_params_file,
            {'use_sim_time': use_sim_time},
        ],
    )

    return LaunchDescription([
        use_sim_time_arg,
        use_mic_arg,
        enable_nav2_arg,
        use_stamped_arg,
        tars_params_file_arg,
        waypoints_file_arg,
        vosk_model_arg,
        voice_node,
        obstacle_node,
        nav2_commander_node,
        telemetry_node,
    ])
