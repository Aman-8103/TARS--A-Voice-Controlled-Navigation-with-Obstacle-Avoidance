"""Master Gazebo + TARS Monolith Robot + Voice Navigation bringup (Humble & Jazzy)."""

import os
from ament_index_python.packages import (
    PackageNotFoundError,
    get_package_share_directory,
)
from launch import LaunchDescription
from launch.actions import (
    AppendEnvironmentVariable,
    DeclareLaunchArgument,
    IncludeLaunchDescription,
)
from launch.conditions import IfCondition
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration, PythonExpression
from launch_ros.actions import Node


def _has_package(name: str) -> bool:
    try:
        get_package_share_directory(name)
        return True
    except PackageNotFoundError:
        return False


def generate_launch_description():
    tars_pkg = get_package_share_directory('tars_voice_nav')

    use_gazebo_classic = _has_package('gazebo_ros')
    is_jazzy = os.environ.get('ROS_DISTRO', '').lower() == 'jazzy' or not use_gazebo_classic

    default_classic_world = os.path.join(tars_pkg, 'worlds', 'tars_arena.world')
    default_jazzy_world = os.path.join(tars_pkg, 'worlds', 'tars_wards.sdf')
    default_wards_map = os.path.join(tars_pkg, 'maps', 'tars_wards.yaml')
    default_rviz = os.path.join(tars_pkg, 'rviz', 'tars_navigation.rviz')
    tars_sdf_path = os.path.join(tars_pkg, 'models', 'tars_robot', 'model.sdf')
    tars_urdf_path = os.path.join(tars_pkg, 'urdf', 'tars_robot.urdf')
    tars_bridge_yaml = os.path.join(tars_pkg, 'config', 'tars_gz_bridge.yaml')

    use_sim_time_arg = DeclareLaunchArgument(
        'use_sim_time',
        default_value='true',
        description='Use simulation clock',
    )
    use_mic_arg = DeclareLaunchArgument(
        'use_mic',
        default_value='true',
        description='Enable microphone Vosk input (set false to use voice_cli)',
    )
    world_arg = DeclareLaunchArgument(
        'world',
        default_value=default_jazzy_world if is_jazzy else default_classic_world,
        description='Full path to Gazebo world file (.sdf for Jazzy, .world for Humble)',
    )
    x_pose_arg = DeclareLaunchArgument(
        'x_pose', default_value='-2.7' if is_jazzy else '0.0'
    )
    y_pose_arg = DeclareLaunchArgument(
        'y_pose', default_value='-3.2' if is_jazzy else '0.0'
    )
    launch_rviz_arg = DeclareLaunchArgument(
        'launch_rviz',
        default_value='true',
        description='Launch RViz2 with TARS visualization config',
    )
    launch_nav2_arg = DeclareLaunchArgument(
        'launch_nav2',
        default_value='false',
        description='Also launch Nav2 stack',
    )

    use_sim_time = LaunchConfiguration('use_sim_time')
    use_mic = LaunchConfiguration('use_mic')
    world = LaunchConfiguration('world')
    x_pose = LaunchConfiguration('x_pose')
    y_pose = LaunchConfiguration('y_pose')
    launch_rviz = LaunchConfiguration('launch_rviz')
    launch_nav2 = LaunchConfiguration('launch_nav2')

    actions = [
        use_sim_time_arg,
        use_mic_arg,
        world_arg,
        x_pose_arg,
        y_pose_arg,
        launch_rviz_arg,
        launch_nav2_arg,
    ]

    if use_gazebo_classic and not is_jazzy:
        tb3_gazebo_pkg = get_package_share_directory('turtlebot3_gazebo')
        gazebo_ros_pkg = get_package_share_directory('gazebo_ros')
        actions.extend([
            IncludeLaunchDescription(
                PythonLaunchDescriptionSource(
                    os.path.join(gazebo_ros_pkg, 'launch', 'gzserver.launch.py')
                ),
                launch_arguments={'world': world}.items(),
            ),
            IncludeLaunchDescription(
                PythonLaunchDescriptionSource(
                    os.path.join(gazebo_ros_pkg, 'launch', 'gzclient.launch.py')
                ),
            ),
            IncludeLaunchDescription(
                PythonLaunchDescriptionSource(
                    os.path.join(
                        tb3_gazebo_pkg, 'launch', 'robot_state_publisher.launch.py'
                    )
                ),
                launch_arguments={'use_sim_time': use_sim_time}.items(),
            ),
            IncludeLaunchDescription(
                PythonLaunchDescriptionSource(
                    os.path.join(
                        tb3_gazebo_pkg, 'launch', 'spawn_turtlebot3.launch.py'
                    )
                ),
                launch_arguments={'x_pose': x_pose, 'y_pose': y_pose}.items(),
            ),
        ])
    else:
        # ROS 2 Jazzy + Gazebo Harmonic: launch custom 9-ward SDF world + TARS Monolith Robot
        ros_gz_sim_pkg = get_package_share_directory('ros_gz_sim')
        with open(tars_urdf_path, 'r', encoding='utf-8') as f:
            tars_urdf_xml = f.read()

        actions.extend([
            AppendEnvironmentVariable(
                'GZ_SIM_RESOURCE_PATH',
                os.path.join(tars_pkg, 'models'),
            ),
            IncludeLaunchDescription(
                PythonLaunchDescriptionSource(
                    os.path.join(ros_gz_sim_pkg, 'launch', 'gz_sim.launch.py')
                ),
                launch_arguments={
                    'gz_args': ['-r -v2 ', world],
                    'on_exit_shutdown': 'true',
                }.items(),
            ),
            Node(
                package='robot_state_publisher',
                executable='robot_state_publisher',
                name='robot_state_publisher',
                parameters=[
                    {
                        'robot_description': tars_urdf_xml,
                        'use_sim_time': use_sim_time,
                    }
                ],
                output='screen',
            ),
            Node(
                package='ros_gz_sim',
                executable='create',
                name='spawn_tars_robot',
                arguments=[
                    '-file', tars_sdf_path,
                    '-name', 'tars_robot',
                    '-x', x_pose,
                    '-y', y_pose,
                    '-z', '0.005',
                ],
                output='screen',
            ),
            Node(
                package='ros_gz_bridge',
                executable='parameter_bridge',
                name='tars_gz_bridge',
                parameters=[
                    {
                        'config_file': tars_bridge_yaml,
                        'use_sim_time': use_sim_time,
                    }
                ],
                output='screen',
            ),
        ])

    actions.append(
        IncludeLaunchDescription(
            PythonLaunchDescriptionSource(
                os.path.join(tars_pkg, 'launch', 'tars_nodes_only.launch.py')
            ),
            launch_arguments={
                'use_sim_time': use_sim_time,
                'use_mic': use_mic,
            }.items(),
        )
    )

    actions.append(
        IncludeLaunchDescription(
            PythonLaunchDescriptionSource(
                os.path.join(tars_pkg, 'launch', 'tars_nav2.launch.py')
            ),
            condition=IfCondition(launch_nav2),
            launch_arguments={
                'use_sim_time': use_sim_time,
                'map': default_wards_map if is_jazzy else os.path.join(tars_pkg, 'maps', 'tars_arena.yaml'),
                'nav2_params_file': os.path.join(tars_pkg, 'config', 'nav2_params.yaml'),
                'launch_rviz': launch_rviz,
            }.items(),
        )
    )

    actions.append(
        Node(
            package='rviz2',
            executable='rviz2',
            name='rviz2',
            arguments=['-d', default_rviz],
            parameters=[{'use_sim_time': use_sim_time}],
            condition=IfCondition(
                PythonExpression(["'", launch_rviz, "' == 'true' and '", launch_nav2, "' == 'false'"])
            ),
            output='screen',
        )
    )

    return LaunchDescription(actions)
