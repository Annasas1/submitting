#!/usr/bin/env python3
import os
from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch_ros.actions import PushRosNamespace
from launch.actions import IncludeLaunchDescription
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration
from launch.actions import AppendEnvironmentVariable
from launch_ros.actions import SetRemap
from launch_ros.actions import Node


def generate_launch_description():
    # Get paths to needed packages
    launch_file_dir = os.path.join(get_package_share_directory('turtlebot3_gazebo'), 'launch')
    ros_gz_sim_share = get_package_share_directory('ros_gz_sim')
    my_pkg_share = get_package_share_directory('my_tb3_world')

    # Set launch arguments. Set initial position of robot
    use_sim_time = LaunchConfiguration('use_sim_time', default='true')
    x_pose = LaunchConfiguration('x_pose', default='0.0')
    y_pose = LaunchConfiguration('y_pose', default='0.0')

    # path to the 3d model world file
    world = os.path.join(my_pkg_share, 'worlds', 'new_world.world')

    # Add TurtleBot3 models to Gazebo search path
    set_env_vars_resources = AppendEnvironmentVariable('GZ_SIM_RESOURCE_PATH', os.path.join(
        get_package_share_directory('turtlebot3_gazebo'),
        'models'))

    # Launch Gazebo server with custom world
    gzserver_cmd = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(os.path.join(ros_gz_sim_share, 'launch', 'gz_sim.launch.py')),
        launch_arguments={
            'gz_args': f'-r -s -v2 {world}',
            'on_exit_shutdown': 'true'
        }.items()
    )

    # Launch Gazebo client
    gzclient_cmd = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(os.path.join(ros_gz_sim_share, 'launch', 'gz_sim.launch.py')),
        launch_arguments={
            'gz_args': '-g -v2',
            'on_exit_shutdown': 'true'
        }.items()
    )

    robot_state_publisher_cmd = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(os.path.join(launch_file_dir, 'robot_state_publisher.launch.py')),
        launch_arguments={'use_sim_time': use_sim_time}.items()
    )

    spawn_turtlebot_cmd = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(os.path.join(launch_file_dir, 'spawn_turtlebot3.launch.py')),
        launch_arguments={'x_pose': x_pose, 'y_pose': y_pose}.items()
    )

    # ── Service bridge for set_pose ──────────────────────────────────────────
    # CONFIRMED WORKING (tested manually): set_pose is a SERVICE, not a topic,
    # and requires this explicit parameter_bridge declaration with @ syntax.
    # Kept as a standalone Node (NOT inside the /sim namespace push below) so
    # it stays reachable at plain /world/default/set_pose, matching what
    # twin_sync_node.py expects.
    set_pose_bridge = Node(
        package='ros_gz_bridge',
        executable='parameter_bridge',
        name='set_pose_bridge',
        arguments=[
            '/world/default/set_pose@ros_gz_interfaces/srv/SetEntityPose'
        ],
        output='screen'
    )

    ld = LaunchDescription()

    # Service bridge added BEFORE the namespace push so it is NOT affected
    # by PushRosNamespace('sim') below.
    ld.add_action(set_pose_bridge)

    namspace = PushRosNamespace('sim')

    # Add the commands to the launch description
    ld.add_action(namspace)

    ld.add_action(SetRemap(src='/tf', dst='/sim/tf'))
    ld.add_action(SetRemap(src='/tf_static', dst='/sim/tf_static'))

    ld.add_action(gzserver_cmd)
    ld.add_action(gzclient_cmd)
    ld.add_action(spawn_turtlebot_cmd)
    ld.add_action(robot_state_publisher_cmd)
    ld.add_action(set_env_vars_resources)

    return ld
