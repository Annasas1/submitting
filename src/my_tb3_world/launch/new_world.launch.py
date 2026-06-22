#!/usr/bin/env python3
import os
from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import IncludeLaunchDescription, TimerAction
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration
from launch.actions import AppendEnvironmentVariable
from launch_ros.actions import Node

def generate_launch_description():
    launch_file_dir = os.path.join(
        get_package_share_directory('turtlebot3_gazebo'), 'launch')
    ros_gz_sim_share = get_package_share_directory('ros_gz_sim')
    my_pkg_share = get_package_share_directory('my_tb3_world')

    use_sim_time = LaunchConfiguration('use_sim_time', default='true')
    x_pose = LaunchConfiguration('x_pose', default='0.0')
    y_pose = LaunchConfiguration('y_pose', default='0.0')

    world = os.path.join(my_pkg_share, 'worlds', 'new_world.world')

    set_env_vars_resources = AppendEnvironmentVariable(
        'GZ_SIM_RESOURCE_PATH',
        os.path.join(
            get_package_share_directory('turtlebot3_gazebo'), 'models'))

    gzserver_cmd = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(
            os.path.join(ros_gz_sim_share, 'launch', 'gz_sim.launch.py')),
        launch_arguments={
            'gz_args': f'-r -s -v2 {world}',
            'on_exit_shutdown': 'true'
        }.items()
    )

    gzclient_cmd = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(
            os.path.join(ros_gz_sim_share, 'launch', 'gz_sim.launch.py')),
        launch_arguments={
            'gz_args': '-g -v2',
            'on_exit_shutdown': 'true'
        }.items()
    )

    robot_state_publisher_cmd = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(
            os.path.join(launch_file_dir,
                'robot_state_publisher.launch.py')),
        launch_arguments={'use_sim_time': use_sim_time}.items()
    )

    spawn_turtlebot_cmd = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(
            os.path.join(launch_file_dir, 'spawn_turtlebot3.launch.py')),
        launch_arguments={'x_pose': x_pose, 'y_pose': y_pose}.items()
    )

    bridge = Node(
        package='ros_gz_bridge',
        executable='parameter_bridge',
        arguments=[
            '/cmd_vel@geometry_msgs/msg/TwistStamped[gz.msgs.Twist',
            '/scan@sensor_msgs/msg/LaserScan]gz.msgs.LaserScan',
            '/odom@nav_msgs/msg/Odometry]gz.msgs.Odometry',
            '/clock@rosgraph_msgs/msg/Clock]gz.msgs.Clock',
        ],
        output='screen'
    )

    grid_node = Node(
        package='my_tb3_world',
        executable='grid_node.py',
        name='grid_node',
        output='screen'
    )

    mux_node = Node(
        package='my_tb3_world',
        executable='mux.py',
        name='mux',
        output='screen'
    )

    twin_core_node = Node(
        package='my_tb3_world',
        executable='twin_core.py',
        name='twin_core',
        output='screen'
    )

    sensor_node = Node(
        package='my_tb3_world',
        executable='sensor_node.py',
        name='sensor_node',
        output='screen'
    )

    plant_monitor_node = Node(
        package='my_tb3_world',
        executable='plant_monitor.py',
        name='plant_monitor',
        output='screen'
    )

    visualiser_node = Node(
        package='my_tb3_world',
        executable='visualiser_node.py',
        name='visualiser',
        output='screen'
    )

    navigation_node = Node(
        package='my_tb3_world',
        executable='navigation_node.py',
        name='navigation_node',
        output='screen'
    )

    ld = LaunchDescription()

    # Gazebo first
    ld.add_action(set_env_vars_resources)
    ld.add_action(gzserver_cmd)
    ld.add_action(gzclient_cmd)
    ld.add_action(robot_state_publisher_cmd)
    ld.add_action(spawn_turtlebot_cmd)
    ld.add_action(bridge)

    # Your nodes after 3 seconds
    ld.add_action(TimerAction(period=3.0, actions=[grid_node]))
    ld.add_action(TimerAction(period=3.0, actions=[mux_node]))
    ld.add_action(TimerAction(period=3.0, actions=[twin_core_node]))
    ld.add_action(TimerAction(period=3.0, actions=[sensor_node]))
    ld.add_action(TimerAction(period=3.0, actions=[plant_monitor_node]))
    ld.add_action(TimerAction(period=3.0, actions=[visualiser_node]))

    # Navigation last after 8 seconds
    ld.add_action(TimerAction(period=8.0, actions=[navigation_node]))

    return ld