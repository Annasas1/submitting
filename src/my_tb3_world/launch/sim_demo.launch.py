#!/usr/bin/env python3
"""
sim_demo.launch.py
==================
Full simulation demo — use this for home testing in Gazebo.

Starts everything in one command:
  - Gazebo world + TurtleBot3 spawn
  - All digital twin nodes
  - Rosbridge (dashboard WebSocket on port 9090)
  - Navigation node (last)

Launch order:
  Terminal 1 — This file first (Gazebo must start before Nav2):
    ros2 launch my_tb3_world sim_demo.launch.py

  Wait until Gazebo is fully loaded and robot is visible in the Gazebo window.

  Terminal 2 — Then launch Nav2:
    ros2 launch turtlebot3_navigation2 navigation2.launch.py \\
      use_sim_time:=true \\
      map:=/ws/src/my_tb3_world/maps/map.yaml

  Wait for Nav2 "Lifecycle Manager: Managed nodes are active",
  then set the 2D Pose Estimate in RViz to (0,0) pointing right.

  Terminal 3 — Open dashboard:
    Open dashboard.html in a browser (no server needed, just open the file)
"""

import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import AppendEnvironmentVariable, IncludeLaunchDescription, TimerAction
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration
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

    # ── Gazebo ────────────────────────────────────────────────────────────────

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
            os.path.join(launch_file_dir, 'robot_state_publisher.launch.py')),
        launch_arguments={'use_sim_time': use_sim_time}.items()
    )

    spawn_turtlebot_cmd = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(
            os.path.join(launch_file_dir, 'spawn_turtlebot3.launch.py')),
        launch_arguments={'x_pose': x_pose, 'y_pose': y_pose}.items()
    )

    # ── Your nodes ────────────────────────────────────────────────────────────

    grid_node = Node(
        package='my_tb3_world',
        executable='grid_node.py',
        name='grid_node',
        output='screen',
        parameters=[{'use_sim_time': True}]
    )

    twin_core_node = Node(
        package='my_tb3_world',
        executable='twin_core.py',
        name='twin_core',
        output='screen',
        parameters=[{'use_sim_time': True}]
    )

    sensor_node = Node(
        package='my_tb3_world',
        executable='sensor_node.py',
        name='sensor_node',
        output='screen',
        parameters=[{'use_sim_time': True}]
    )

    plant_monitor_node = Node(
        package='my_tb3_world',
        executable='plant_monitor.py',
        name='plant_monitor',
        output='screen',
        parameters=[{'use_sim_time': True}]
    )

    humidity_sensor_node = Node(
        package='my_tb3_world',
        executable='humidity_sensor.py',
        name='humidity_sensor_node',
        output='screen',
        parameters=[{'use_sim_time': True}]
    )

    humidity_monitor_node = Node(
        package='my_tb3_world',
        executable='humidity_monitor.py',
        name='humidity_monitor',
        output='screen',
        parameters=[{'use_sim_time': True}]
    )

    visualiser_node = Node(
        package='my_tb3_world',
        executable='visualiser_node.py',
        name='visualiser',
        output='screen',
        parameters=[{'use_sim_time': True}]
    )

    battery_node = Node(
        package='my_tb3_world',
        executable='battery_node.py',
        name='battery_node',
        output='screen',
        parameters=[{'use_sim_time': True}]
    )

    navigation_node = Node(
        package='my_tb3_world',
        executable='navigation_node.py',
        name='navigation_node',
        output='screen',
        parameters=[{'use_sim_time': True}]
    )

    # ── Rosbridge — WebSocket server for dashboard ────────────────────────────
    rosbridge_node = Node(
        package='rosbridge_server',
        executable='rosbridge_websocket',
        name='rosbridge_websocket',
        output='screen',
        parameters=[{'port': 9090}]
    )

    # ── Launch sequence ───────────────────────────────────────────────────────

    ld = LaunchDescription()

    ld.add_action(set_env_vars_resources)
    ld.add_action(gzserver_cmd)
    ld.add_action(gzclient_cmd)
    ld.add_action(robot_state_publisher_cmd)

    ld.add_action(TimerAction(period=5.0,  actions=[spawn_turtlebot_cmd]))

    ld.add_action(TimerAction(period=10.0, actions=[grid_node]))
    ld.add_action(TimerAction(period=10.0, actions=[twin_core_node]))
    ld.add_action(TimerAction(period=10.0, actions=[sensor_node]))
    ld.add_action(TimerAction(period=10.0, actions=[plant_monitor_node]))
    ld.add_action(TimerAction(period=10.0, actions=[humidity_sensor_node]))
    ld.add_action(TimerAction(period=10.0, actions=[humidity_monitor_node]))
    ld.add_action(TimerAction(period=10.0, actions=[visualiser_node]))
    ld.add_action(TimerAction(period=10.0, actions=[battery_node]))
    ld.add_action(TimerAction(period=10.0, actions=[rosbridge_node]))

    ld.add_action(TimerAction(period=15.0, actions=[navigation_node]))

    return ld