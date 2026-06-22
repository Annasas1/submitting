#!/usr/bin/env python3
"""
lab_demo.launch.py
==================
Physical robot demo — use this on lab day.

NO Gazebo spawn. NO bridge.
The physical robot publishes /scan and /odom natively via turtlebot3_bringup.
Gazebo runs as a visual-only twin (namespaced to /sim so it does not conflict).

Terminal order (do NOT skip steps or reorder):
──────────────────────────────────────────────
  Terminal 1 — SSH into robot (do this FIRST):
    ssh turtlebot@{IP_ADDRESS_ON_STICKER}
    export TURTLEBOT3_MODEL=burger
    ros2 launch turtlebot3_bringup robot.launch.py
    (keep this terminal open the entire session)

  Terminal 2 — Gazebo visual twin (after robot bringup is running):
    ros2 launch my_tb3_world new_world_sim.launch.py

  Terminal 3 — Nav2 (wait for "Lifecycle Manager: Managed nodes are active"):
    ros2 launch nav2_bringup bringup_launch.py \
      use_sim_time:=false \
      map:=<path_to_your_package>/maps/map.yaml

  Terminal 4 — This file (after Nav2 is fully up):
    ros2 launch my_tb3_world lab_demo.launch.py

  Terminal 5 — RViz:
    rviz2

Before launching anything:
  - cd into your workspace, then: colcon build && source install/setup.bash
    (run this in EVERY new terminal)
  - Place the robot at the map origin (where the teacher started SLAM).
  - After Nav2 is up, set the 2D Pose Estimate in RViz to (0,0) pointing +X.
  - Wait for Nav2 particles to converge before launching Terminal 4.

Gazebo sync note (Option A — full marks):
  - twin_sync_node mirrors the real robot's /odom onto the /sim Gazebo
    model via Gazebo's set_pose service. This is the NEW, UNTESTED piece.
  - If twin_sync_node fails or the set_pose service isn't found, simply
    comment out its line below — everything else (dashboard, nav, twin
    state, plant monitoring) keeps working unaffected. This preserves
    Option B (dashboard-only synchronization) as a fallback.

Shutting down the robot when done:
  - In Terminal 1: Ctrl+C, then: sudo shutdown now
  - Wait for LEDs to stop blinking before flipping the power switch.
"""

import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import TimerAction
from launch_ros.actions import Node


def generate_launch_description():

    # ── Your nodes ────────────────────────────────────────────────────────────

    grid_node = Node(
        package='my_tb3_world',
        executable='grid_node.py',
        name='grid_node',
        output='screen',
        parameters=[{'use_sim_time': False}]
    )

    twin_core_node = Node(
        package='my_tb3_world',
        executable='twin_core.py',
        name='twin_core',
        output='screen',
        parameters=[{'use_sim_time': False}]
    )

    sensor_node = Node(
        package='my_tb3_world',
        executable='sensor_node.py',
        name='sensor_node',
        output='screen',
        parameters=[{'use_sim_time': False}]
    )

    plant_monitor_node = Node(
        package='my_tb3_world',
        executable='plant_monitor.py',
        name='plant_monitor',
        output='screen',
        parameters=[{'use_sim_time': False}]
    )

    visualiser_node = Node(
        package='my_tb3_world',
        executable='visualiser_node.py',
        name='visualiser',
        output='screen',
        parameters=[{'use_sim_time': False}]
    )

    battery_node = Node(
        package='my_tb3_world',
        executable='battery_node.py',
        name='battery_node',
        output='screen',
        parameters=[{'use_sim_time': False}]
    )

    navigation_node = Node(
        package='my_tb3_world',
        executable='navigation_node.py',
        name='navigation_node',
        output='screen',
        parameters=[{'use_sim_time': False}]
    )

    rosbridge_node = Node(
        package='rosbridge_server',
        executable='rosbridge_websocket',
        name='rosbridge_websocket',
        output='screen',
        parameters=[{'port': 9090}]
    )

    # ── Option A: Gazebo twin sync (NEW — untested, verify before relying on it) ──
    # Comment out this node (and its add_action line below) to fall back to
    # Option B safely — nothing else in this file depends on it.
    twin_sync_node = Node(
        package='my_tb3_world',
        executable='twin_sync_node.py',
        name='twin_sync_node',
        output='screen',
    )

    # ── Launch sequence ───────────────────────────────────────────────────────
    # All nodes start immediately (Nav2 is already running before this file).
    # Navigation starts last after a short delay to let other nodes initialise.

    ld = LaunchDescription()

    ld.add_action(grid_node)
    ld.add_action(twin_core_node)
    ld.add_action(sensor_node)
    ld.add_action(plant_monitor_node)
    ld.add_action(visualiser_node)
    ld.add_action(battery_node)
    ld.add_action(rosbridge_node)
    ld.add_action(twin_sync_node)  # ← comment out this line to disable Option A safely

    ld.add_action(TimerAction(period=5.0, actions=[navigation_node]))

    return ld
