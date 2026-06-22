#!/usr/bin/env python3
"""
twin_sync_node.py
==================
Mirrors the REAL robot's pose onto the Gazebo /sim visual twin.

How it works:
  - Subscribes to the real robot's /odom (default namespace — physical robot).
  - Converts that pose into the /sim world frame.
  - Calls Gazebo's set_pose service via ros_gz_bridge to teleport the
    /sim model directly to match — this avoids drift from simulating
    physics independently with cmd_vel.

Requires:
  - new_world_sim.launch.py already running (provides the /sim model).
  - ros_gz_bridge providing the /world/<world>/set_pose service bridge.

If the Gazebo model name or world name differs from the defaults below,
update WORLD_NAME and MODEL_NAME to match your actual spawn configuration
(check with `ros2 service list | grep set_pose` and `gz model --list`
 while new_world_sim.launch.py is running).
"""

import rclpy
from rclpy.node import Node
from nav_msgs.msg import Odometry
from ros_gz_interfaces.srv import SetEntityPose
from ros_gz_interfaces.msg import Entity

WORLD_NAME = 'default'
MODEL_NAME = 'burger'

#!!!!!!!!!!!!!!!!!!!!!!!!!!!!!!!!!!!!!!!!!!!!!!!!!!!!!!!!!!!!
#THIS NODE IS NO LONGER USED
#!!!!!!!!!!!!!!!!!!!!!!!!!!!!!!!!!!!!!!!!!!!!!!!!!!!!!!!!!!!!
#Here for completeness! This was our twin_synch node which sadly did not work. Alex C u can add here perhaps what u thought would be fix??

class TwinSyncNode(Node):
    def __init__(self):
        super().__init__('twin_sync_node')

        # Subscribe to the REAL robot's odometry (default namespace)
        self.create_subscription(
            Odometry, '/odom', self.on_real_odom, 10)

        # Service client to teleport the /sim model in Gazebo
        self.set_pose_client = self.create_client(
            SetEntityPose, f'/world/{WORLD_NAME}/set_pose')

        self.get_logger().info(
            'Twin sync node started — waiting for set_pose service...')

        self.service_ready = False
        self.create_timer(2.0, self.check_service)

    def check_service(self):
        if self.set_pose_client.service_is_ready():
            self.service_ready = True
            self.get_logger().info('set_pose service ready — syncing twin')
        else:
            self.get_logger().warn(
                f'Waiting for /world/{WORLD_NAME}/set_pose service...')

    def on_real_odom(self, msg: Odometry):
        if not self.service_ready:
            return

        request = SetEntityPose.Request()
        request.entity = Entity()
        request.entity.name = MODEL_NAME
        request.entity.type = Entity.MODEL

        request.pose.position.x = msg.pose.pose.position.x
        request.pose.position.y = msg.pose.pose.position.y
        request.pose.position.z = msg.pose.pose.position.z
        request.pose.orientation = msg.pose.pose.orientation

        self.set_pose_client.call_async(request)


def main(args=None):
    rclpy.init(args=args)
    node = TwinSyncNode()
    rclpy.spin(node)
    node.destroy_node()
    rclpy.shutdown()


if __name__ == '__main__':
    main()
