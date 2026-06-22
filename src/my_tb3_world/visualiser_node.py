#!/usr/bin/env python3
import rclpy
from rclpy.node import Node
from visualization_msgs.msg import Marker, MarkerArray
from std_msgs.msg import String
import json

class VisualiserNode(Node):
    def __init__(self):
        super().__init__('visualiser')

        self.marker_pub = self.create_publisher(
            MarkerArray, '/plant_markers', 10)

        self.create_subscription(
            String, '/twin/state', self.on_state, 10)

        self.create_subscription(
            String, '/current_target',
            lambda msg: setattr(self, 'current_plant', msg.data), 10)

        # plant positions in map coordinates
        self.plant_positions = {
            'plant_01': ( 0.125,  0.125),
            'plant_02': ( 1.125,  0.125),
            'plant_03': ( 0.125, -0.875),
            'plant_04': ( 1.125, -0.875),
            'plant_05': ( 0.125, -2.125),
            'plant_06': ( 1.125, -2.125),
            'plant_07': ( 0.125, -2.875),
            'plant_08': ( 1.125, -2.875),
        }

        # docking station position — must match navigation_node
        # tile (9, 6) → x = -1.0 + 6*0.25 + 0.125 = 0.625
        #               y =  1.0 - 9*0.25 - 0.125 = -1.375
        self.dock_position = (0.625, -1.375)

        self.visited_plants = set()
        self.current_plant = None

        self.create_timer(1.0, self.publish_markers)
        self.get_logger().info('Visualiser node active')

    def on_state(self, msg):
        try:
            data = json.loads(msg.data)
            if data.get('plant_measurements'):
                self.visited_plants = set(
                    data['plant_measurements'].keys())
        except Exception:
            pass

    def publish_markers(self):
        marker_array = MarkerArray()

        # ── PLANT MARKERS ────────────────────────
        for i, (plant_id, (x, y)) in enumerate(
                self.plant_positions.items()):

            marker = Marker()
            marker.header.frame_id = 'map'
            marker.header.stamp = self.get_clock().now().to_msg()
            marker.ns = 'plants'
            marker.id = i
            marker.type = Marker.CUBE
            marker.action = Marker.ADD

            marker.pose.position.x = x
            marker.pose.position.y = y
            marker.pose.position.z = 0.15
            marker.pose.orientation.w = 1.0

            marker.scale.x = 0.2
            marker.scale.y = 0.2
            marker.scale.z = 0.3

            if plant_id == self.current_plant:
                # BLUE = currently visiting
                marker.color.r = 0.0
                marker.color.g = 0.0
                marker.color.b = 1.0
                marker.color.a = 1.0
            elif plant_id in self.visited_plants:
                # GREEN = visited
                marker.color.r = 0.0
                marker.color.g = 1.0
                marker.color.b = 0.0
                marker.color.a = 1.0
            else:
                # RED = not visited
                marker.color.r = 1.0
                marker.color.g = 0.0
                marker.color.b = 0.0
                marker.color.a = 1.0

            marker_array.markers.append(marker)

        # ── DOCK MARKER ──────────────────────────
        dock_marker = Marker()
        dock_marker.header.frame_id = 'map'
        dock_marker.header.stamp = self.get_clock().now().to_msg()
        dock_marker.ns = 'dock'
        dock_marker.id = 99
        dock_marker.type = Marker.CYLINDER
        dock_marker.action = Marker.ADD

        dock_marker.pose.position.x = self.dock_position[0]
        dock_marker.pose.position.y = self.dock_position[1]
        dock_marker.pose.position.z = 0.1
        dock_marker.pose.orientation.w = 1.0

        dock_marker.scale.x = 0.3
        dock_marker.scale.y = 0.3
        dock_marker.scale.z = 0.2

        if self.current_plant == 'dock':
            # YELLOW = robot currently going to dock
            dock_marker.color.r = 1.0
            dock_marker.color.g = 1.0
            dock_marker.color.b = 0.0
            dock_marker.color.a = 1.0
        else:
            # ORANGE = dock idle (visible on white background!)
            dock_marker.color.r = 1.0
            dock_marker.color.g = 0.5
            dock_marker.color.b = 0.0
            dock_marker.color.a = 1.0

        marker_array.markers.append(dock_marker)

        self.marker_pub.publish(marker_array)

def main(args=None):
    rclpy.init(args=args)
    node = VisualiserNode()
    rclpy.spin(node)
    node.destroy_node()
    rclpy.shutdown()

if __name__ == '__main__':
    main()