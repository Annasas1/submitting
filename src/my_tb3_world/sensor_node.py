#!/usr/bin/env python3
import rclpy
from rclpy.node import Node
from std_msgs.msg import String
import json
import random

class SensorNode(Node):

    def __init__(self):
        super().__init__('sensor_node')

        # Known plant locations — match these with grid_node's grid
        self.plant_locations = {
            (3, 4):  'plant_01',
            (3, 8):  'plant_02',
            (7, 4):  'plant_03',
            (7, 8):  'plant_04',
            (12, 4): 'plant_05',
            (12, 8): 'plant_06',
            (15, 4): 'plant_07',
            (15, 8): 'plant_08',
        }

        # Publisher — sends measurements to plant_monitor
        self.measurement_pub = self.create_publisher(
            String, '/plant/measurement', 10)

        # Subscriber — listens for robot position from navigation_node
        self.position_sub = self.create_subscription(
            String, '/robot/position', self.position_callback, 10)

        # Subscriber — receives corrections from plant_monitor
        self.correction_sub = self.create_subscription(
            String, '/twin/correction_cmd', self.correction_callback, 10)

        self.get_logger().info('Sensor node started — waiting for robot position')

    def position_callback(self, msg):
        data = json.loads(msg.data)
        row = data['row']
        col = data['col']
        current_tile = (row, col)

        # Check if robot is at a plant tile
        if current_tile in self.plant_locations:
            plant_id = self.plant_locations[current_tile]
            self.get_logger().info(f'Robot at plant tile {current_tile} — taking measurement')
            self.take_measurement(plant_id, row, col)
        else:
            self.get_logger().info(f'Robot at tile {current_tile} — no plant here')

    def take_measurement(self, plant_id, row, col):
        temp = round(random.uniform(18.0, 26.0), 1)

        data = {
            'plant_id': plant_id,
            'temp': temp,
            'row': row,
            'col': col
        }
        msg = String()
        msg.data = json.dumps(data)
        self.measurement_pub.publish(msg)

        self.get_logger().info(f'Plant {plant_id} at ({row},{col}): {temp}°C')
        return temp

    def correction_callback(self, msg):
        data = json.loads(msg.data)
        self.get_logger().info(
            f'Correction received for {data["plant_id"]}: '
            f'{data["correction"]} temp '
            f'(current: {data["current_temp"]}°C, '
            f'optimal: {data["optimal_temp"]}°C)')

def main(args=None):
    rclpy.init(args=args)
    node = SensorNode()
    rclpy.spin(node)
    rclpy.shutdown()

if __name__ == '__main__':
    main()