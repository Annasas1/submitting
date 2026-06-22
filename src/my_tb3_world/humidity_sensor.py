#!/usr/bin/env python3
#humidity sensor node
import rclpy
from rclpy.node import Node
from std_msgs.msg import String
import json
import random

class HumiditySensorNode(Node):

    def __init__(self):
        super().__init__('humidity_sensor_node')

        # Known plant locations when changing grid these need to change too!!!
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

        # Publisher —> sends humidity measurements to humidity_monitor
        self.measurement_pub = self.create_publisher(
            String, '/plant/humidity_measurement', 10)

        # Subscriber —> listens for robot position from navigation_node
        self.position_sub = self.create_subscription(
            String, '/robot/position', self.position_callback, 10)

        # Subscriber —> receives corrections from humidity_monitor
        self.correction_sub = self.create_subscription(
            String, '/twin/humidity_correction_cmd', self.correction_callback, 10)

        self.get_logger().info('Humidity sensor node started — waiting for robot position')

    def position_callback(self, msg):
        data = json.loads(msg.data)
        row = data['row']
        col = data['col']
        current_tile = (row, col)

        # Check if robot is at a plant tile
        if current_tile in self.plant_locations:
            plant_id = self.plant_locations[current_tile]
            self.get_logger().info(f'Robot at plant tile {current_tile} — taking humidity measurement')
            self.take_measurement(plant_id, row, col)
        else:
            self.get_logger().info(f'Robot at tile {current_tile} — no plant here')

    def take_measurement(self, plant_id, row, col):
        humidity = round(random.uniform(30.0, 90.0), 1)

        data = {
            'plant_id': plant_id,
            'humidity': humidity,
            'row': row,
            'col': col
        }
        msg = String()
        msg.data = json.dumps(data)
        self.measurement_pub.publish(msg)

        self.get_logger().info(f'Plant {plant_id} at ({row},{col}): {humidity}%')
        return humidity

    def correction_callback(self, msg):
        data = json.loads(msg.data)
        self.get_logger().info(
            f'Correction received for {data["plant_id"]}: '
            f'{data["correction"]} humidity '
            f'(current: {data["current_humidity"]}%, '
            f'optimal range: {data["optimal_low"]}–{data["optimal_high"]}%)')

def main(args=None):
    rclpy.init(args=args)
    node = HumiditySensorNode()
    rclpy.spin(node)
    rclpy.shutdown()

if __name__ == '__main__':
    main()