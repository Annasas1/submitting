#!/usr/bin/env python3
import rclpy
from rclpy.node import Node
from std_msgs.msg import String
import json

class HumidityMonitor(Node):

    def __init__(self):
        super().__init__('humidity_monitor')

        # Each plant's optimal humidity range (low, high) in %.
        # We have to change this if person3 named them differently!!!
        self.optimal_humidity = {
            'plant_01': (50.0, 70.0),
            'plant_02': (55.0, 75.0),
            'plant_03': (50.0, 70.0),
            'plant_04': (55.0, 75.0),
            'plant_05': (45.0, 65.0),
            'plant_06': (50.0, 70.0),
            'plant_07': (55.0, 70.0),
            'plant_08': (50.0, 72.0),
        }

        # Logs of all humidity measurements per plant
        self.plant_logs = {}

        # Subscriber —> listens for humidity measurements from humidity_sensor_node
        self.measurement_sub = self.create_subscription(
            String,
            '/plant/humidity_measurement',
            self.measurement_callback,
            10
        )

        # Publisher —> sends corrections back to humidity_sensor_node
        self.correction_pub = self.create_publisher(
            String,
            '/twin/humidity_correction_cmd',
            10
        )

        self.get_logger().info('Humidity monitor started')

    def measurement_callback(self, msg):
        # Fires every time humidity_sensor_node publishes a measurement
        data = json.loads(msg.data)

        plant_id = data['plant_id']
        humidity = data['humidity']

        # Log the measurement
        if plant_id not in self.plant_logs:
            self.plant_logs[plant_id] = []
        self.plant_logs[plant_id].append(humidity)

        self.get_logger().info(f'Received: Plant {plant_id} = {humidity}%')

        # Check if humidity is within the optimal range
        self.check_health(plant_id, humidity)

    def check_health(self, plant_id, humidity):
        if plant_id not in self.optimal_humidity:
            self.get_logger().warn(f'Unknown plant: {plant_id}')
            return

        low, high = self.optimal_humidity[plant_id]

        if humidity < low:
            # Too dry
            self.get_logger().warn(f'Plant {plant_id}: {humidity}% too low (zone: low)!')
            self.send_correction(plant_id, humidity, low, high, 'increase')
        elif humidity > high:
            # Too humid
            self.get_logger().warn(f'Plant {plant_id}: {humidity}% too high (zone: high)!')
            self.send_correction(plant_id, humidity, low, high, 'decrease')
        else:
            # Humidity is fine
            self.get_logger().info(f'Plant {plant_id}: {humidity}% healthy (zone: ok)')

    def send_correction(self, plant_id, humidity, low, high, correction):
        if correction == 'increase':
            difference = round(low - humidity, 1)
        else:
            difference = round(humidity - high, 1)

        data = {
            'plant_id': plant_id,
            'correction': correction,
            'current_humidity': humidity,
            'optimal_low': low,
            'optimal_high': high,
            'difference': difference
        }

        msg = String()
        msg.data = json.dumps(data)
        self.correction_pub.publish(msg)

        self.get_logger().info(
            f'Correction sent: {correction} humidity by {difference}% for {plant_id}')

def main(args=None):
    rclpy.init(args=args)
    node = HumidityMonitor()
    rclpy.spin(node)
    rclpy.shutdown()

if __name__ == '__main__':
    main()