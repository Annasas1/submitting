#!/usr/bin/env python3
import rclpy
from rclpy.node import Node
from sensor_msgs.msg import BatteryState
from std_msgs.msg import Bool

class BatteryNode(Node):
    def __init__(self):
        super().__init__('battery_node')
        
        self.battery_pub = self.create_publisher(BatteryState, '/battery_state', 10)
        
        # Listens to the ARRIVAL-confirmed signal from navigation_node, not
        # /current_target (which says 'dock' the instant the robot starts
        # heading there that caused "CHARGING" to show while still en
        # route, before actually reaching the dock).
        self.create_subscription(Bool, '/robot/at_dock', self.at_dock_callback, 10)
        
        self.percentage = 1.0  # 100%
        self.at_dock = False
        
        self.create_timer(30.0, self.update_and_publish)

    def at_dock_callback(self, msg):
        self.at_dock = msg.data

    def update_and_publish(self):
        if self.at_dock:
            self.percentage = min(1.0, self.percentage + 0.01)
        else:
            self.percentage = max(0.0, self.percentage - 0.01)

        msg = BatteryState()
        msg.percentage = self.percentage
        msg.present = True
        self.battery_pub.publish(msg)
        
        bar = int(self.percentage * 20)
        bar_str = '█' * bar + '░' * (20 - bar)
        status = 'CHARGING' if self.at_dock else 'DRAINING'
        self.get_logger().info(
            f'Battery: [{bar_str}] {self.percentage*100:.1f}% [{status}]')

def main(args=None):
    rclpy.init(args=args)
    rclpy.spin(BatteryNode())

if __name__ == '__main__':
    main()