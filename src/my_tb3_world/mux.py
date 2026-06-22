 #!/usr/bin/env python3
import rclpy
from rclpy.node import Node
from geometry_msgs.msg import Twist
from sensor_msgs.msg import LaserScan
from std_msgs.msg import Bool

#!!!!!!!!!!!!!!!!!!!!!!!!!!!!!!!!!!!!!!!!!!!!!!!!!!!!!!!!!!!!
#THIS NODE IS NO LONGER USED
#OUR OLD SAFETY CHECk -> NOW HANDLED BY Nav2!!!
#!!!!!!!!!!!!!!!!!!!!!!!!!!!!!!!!!!!!!!!!!!!!!!!!!!!!!!!!!!!!
#Here for completeness this mux caused us issues is multiple weeks due to wrong twist command. Was giving bugs during lab -> still unsure why :(

class Mux(Node):
    def __init__(self):
        super().__init__('mux')

        self.scan_sub = self.create_subscription(
            LaserScan, '/scan', self.lidar_callback, 10)
        self.std_sub = self.create_subscription(
            Twist, '/cmd_standard', self.standard_callback, 10)

        self.publisher_ = self.create_publisher(
            Twist, '/cmd_vel', 10)
        self.obstacle_pub = self.create_publisher(
            Bool, '/obstacle/detected', 10)

        self.latest_standard_msg = Twist()
        self.last_min_distance = 100.0
        self.safe_distance = 0.25
        self.was_blocked = False

        self.get_logger().info('Mux active')

    def lidar_callback(self, msg):
        valid_ranges = [r for r in msg.ranges if r > 0.01 and r < 10.0]
        if valid_ranges:
            self.last_min_distance = min(valid_ranges)
        self.mux_check()

    def standard_callback(self, msg):
        self.latest_standard_msg = msg

    def mux_check(self):
        final_msg = Twist()

        # TWIST?!?
        # Correct fields are directly .linear.x and .angular.z
        if self.last_min_distance < self.safe_distance:
            final_msg.linear.x = 0.0
            final_msg.angular.z = 0.0
            self.get_logger().warn(
                f'Obstacle at {self.last_min_distance:.2f}m! Stopping.')
            if not self.was_blocked:
                self.was_blocked = True
                obs = Bool()
                obs.data = True
                self.obstacle_pub.publish(obs)
        else:
            final_msg.linear.x = self.latest_standard_msg.linear.x
            final_msg.angular.z = self.latest_standard_msg.angular.z
            if self.was_blocked:
                self.was_blocked = False
                obs = Bool()
                obs.data = False
                self.obstacle_pub.publish(obs)

        self.publisher_.publish(final_msg)


def main(args=None):
    rclpy.init(args=args)
    node = Mux()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        rclpy.shutdown()


if __name__ == '__main__':
    main()
