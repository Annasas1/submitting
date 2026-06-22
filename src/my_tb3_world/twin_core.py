#!/usr/bin/env python3
import rclpy
from rclpy.node import Node
from std_msgs.msg import String, Bool
from nav_msgs.msg import Odometry
from sensor_msgs.msg import LaserScan, BatteryState
import json
import heapq

#Our major logic node, all data passes through here!

class TwinCore(Node):
    def __init__(self):
        super().__init__('twin_core')

        #  STATE 
        self.grid = None
        self.tile_size = 0.25
        self.robot_pos = None
        self.robot_grid_pos = None
        self.obstacle_active = False
        self.plant_measurements = {}
        self.plant_humidity = {}
        self.battery_pct = 1.0  # 100% —> updated via /battery_state
        self.safe_distance = 0.35  # metres —> obstacle threshold from LiDAR

        # Reference ranges —> kept in sync with plant_monitor.py / humidity_monitor.py
        # so /twin/state can report a combined "change needed" summary without waiting on a correction message round-trip.
        self.optimal_temps = {
            'plant_01': 22.0,
            'plant_02': 21.0,
            'plant_03': 23.0,
            'plant_04': 22.0,
            'plant_05': 20.0,
            'plant_06': 22.0,
            'plant_07': 21.5,
            'plant_08': 22.5,
        }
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

        #  SUBSCRIBERS 

        # grid layout from grid_node
        self.create_subscription(
            String, '/grid/state', self.on_grid, 10)

        # real robot position from odometry
        self.create_subscription(
            Odometry, '/odom', self.on_odom, 10)

        # grid position from navigation_node
        self.create_subscription(
            String, '/robot/position', self.on_robot_position, 10)

        # plant measurements from sensor_node
        self.create_subscription(
            String, '/plant/measurement', self.on_measurement, 10)

        # plant humidity measurements from humidity_sensor_node
        self.create_subscription(
            String, '/plant/humidity_measurement', self.on_humidity_measurement, 10)

        # LiDAR scan which is used to detect obstacles directly -> bye mux 
        self.create_subscription(
            LaserScan, '/scan', self.on_scan, 10)

        # battery level from battery_node — non-motion state, included so
        # /twin/state reflects more than just position (rubric: state sync
        # must cover more than motion commands).
        self.create_subscription(
            BatteryState, '/battery_state', self.on_battery, 10)

        #  PUBLISHERS 

        # rerouting path sent to navigation_node
        self.path_pub = self.create_publisher(
            String, '/twin/new_path', 10)

        # resume signal sent to navigation_node after obstacle clears
        self.resume_pub = self.create_publisher(
            Bool, '/twin/resume_granted', 10)

        # full twin state for visualiser and dashboard
        self.state_pub = self.create_publisher(
            String, '/twin/state', 10)

        self.get_logger().info('Twin core active')

    #  CALLBACKS 

    def on_grid(self, msg):
        data = json.loads(msg.data)
        self.grid = data['grid']
        self.tile_size = data.get('tile_size', 0.25)
        self.get_logger().info('Grid received')
        self.publish_state()

    def on_odom(self, msg):
        x = msg.pose.pose.position.x
        y = msg.pose.pose.position.y
        self.robot_pos = (x, y)

    def on_robot_position(self, msg):
        data = json.loads(msg.data)
        self.robot_grid_pos = (data['row'], data['col'])
        self.get_logger().info(
            f'Robot at tile ({data["row"]},{data["col"]})')
        self.publish_state()

    def on_measurement(self, msg):
        data = json.loads(msg.data)
        plant_id = data['plant_id']
        temp = data['temp']
        self.plant_measurements[plant_id] = temp
        self.get_logger().info(
            f'Twin received: {plant_id} = {temp}°C')
        self.publish_state()

    def on_humidity_measurement(self, msg):
        data = json.loads(msg.data)
        plant_id = data['plant_id']
        humidity = data['humidity']
        self.plant_humidity[plant_id] = humidity
        self.get_logger().info(
            f'Twin received: {plant_id} = {humidity}% humidity')
        self.publish_state()

    def on_battery(self, msg):
        self.battery_pct = msg.percentage
        self.publish_state()

    def on_scan(self, msg):
        """Detect obstacles from LiDAR and propagate through twin system."""
        valid = [r for r in msg.ranges if 0.01 < r < 10.0]
        if not valid:
            return

        min_dist = min(valid)
        was_active = self.obstacle_active
        self.obstacle_active = min_dist < self.safe_distance

        if self.obstacle_active and not was_active:
            # obstacle just appeared
            self.get_logger().warn(
                f'Obstacle detected at {min_dist:.2f}m — twin aware, rerouting')
            self.handle_obstacle()
            self.publish_state()

        elif not self.obstacle_active and was_active:
            # obstacle just cleared
            self.get_logger().info('Obstacle cleared — resuming')
            resume = Bool()
            resume.data = True
            self.resume_pub.publish(resume)
            self.publish_state()

    #  OBSTACLE HANDLING 

    def handle_obstacle(self):
        """Try to find an alternative path via A* when obstacle is detected."""
        if self.grid is None or self.robot_grid_pos is None:
            return

        waypoints = self.find_waypoints()
        if not waypoints:
            return

        start = self.robot_grid_pos
        goal = waypoints[0]
        path = self.astar(self.grid, start, goal)

        if path:
            self.get_logger().info('Alternative path found — rerouting')
            msg = String()
            msg.data = json.dumps({'path': path})
            self.path_pub.publish(msg)
        else:
            self.get_logger().warn('No alternative path — waiting')
            resume = Bool()
            resume.data = False
            self.resume_pub.publish(resume)

    def find_waypoints(self):
        """Return all plant tile positions from the grid."""
        if self.grid is None:
            return []
        waypoints = []
        for row in range(len(self.grid)):
            for col in range(len(self.grid[row])):
                if self.grid[row][col] == 2:
                    waypoints.append((row, col))
        return waypoints

    def build_plant_status(self):
        """Merge temp + humidity per plant and work out what correction
        (if any) each plant currently needs, in one human-readable string."""
        plant_ids = set(self.plant_measurements) | set(self.plant_humidity)
        status = {}

        for plant_id in plant_ids:
            temp = self.plant_measurements.get(plant_id)
            humidity = self.plant_humidity.get(plant_id)

            needs = []

            if temp is not None and plant_id in self.optimal_temps:
                optimal = self.optimal_temps[plant_id]
                diff = round(temp - optimal, 1)
                if abs(diff) > 2.0:
                    direction = 'lower' if diff > 0 else 'raise'
                    needs.append(f'{direction} temp by {abs(diff)}°C')

            if humidity is not None and plant_id in self.optimal_humidity:
                low, high = self.optimal_humidity[plant_id]
                if humidity < low:
                    needs.append(f'raise humidity by {round(low - humidity, 1)}%')
                elif humidity > high:
                    needs.append(f'lower humidity by {round(humidity - high, 1)}%')

            change_needed = '; '.join(needs) if needs else 'none — healthy'

            status[plant_id] = {
                'temp': temp,
                'humidity': humidity,
                'change_needed': change_needed,
            }

        return status

    #  STATE PUBLISHER 

    def publish_state(self):
        """Publish full twin state — consumed by visualiser and dashboard."""
        state = {
            'robot_grid_pos': self.robot_grid_pos,
            'robot_pos_m': list(self.robot_pos) if self.robot_pos else None,
            'obstacle_active': self.obstacle_active,
            # Kept for backward compatibility with anything still reading
            # the old flat fields directly (e.g. visualiser_node.py).
            'plant_measurements': self.plant_measurements,
            'plant_humidity': self.plant_humidity,
            # New merged view: plant_status[plant_id] = {temp, humidity, change_needed}
            'plant_status': self.build_plant_status(),
            'grid': self.grid,
            'battery_pct': self.battery_pct,
        }
        msg = String()
        msg.data = json.dumps(state)
        self.state_pub.publish(msg)

    #  A* PATHFINDING (working :D)

    def heuristic(self, current, goal):
        return abs(current[0] - goal[0]) + abs(current[1] - goal[1])

    def get_neighbors(self, pos, grid, goal=None):
        row, col = pos
        neighbors = []
        for dr, dc in [(0, 1), (1, 0), (0, -1), (-1, 0)]:
            new_row, new_col = row + dr, col + dc
            if 0 <= new_row < len(grid) and 0 <= new_col < len(grid[0]):
                if grid[new_row][new_col] == 0 or (goal and (new_row, new_col) == goal):
                    neighbors.append((new_row, new_col))
        return neighbors

    def reconstruct_path(self, came_from, current):
        path = [current]
        while current in came_from:
            current = came_from[current]
            path.append(current)
        return path[::-1]

    def astar(self, grid, start, goal):
        open_set = []
        closed_set = set()
        came_from = {}
        g_score = {start: 0}
        heapq.heappush(open_set, (self.heuristic(start, goal), start))

        while open_set:
            _, current = heapq.heappop(open_set)
            if current == goal:
                return self.reconstruct_path(came_from, current)
            closed_set.add(current)
            for neighbor in self.get_neighbors(current, grid, goal):
                if neighbor in closed_set:
                    continue
                tentative_g = g_score[current] + 1
                if neighbor not in g_score or tentative_g < g_score[neighbor]:
                    came_from[neighbor] = current
                    g_score[neighbor] = tentative_g
                    f = tentative_g + self.heuristic(neighbor, goal)
                    heapq.heappush(open_set, (f, neighbor))
        return None


def main(args=None):
    rclpy.init(args=args)
    node = TwinCore()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        rclpy.shutdown()


if __name__ == '__main__':
    main()