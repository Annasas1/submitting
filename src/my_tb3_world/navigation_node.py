#!/usr/bin/env python3
import rclpy
from rclpy.node import Node
from nav2_msgs.action import NavigateToPose
from rclpy.action import ActionClient
from geometry_msgs.msg import PoseStamped
from std_msgs.msg import String, Bool
from my_tb3_world.srv import GetGrid
import json

class NavigationNode(Node):
    def __init__(self):
        super().__init__('navigation_node')

        self.grid_origin_x = -1.0
        self.grid_origin_y = 1.0

        self.nav2_client = ActionClient(
            self, NavigateToPose, 'navigate_to_pose')

        self.pos_pub = self.create_publisher(
            String, '/robot/position', 10)

        self.target_pub = self.create_publisher(
            String, '/current_target', 10)

        # Separate from /current_target ('dock' = heading there, an intent signal). This one only fires on actual arrival, so battery_node
        # and the dashboard don't show "CHARGING" while still en route-> bug fixed! :) 
        self.at_dock_pub = self.create_publisher(
            Bool, '/robot/at_dock', 10)

        self.round_pub = self.create_publisher(
            String, '/navigation/round', 10)

        self.grid_client = self.create_client(
            GetGrid, '/grid/get_grid')

        self.tile_size = 0.25
        self.grid = None
        self.waypoints = []
        self.current_waypoint_index = 0
        self.navigating = False
        self.started = False
        self.current_goal_handle = None  # track active goal for cancellation

        # route tracking
        self.current_round = 1
        self.total_rounds = 2
        self.waiting_to_restart = False
        self.restart_timer = None
        # Set True when docking after the LAST round —> on_dock_reached uses
        # this to publish 'mission done' instead of starting another round.
        self.final_dock = False
        # Set True once the final dock is reached -> stops route_step from
        # re-triggering go_to_final_dock() every 0.5s forever (infinite loop bug)
        self.mission_done = False
        # Plant tile (row, col) queued via dashboard while parked at the
        # dock between rounds — applied once start_next_round() rebuilds
        # self.waypoints for the new round. None if nothing was queued.
        self.pending_next_round_priority = None

        self.dock_row = 9
        self.dock_col = 6

        # Tile ->  plant_id lookup — must match sensor_node.py exactly
        # This is the ground truth mapping used for /current_target 
        self.tile_to_plant = {
            (3,  4): 'plant_01',
            (3,  8): 'plant_02',
            (7,  4): 'plant_03',
            (7,  8): 'plant_04',
            (12, 4): 'plant_05',
            (12, 8): 'plant_06',
            (15, 4): 'plant_07',
            (15, 8): 'plant_08',
        }

        # Set when a dashboard priority cancel is in-flight.
        # Prevents on_goal_reached for the old goal from advancing the index
        # even if Nav2 reports STATUS_SUCCEEDED before the cancel lands.
        self.priority_reroute_active = False

        #  Dashboard subscription !!
        self.create_subscription(
            String, '/dashboard/priority_target', self.on_dashboard_command, 10)

        self.get_logger().info('Nav2 navigation node started')
        self.get_logger().info('Waiting for Nav2...')
        self.nav2_client.wait_for_server()
        self.get_logger().info('Nav2 ready — getting grid...')

        self.create_timer(2.0, self.startup)

    def startup(self):
        if self.started:
            return
        self.started = True
        request = GetGrid.Request()
        future = self.grid_client.call_async(request)
        future.add_done_callback(self.on_grid_received)

    def on_grid_received(self, future):
        response = future.result()
        self.grid = json.loads(response.grid_data)
        self.tile_size = response.tile_size
        self.get_logger().info('Grid received — finding waypoints')

        for row in range(len(self.grid)):
            for col in range(len(self.grid[row])):
                if self.grid[row][col] == 2:
                    self.waypoints.append((row, col))

        self.get_logger().info(
            f'Found {len(self.waypoints)} plants: {self.waypoints}')
        self.get_logger().info('Starting round 1!')
        round_msg = String()
        round_msg.data = '1'
        self.round_pub.publish(round_msg)

        self.create_timer(0.5, self.route_step)

    def route_step(self):
        if self.mission_done:
            return
        if self.navigating:
            return
        if self.waiting_to_restart:
            return

        if self.current_waypoint_index >= len(self.waypoints):
            self.get_logger().info(
                f'Round {self.current_round} complete!')

            if self.current_round < self.total_rounds:
                self.get_logger().info('Going to docking station...')
                self.go_to_dock()
            else:
                self.get_logger().info(
                    'All rounds complete! Heading to dock to finish...')
                self.go_to_final_dock()
            return

        row, col = self.waypoints[self.current_waypoint_index]
        self.go_to_tile(row, col)

    def go_to_final_dock(self):
        """Same navigation as go_to_dock(), but flagged so arrival ends the
        mission instead of starting another round."""
        self.final_dock = True
        self.go_to_dock()

    def go_to_dock(self):
        self.navigating = True
        self.waiting_to_restart = True

        x = self.grid_origin_x + \
            (self.dock_col * self.tile_size) + self.tile_size / 2
        y = self.grid_origin_y - \
            (self.dock_row * self.tile_size) - self.tile_size / 2

        self.get_logger().info(
            f'Navigating to dock at ({self.dock_row},{self.dock_col})'
            f' = ({x:.2f},{y:.2f})m')

        msg = String()
        msg.data = 'dock'
        self.target_pub.publish(msg)

        # Heading toward dock now, not there yet —> make sure charging state is off until arrival actually confirmed below.
        at_dock_msg = Bool()
        at_dock_msg.data = False
        self.at_dock_pub.publish(at_dock_msg)

        goal = NavigateToPose.Goal()
        goal.pose = PoseStamped()
        goal.pose.header.frame_id = 'map'
        goal.pose.header.stamp = self.get_clock().now().to_msg()
        goal.pose.pose.position.x = x
        goal.pose.pose.position.y = y
        goal.pose.pose.position.z = 0.0
        goal.pose.pose.orientation.w = 1.0

        future = self.nav2_client.send_goal_async(goal)
        future.add_done_callback(self.on_dock_accepted)

    def on_dock_accepted(self, future):
        goal_handle = future.result()
        if not goal_handle.accepted:
            self.get_logger().warn('Dock goal rejected — retrying')
            self.navigating = False
            self.waiting_to_restart = False
            return
        self.current_goal_handle = goal_handle
        result_future = goal_handle.get_result_async()
        result_future.add_done_callback(self.on_dock_reached)

    def on_dock_reached(self, future):
        self.get_logger().info(
            'Reached docking station! Waiting 10 seconds...')
        self.navigating = False
        self.current_goal_handle = None

        at_dock_msg = Bool()
        at_dock_msg.data = True
        self.at_dock_pub.publish(at_dock_msg)

        if self.final_dock:
            self.get_logger().info('All rounds complete! Mission done!')
            self.waiting_to_restart = False
            self.mission_done = True
            msg = String()
            msg.data = 'none'
            self.target_pub.publish(msg)
            return

        self.create_timer(10.0, self.start_next_round)

    def start_next_round(self):
        if not self.waiting_to_restart:
            return
        self.waiting_to_restart = False
        self.current_round += 1
        self.current_waypoint_index = 0
        # Reset to original grid order so round 1 priority doesn't carry over
        self.waypoints = sorted(self.waypoints, key=lambda t: (t[0], t[1]))

        # If something was queued via the dashboard while we were parked
        # at the dock, move it to the front of this round's queue now that
        # self.waypoints is fresh.
        if self.pending_next_round_priority is not None:
            tile = self.pending_next_round_priority
            self.pending_next_round_priority = None
            if tile in self.waypoints:
                self.waypoints.remove(tile)
                self.waypoints.insert(0, tile)
                self.get_logger().info(
                    f'[DASHBOARD] Applying queued priority for tile {tile}'
                    f' as first stop of round {self.current_round}')

        self.get_logger().info(
            f'Starting round {self.current_round}!')
        round_msg = String()
        round_msg.data = str(self.current_round)
        self.round_pub.publish(round_msg)

        # Leaving the dock now so we stop charging.
        at_dock_msg = Bool()
        at_dock_msg.data = False
        self.at_dock_pub.publish(at_dock_msg)

    def go_to_tile(self, row, col):
        x = self.grid_origin_x + (col * self.tile_size) + self.tile_size / 2
        y = self.grid_origin_y - (row * self.tile_size) - self.tile_size / 2

        self.get_logger().info(
            f'Round {self.current_round} — '
            f'Navigating to tile ({row},{col}) = ({x:.2f},{y:.2f})m')

        # Look up plant_id from tile coordinates NOT from waypoint index.
        # Index-based naming breaks whenever the queue is reordered.
        plant_id = self.tile_to_plant.get((row, col), f'tile_{row}_{col}')
        msg = String()
        msg.data = plant_id
        self.target_pub.publish(msg)

        goal = NavigateToPose.Goal()
        goal.pose = PoseStamped()
        goal.pose.header.frame_id = 'map'
        goal.pose.header.stamp = self.get_clock().now().to_msg()
        goal.pose.pose.position.x = x
        goal.pose.pose.position.y = y
        goal.pose.pose.position.z = 0.0
        goal.pose.pose.orientation.w = 1.0

        self.navigating = True
        future = self.nav2_client.send_goal_async(goal)
        future.add_done_callback(
            lambda f: self.on_goal_accepted(f, row, col))

    def on_goal_accepted(self, future, row, col):
        goal_handle = future.result()
        if not goal_handle.accepted:
            self.get_logger().warn(f'Goal rejected for ({row},{col})')
            self.navigating = False
            return
        self.current_goal_handle = goal_handle  # store for cancellation
        result_future = goal_handle.get_result_async()
        result_future.add_done_callback(
            lambda f: self.on_goal_reached(f, row, col))

    def on_goal_reached(self, future, row, col):
        self.current_goal_handle = None
        tile = (row, col)

        from action_msgs.msg import GoalStatus
        result = future.result()

        # If a dashboard priority reroute is active, this callback belongs to
        # the old goal that was cancelled .w Whether Nav2 reports CANCELED or
        # even STATUS_SUCCEEDED (race: success before cancel lands), we must
        # NOT advance the index the queue is already reordered and route_step
        # will start the priority plant correctly. (Bug of priorty staying the same after a run)
        if self.priority_reroute_active:
            self.get_logger().info(
                f'Goal for ({row},{col}) completed during priority reroute '
                f'(status={result.status}) — skipping index advance')
            self.priority_reroute_active = False
            self.navigating = False
            return

        if result.status != GoalStatus.STATUS_SUCCEEDED:
            self.get_logger().info(
                f'Goal for ({row},{col}) was cancelled/aborted (status={result.status}) '
                f'— not advancing index')
            self.navigating = False
            return

        self.get_logger().info(f'Reached tile ({row},{col})!')

        msg = String()
        msg.data = json.dumps({
            'row': row,
            'col': col,
            'direction': 'NORTH'
        })
        self.pos_pub.publish(msg)

        # Advance index: the tile we just completed should be at current_waypoint_index (normal case). If the queue was somehow
        # reordered after we started navigating, find and remove the tile so we don't visit it again. (Bug of priorty staying the same after a run is now fixed)
        if (self.current_waypoint_index < len(self.waypoints) and
                self.waypoints[self.current_waypoint_index] == tile):
            self.current_waypoint_index += 1
        elif tile in self.waypoints[self.current_waypoint_index:]:
            future_waypoints = self.waypoints[self.current_waypoint_index:]
            future_waypoints.remove(tile)
            self.waypoints[self.current_waypoint_index:] = future_waypoints

        plant_id = self.tile_to_plant.get(tile, f'tile_{row}_{col}')
        self.get_logger().info(
            f'Completed {plant_id} at ({row},{col}) — '
            f'waypoint index now {self.current_waypoint_index}/{len(self.waypoints)}')
        self.navigating = False

    def on_dashboard_command(self, msg):
        """Receive priority target from dashboard and reroute immediately."""
        plant_id = msg.data
        self.get_logger().info(
            f'[DASHBOARD] Priority target received: {plant_id}')

        # Special case: dashboard "Send to dock" button —> reuse existing
        # go_to_dock() logic instead of treating this as a plant id.
        if plant_id == 'dock':
            self.get_logger().info('[DASHBOARD] Manual dock command received')
            self.final_dock = False  # manual dock should never end the mission
            self.go_to_dock()
            return

        if self.grid is None:
            self.get_logger().warn('Grid not ready yet — ignoring command')
            return

        # build ordered plant list from grid
        all_plants = []
        for row in range(len(self.grid)):
            for col in range(len(self.grid[row])):
                if self.grid[row][col] == 2:
                    all_plants.append((row, col))

        # plant_01 = index 0, plant_02 = index 1, etc.
        try:
            plant_num = int(plant_id.split('_')[1]) - 1
            priority_tile = all_plants[plant_num]
        except (IndexError, ValueError):
            self.get_logger().warn(f'Unknown plant id: {plant_id}')
            return

        # GUARD: only act if this plant is still in the unvisited queue.
        # Plants already visited (index < current_waypoint_index) are ignored. Clean!
        #
        # SPECIAL CASE: while waiting_to_restart is True, the robot is
        # parked at the dock between rounds. self.waypoints still holds
        # the *previous* round's fully-visited list at this point (it only
        # gets reset inside start_next_round), so the normal "remaining"
        # check would always reject every plant here. During this window
        # we want the opposite rule: ALL plants should be selectable,
        # since none of them have been visited in the round that's about
        # to start.
        if self.waiting_to_restart:
            self.pending_next_round_priority = priority_tile
            self.get_logger().info(
                f'[DASHBOARD] {plant_id} queued as priority for the next round')
            return

        remaining = self.waypoints[self.current_waypoint_index:]
        if priority_tile not in remaining:
            self.get_logger().warn(
                f'[DASHBOARD] {plant_id} already visited or not in route — ignoring')
            return

        # Move priority tile to front of remaining queue, preserve everything else
        remaining.remove(priority_tile)
        remaining.insert(0, priority_tile)
        self.waypoints[self.current_waypoint_index:] = remaining

        # Cancel current goal so robot reroutes immediately
        if self.current_goal_handle is not None and self.navigating:
            self.get_logger().info(
                '[DASHBOARD] Cancelling current goal for priority reroute')
            self.priority_reroute_active = True   # guard on_goal_reached
            self.current_goal_handle.cancel_goal_async()
            self.navigating = False
            self.current_goal_handle = None

        self.get_logger().info(
            f'[DASHBOARD] Rerouting — {plant_id} is now next, ' +
            f'remaining: {[self.waypoints.index(t) + 1 for t in remaining if t in self.waypoints]}')


def main(args=None):
    rclpy.init(args=args)
    node = NavigationNode()
    rclpy.spin(node)
    node.destroy_node()
    rclpy.shutdown()

if __name__ == '__main__':
    main()