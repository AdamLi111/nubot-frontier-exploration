"""
Explore and map the environment by driving to the nearest frontier.

Frontiers are the boundaries between known free space and unknown space in the map.
Whenever the robot is not already driving somewhere, the node sends Nav2 a goal at the
nearest frontier that the robot fits at. Each goal is tried only once, so frontiers near
earlier goals are skipped. Exploration is finished when no such frontiers are left.

PUBLISHERS:
  + frontiers (visualization_msgs/Marker) - The frontier cells that can be explored

SUBSCRIBERS:
  + map (nav_msgs/OccupancyGrid) - The map from SLAM, used to find the frontiers
  + global_costmap/costmap (nav_msgs/OccupancyGrid) - The Nav2 global costmap, used to
    check that the robot fits at a goal

ACTION CLIENTS:
  + navigate_to_pose (nav2_msgs/action/NavigateToPose) - Drives the robot to a frontier

TRANSFORMS:
  + map -> base_link - The position of the robot in the map

Parameters:
  + frequency (double) - How often to look for frontiers (Hz)
  + min_frontier_size (double) - Frontiers shorter than this are ignored (m)
  + max_goal_cost (int) - The highest global costmap cost (0 to 100) allowed at a goal
  + visited_radius (double) - Frontiers within this distance of an earlier goal are
    skipped (m)

"""

import math

from action_msgs.msg import GoalStatus
from geometry_msgs.msg import Point, PoseStamped
from nav2_msgs.action import NavigateToPose
from nav_msgs.msg import MapMetaData, OccupancyGrid
from nubot_nav.frontier import (cell_to_world, find_frontier_cells,
                                group_frontier_cells, world_to_cell)
import numpy as np
from rcl_interfaces.msg import ParameterDescriptor
import rclpy
from rclpy.action import ActionClient
from rclpy.executors import ExternalShutdownException
from rclpy.node import Node
from rclpy.qos import DurabilityPolicy, QoSProfile
from rclpy.task import Future
from rclpy.time import Time
from tf2_ros import Buffer, TransformException, TransformListener
from visualization_msgs.msg import Marker


class Explore(Node):
    """Explore the environment by sending Nav2 goals at frontiers."""

    ROBOT_FRAME = 'base_link'

    def __init__(self) -> None:
        """Declare the parameters and create the ROS interfaces."""
        super().__init__('explore')
        self.frequency = self.declare_parameter(
            'frequency', 1.0,
            ParameterDescriptor(description='How often to look for frontiers (Hz)')).value
        self.min_frontier_size = self.declare_parameter(
            'min_frontier_size', 1.0,
            ParameterDescriptor(description='Frontiers shorter than this are ignored (m)')).value
        self.max_goal_cost = self.declare_parameter(
            'max_goal_cost', 50,
            ParameterDescriptor(
                description='The highest global costmap cost (0 to 100) allowed at a goal')).value
        self.visited_radius = self.declare_parameter(
            'visited_radius', 1.0,
            ParameterDescriptor(
                description='Frontiers within this distance of an earlier goal are skipped (m)')
        ).value

        self.map: OccupancyGrid | None = None
        self.costmap: OccupancyGrid | None = None
        self.navigating = False
        self.visited: list[tuple[float, float]] = []

        latched = QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL)
        self.create_subscription(OccupancyGrid, 'map', self.map_callback, latched)
        self.create_subscription(
            OccupancyGrid, 'global_costmap/costmap', self.costmap_callback, latched)
        self.frontier_pub = self.create_publisher(Marker, 'frontiers', 10)
        self.nav_client = ActionClient(self, NavigateToPose, 'navigate_to_pose')
        self.tf_buffer = Buffer()
        self.tf_listener = TransformListener(self.tf_buffer, self)
        self.create_timer(1.0 / self.frequency, self.timer_callback)

    def map_callback(self, msg: OccupancyGrid) -> None:
        """
        Store the latest map.

        Args:
            msg: The map from SLAM.

        """
        self.map = msg

    def costmap_callback(self, msg: OccupancyGrid) -> None:
        """
        Store the latest global costmap.

        Args:
            msg: The Nav2 global costmap.

        """
        self.costmap = msg

    def timer_callback(self) -> None:
        """Publish the frontiers and send the robot to the nearest one if it is idle."""
        if self.map is None or self.costmap is None:
            return
        frontiers = self.find_frontiers(self.map)
        self.publish_frontiers(frontiers, self.map)
        if self.navigating:
            return
        if not self.nav_client.server_is_ready():
            self.get_logger().info('Waiting for Nav2', throttle_duration_sec=5.0)
            return
        robot = self.robot_position(self.map.header.frame_id)
        if robot is None:
            return

        goals = [self.frontier_goal(frontier, self.map.info, self.costmap)
                 for frontier in frontiers]
        reachable = [goal for goal in goals if goal is not None]
        if not reachable:
            self.get_logger().info('No reachable frontiers', throttle_duration_sec=10.0)
            return
        nearest = min(reachable, key=lambda goal: math.dist(goal, robot))
        self.send_goal(nearest, robot, self.map.header.frame_id)

    def find_frontiers(self, grid_msg: OccupancyGrid) -> list[list[tuple[int, int]]]:
        """
        Find the frontiers of the map that are long enough to explore.

        Args:
            grid_msg: The map.

        Returns:
            The frontiers, each a list of (row, col) cells of the map.

        """
        info = grid_msg.info
        grid = np.array(grid_msg.data, dtype=np.int8).reshape(info.height, info.width)
        min_cells = self.min_frontier_size / info.resolution
        frontiers = group_frontier_cells(find_frontier_cells(grid))
        return [frontier for frontier in frontiers if len(frontier) >= min_cells]

    def frontier_goal(self, frontier: list[tuple[int, int]], map_info: MapMetaData,
                      costmap: OccupancyGrid) -> tuple[float, float] | None:
        """
        Choose where to send the robot to explore a frontier.

        The goal is the frontier cell closest to the center of the frontier where the
        robot fits and that is not near an earlier goal.

        Args:
            frontier: The (row, col) cells of the frontier in the map.
            map_info: Size, resolution, and origin of the map.
            costmap: The Nav2 global costmap.

        Returns:
            The (x, y) goal in the map frame, or None if no cell of the frontier works.

        """
        center = np.mean(frontier, axis=0)
        for row, col in sorted(frontier, key=lambda cell: math.dist(cell, center)):
            x, y = cell_to_world(row, col, map_info)
            if self.robot_fits(x, y, costmap) and not self.near_visited(x, y):
                return x, y
        return None

    def robot_fits(self, x: float, y: float, costmap: OccupancyGrid) -> bool:
        """
        Check whether the robot can be centered at a position without hitting anything.

        Args:
            x: x coordinate of the position in the map frame.
            y: y coordinate of the position in the map frame.
            costmap: The Nav2 global costmap.

        Returns:
            True if the costmap cost at the position is known and at most max_goal_cost.

        """
        cell = world_to_cell(x, y, costmap.info)
        if cell is None:
            return False
        row, col = cell
        cost = costmap.data[row * costmap.info.width + col]
        return 0 <= cost <= self.max_goal_cost

    def near_visited(self, x: float, y: float) -> bool:
        """
        Check whether a position is near a goal that the robot already tried.

        Args:
            x: x coordinate of the position in the map frame.
            y: y coordinate of the position in the map frame.

        Returns:
            True if the position is within visited_radius of an earlier goal.

        """
        return any(math.dist((x, y), goal) < self.visited_radius for goal in self.visited)

    def robot_position(self, frame: str) -> tuple[float, float] | None:
        """
        Look up the position of the robot.

        Args:
            frame: The frame to find the robot in.

        Returns:
            The (x, y) position of the robot, or None if the transform is not available.

        """
        try:
            transform = self.tf_buffer.lookup_transform(frame, self.ROBOT_FRAME, Time())
        except TransformException as error:
            self.get_logger().warning(f'Cannot find the robot: {error}',
                                      throttle_duration_sec=5.0)
            return None
        return transform.transform.translation.x, transform.transform.translation.y

    def send_goal(self, goal: tuple[float, float], robot: tuple[float, float],
                  frame: str) -> None:
        """
        Send Nav2 a goal at a frontier.

        The goal faces away from the robot so that the robot does not turn in place
        once it gets there.

        Args:
            goal: The (x, y) position of the goal.
            robot: The (x, y) position of the robot.
            frame: The frame of both positions.

        """
        pose = PoseStamped()
        pose.header.frame_id = frame
        pose.header.stamp = self.get_clock().now().to_msg()
        pose.pose.position.x, pose.pose.position.y = goal
        yaw = math.atan2(goal[1] - robot[1], goal[0] - robot[0])
        pose.pose.orientation.z = math.sin(yaw / 2)
        pose.pose.orientation.w = math.cos(yaw / 2)

        self.navigating = True
        self.visited.append(goal)
        self.get_logger().info(f'Driving to the frontier at ({goal[0]:.2f}, {goal[1]:.2f})')
        future = self.nav_client.send_goal_async(NavigateToPose.Goal(pose=pose))
        future.add_done_callback(self.goal_response_callback)

    def goal_response_callback(self, future: Future) -> None:
        """
        Wait for the result of an accepted goal, or try again later if it was rejected.

        Args:
            future: The response of Nav2 to the goal.

        """
        goal_handle = future.result()
        if goal_handle is None or not goal_handle.accepted:
            self.get_logger().warning('Nav2 rejected the goal, trying again')
            # the rejected goal was never tried
            self.visited.pop()
            self.navigating = False
            return
        goal_handle.get_result_async().add_done_callback(self.result_callback)

    def result_callback(self, future: Future) -> None:
        """
        Log the result of a goal and let the timer pick the next one.

        Args:
            future: The result of the goal.

        """
        result = future.result()
        if result is not None and result.status == GoalStatus.STATUS_SUCCEEDED:
            self.get_logger().info('Reached the frontier')
        else:
            self.get_logger().warning('Could not reach the frontier, skipping it')
        self.navigating = False

    def publish_frontiers(self, frontiers: list[list[tuple[int, int]]],
                          grid_msg: OccupancyGrid) -> None:
        """
        Publish the cells of the frontiers as points for rviz.

        Args:
            frontiers: The frontiers, each a list of (row, col) cells of the map.
            grid_msg: The map.

        """
        marker = Marker()
        marker.header.frame_id = grid_msg.header.frame_id
        marker.header.stamp = self.get_clock().now().to_msg()
        marker.ns = 'frontiers'
        marker.type = Marker.POINTS
        marker.pose.orientation.w = 1.0
        marker.scale.x = grid_msg.info.resolution
        marker.scale.y = grid_msg.info.resolution
        marker.color.g = 1.0
        marker.color.a = 1.0
        for frontier in frontiers:
            for row, col in frontier:
                x, y = cell_to_world(row, col, grid_msg.info)
                marker.points.append(Point(x=x, y=y))
        self.frontier_pub.publish(marker)


def main(args: list[str] | None = None) -> None:
    """Run the explore node."""
    try:
        with rclpy.init(args=args):
            rclpy.spin(Explore())
    except (KeyboardInterrupt, ExternalShutdownException):
        pass
