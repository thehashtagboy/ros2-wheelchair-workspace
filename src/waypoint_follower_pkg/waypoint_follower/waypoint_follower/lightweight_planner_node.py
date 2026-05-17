#!/usr/bin/env python3

import heapq
import math
from typing import Dict, List, Optional, Tuple

import rclpy
from rclpy.node import Node
from rclpy.duration import Duration

from geometry_msgs.msg import Pose, PoseArray, PoseStamped
from nav_msgs.msg import OccupancyGrid, Path

import tf2_ros
from tf_transformations import euler_from_quaternion


GridCell = Tuple[int, int]
WorldPoint = Tuple[float, float]


class LightweightPlannerNode(Node):
    """
    Lightweight A* planner for OccupancyGrid maps.

    Flow:
    - Subscribes to /map
    - Subscribes to /goal_pose
    - Gets current robot pose from TF: map -> base_link
    - Runs A* on occupancy grid
    - Simplifies path into sparse waypoints
    - Publishes waypoints to /waypoint_follower/waypoints

    This is NOT Nav2.
    It is a simple grid planner for thesis/demo use.
    """

    def __init__(self) -> None:
        super().__init__('lightweight_planner_node')

        # Frames
        self.declare_parameter('global_frame', 'map')
        self.declare_parameter('robot_frame', 'base_link')

        # Topics
        self.declare_parameter('map_topic', '/map')
        self.declare_parameter('goal_topic', '/goal_pose')
        self.declare_parameter('waypoint_output_topic', '/waypoint_follower/waypoints')

        self.declare_parameter('publish_debug_path', True)
        self.declare_parameter('debug_path_topic', '/lightweight_planner/path')

        # Map/planning settings
        self.declare_parameter('occupancy_threshold', 50)
        self.declare_parameter('treat_unknown_as_occupied', True)
        self.declare_parameter('obstacle_inflation_radius_m', 0.15)
        self.declare_parameter('allow_diagonal', True)

        # Waypoint simplification settings
        self.declare_parameter('waypoint_spacing_m', 0.50)
        self.declare_parameter('min_turn_angle_deg', 20.0)
        self.declare_parameter('max_waypoints', 30)

        # Goal validation
        self.declare_parameter('search_nearest_free_cell', True)
        self.declare_parameter('nearest_free_search_radius_m', 0.50)

        # TF lookup timeout
        self.declare_parameter('tf_lookup_timeout_sec', 0.50)

        self.global_frame = str(self.get_parameter('global_frame').value)
        self.robot_frame = str(self.get_parameter('robot_frame').value)

        self.map_topic = str(self.get_parameter('map_topic').value)
        self.goal_topic = str(self.get_parameter('goal_topic').value)
        self.waypoint_output_topic = str(
            self.get_parameter('waypoint_output_topic').value
        )

        self.publish_debug_path = bool(self.get_parameter('publish_debug_path').value)
        self.debug_path_topic = str(self.get_parameter('debug_path_topic').value)

        self.occupancy_threshold = int(self.get_parameter('occupancy_threshold').value)
        self.treat_unknown_as_occupied = bool(
            self.get_parameter('treat_unknown_as_occupied').value
        )
        self.obstacle_inflation_radius_m = float(
            self.get_parameter('obstacle_inflation_radius_m').value
        )
        self.allow_diagonal = bool(self.get_parameter('allow_diagonal').value)

        self.waypoint_spacing_m = float(self.get_parameter('waypoint_spacing_m').value)
        self.min_turn_angle_deg = float(self.get_parameter('min_turn_angle_deg').value)
        self.max_waypoints = int(self.get_parameter('max_waypoints').value)

        self.search_nearest_free_cell = bool(
            self.get_parameter('search_nearest_free_cell').value
        )
        self.nearest_free_search_radius_m = float(
            self.get_parameter('nearest_free_search_radius_m').value
        )

        self.tf_lookup_timeout_sec = float(
            self.get_parameter('tf_lookup_timeout_sec').value
        )

        self.map_msg: Optional[OccupancyGrid] = None
        self.blocked_grid: Optional[List[bool]] = None

        # TF
        self.tf_buffer = tf2_ros.Buffer()
        self.tf_listener = tf2_ros.TransformListener(self.tf_buffer, self)

        # ROS I/O
        self.map_sub = self.create_subscription(
            OccupancyGrid,
            self.map_topic,
            self.map_callback,
            10
        )

        self.goal_sub = self.create_subscription(
            PoseStamped,
            self.goal_topic,
            self.goal_callback,
            10
        )

        self.waypoint_pub = self.create_publisher(
            PoseArray,
            self.waypoint_output_topic,
            10
        )

        self.debug_path_pub = self.create_publisher(
            Path,
            self.debug_path_topic,
            10
        )

        self.get_logger().info('Lightweight planner started.')
        self.get_logger().info(f'Map topic: {self.map_topic}')
        self.get_logger().info(f'Goal topic: {self.goal_topic}')
        self.get_logger().info(f'Waypoint output: {self.waypoint_output_topic}')
        self.get_logger().info(f'TF pose source: {self.global_frame} -> {self.robot_frame}')
        self.get_logger().info(
            f'Inflation radius: {self.obstacle_inflation_radius_m:.2f} m, '
            f'unknown occupied: {self.treat_unknown_as_occupied}'
        )
        self.get_logger().info(
            f'Waypoint spacing: {self.waypoint_spacing_m:.2f} m, '
            f'min turn angle: {self.min_turn_angle_deg:.1f} deg'
        )

    def map_callback(self, msg: OccupancyGrid) -> None:
        """
        Process the map once.

        In localization mode, /map is usually static.
        Rebuilding the inflated obstacle grid repeatedly can be CPU-heavy,
        so this callback ignores later map messages after the first valid one.
        """
        if self.map_msg is not None and self.blocked_grid is not None:
            return

        self.map_msg = msg
        self.blocked_grid = self.build_blocked_grid(msg)

        self.get_logger().info(
            f'Map received and processed once: {msg.info.width}x{msg.info.height}, '
            f'resolution={msg.info.resolution:.3f} m/cell'
        )

    def goal_callback(self, msg: PoseStamped) -> None:
        if self.map_msg is None or self.blocked_grid is None:
            self.get_logger().warn('No map yet. Cannot plan.')
            return

        robot_pose = self.get_robot_pose()
        if robot_pose is None:
            self.get_logger().warn('No robot pose from TF. Cannot plan.')
            return

        start_x, start_y, _ = robot_pose
        goal_x = float(msg.pose.position.x)
        goal_y = float(msg.pose.position.y)

        self.get_logger().info(
            f'Planning from ({start_x:.2f}, {start_y:.2f}) '
            f'to ({goal_x:.2f}, {goal_y:.2f})'
        )

        start_cell = self.world_to_grid(start_x, start_y)
        goal_cell = self.world_to_grid(goal_x, goal_y)

        if start_cell is None:
            self.get_logger().warn('Start pose is outside the map.')
            return

        if goal_cell is None:
            self.get_logger().warn('Goal pose is outside the map.')
            return

        if self.is_blocked(start_cell):
            self.get_logger().warn('Start cell is blocked. Trying nearest free cell.')
            start_cell = self.find_nearest_free_cell(start_cell)
            if start_cell is None:
                self.get_logger().error('No nearby free start cell found.')
                return

        if self.is_blocked(goal_cell):
            self.get_logger().warn('Goal cell is blocked. Trying nearest free cell.')
            goal_cell = self.find_nearest_free_cell(goal_cell)
            if goal_cell is None:
                self.get_logger().error('No nearby free goal cell found.')
                return

        path_cells = self.astar(start_cell, goal_cell)

        if not path_cells:
            self.get_logger().error('No path found.')
            return

        dense_world_path = [self.grid_to_world(cell[0], cell[1]) for cell in path_cells]
        waypoints = self.simplify_path(dense_world_path)

        if not waypoints:
            self.get_logger().error('Path found but waypoint simplification failed.')
            return

        self.publish_waypoints(waypoints)
        self.publish_debug_path_msg(dense_world_path)

        self.get_logger().info(
            f'Path found: {len(path_cells)} grid cells, '
            f'{len(waypoints)} waypoint(s).'
        )

        for i, (x, y) in enumerate(waypoints):
            self.get_logger().info(f'  waypoint[{i}] x={x:.2f}, y={y:.2f}')

    def get_robot_pose(self) -> Optional[Tuple[float, float, float]]:
        try:
            transform = self.tf_buffer.lookup_transform(
                self.global_frame,
                self.robot_frame,
                rclpy.time.Time(),
                timeout=Duration(seconds=self.tf_lookup_timeout_sec)
            )

            x = float(transform.transform.translation.x)
            y = float(transform.transform.translation.y)

            q = transform.transform.rotation
            quat = [q.x, q.y, q.z, q.w]
            _, _, yaw = euler_from_quaternion(quat)

            return x, y, yaw

        except Exception as exc:
            self.get_logger().warn(
                f'Could not get TF {self.global_frame}->{self.robot_frame}: {exc}'
            )
            return None

    def build_blocked_grid(self, msg: OccupancyGrid) -> List[bool]:
        width = msg.info.width
        height = msg.info.height
        resolution = msg.info.resolution

        raw_blocked = [False] * (width * height)

        for idx, value in enumerate(msg.data):
            if value < 0:
                raw_blocked[idx] = self.treat_unknown_as_occupied
            elif value >= self.occupancy_threshold:
                raw_blocked[idx] = True

        inflation_cells = max(
            0,
            int(math.ceil(self.obstacle_inflation_radius_m / resolution))
        )

        if inflation_cells <= 0:
            return raw_blocked

        inflated = raw_blocked[:]

        occupied_cells: List[GridCell] = []
        for y in range(height):
            for x in range(width):
                if raw_blocked[self.index(x, y, width)]:
                    occupied_cells.append((x, y))

        for ox, oy in occupied_cells:
            for dy in range(-inflation_cells, inflation_cells + 1):
                for dx in range(-inflation_cells, inflation_cells + 1):
                    nx = ox + dx
                    ny = oy + dy

                    if not self.in_bounds(nx, ny, width, height):
                        continue

                    dist = math.hypot(dx, dy) * resolution
                    if dist <= self.obstacle_inflation_radius_m:
                        inflated[self.index(nx, ny, width)] = True

        return inflated

    def astar(self, start: GridCell, goal: GridCell) -> List[GridCell]:
        open_heap: List[Tuple[float, GridCell]] = []
        heapq.heappush(open_heap, (0.0, start))

        came_from: Dict[GridCell, Optional[GridCell]] = {start: None}
        g_score: Dict[GridCell, float] = {start: 0.0}

        while open_heap:
            _, current = heapq.heappop(open_heap)

            if current == goal:
                return self.reconstruct_path(came_from, current)

            for neighbor, step_cost in self.get_neighbors(current):
                if self.is_blocked(neighbor):
                    continue

                tentative_g = g_score[current] + step_cost

                if neighbor not in g_score or tentative_g < g_score[neighbor]:
                    g_score[neighbor] = tentative_g
                    f_score = tentative_g + self.heuristic(neighbor, goal)
                    came_from[neighbor] = current
                    heapq.heappush(open_heap, (f_score, neighbor))

        return []

    def get_neighbors(self, cell: GridCell) -> List[Tuple[GridCell, float]]:
        assert self.map_msg is not None

        x, y = cell
        width = self.map_msg.info.width
        height = self.map_msg.info.height

        if self.allow_diagonal:
            candidates = [
                (-1, 0, 1.0),
                (1, 0, 1.0),
                (0, -1, 1.0),
                (0, 1, 1.0),
                (-1, -1, math.sqrt(2.0)),
                (-1, 1, math.sqrt(2.0)),
                (1, -1, math.sqrt(2.0)),
                (1, 1, math.sqrt(2.0)),
            ]
        else:
            candidates = [
                (-1, 0, 1.0),
                (1, 0, 1.0),
                (0, -1, 1.0),
                (0, 1, 1.0),
            ]

        neighbors: List[Tuple[GridCell, float]] = []

        for dx, dy, cost in candidates:
            nx = x + dx
            ny = y + dy

            if self.in_bounds(nx, ny, width, height):
                neighbors.append(((nx, ny), cost))

        return neighbors

    def reconstruct_path(
        self,
        came_from: Dict[GridCell, Optional[GridCell]],
        current: GridCell
    ) -> List[GridCell]:
        path = [current]

        while came_from[current] is not None:
            current = came_from[current]
            path.append(current)

        path.reverse()
        return path

    def simplify_path(self, dense_path: List[WorldPoint]) -> List[WorldPoint]:
        if len(dense_path) <= 2:
            return dense_path

        waypoints: List[WorldPoint] = []

        # Skip the exact current robot position.
        last_added = dense_path[0]
        previous_heading: Optional[float] = None

        for i in range(1, len(dense_path) - 1):
            prev_pt = dense_path[i - 1]
            curr_pt = dense_path[i]
            next_pt = dense_path[i + 1]

            heading_now = math.atan2(
                next_pt[1] - curr_pt[1],
                next_pt[0] - curr_pt[0]
            )

            distance_from_last = math.hypot(
                curr_pt[0] - last_added[0],
                curr_pt[1] - last_added[1]
            )

            should_add = False

            # Add waypoint if far enough from last waypoint.
            if distance_from_last >= self.waypoint_spacing_m:
                should_add = True

            # Add waypoint at turn points.
            if previous_heading is not None:
                heading_change = abs(
                    self.normalize_angle(heading_now - previous_heading)
                )
                if math.degrees(heading_change) >= self.min_turn_angle_deg:
                    should_add = True

            if should_add:
                waypoints.append(curr_pt)
                last_added = curr_pt

            previous_heading = heading_now

            if len(waypoints) >= self.max_waypoints - 1:
                break

        # Always add final goal.
        waypoints.append(dense_path[-1])

        return waypoints

    def publish_waypoints(self, waypoints: List[WorldPoint]) -> None:
        msg = PoseArray()
        msg.header.stamp = self.get_clock().now().to_msg()
        msg.header.frame_id = self.global_frame

        for x, y in waypoints:
            pose = Pose()
            pose.position.x = float(x)
            pose.position.y = float(y)
            pose.position.z = 0.0
            pose.orientation.w = 1.0
            msg.poses.append(pose)

        self.waypoint_pub.publish(msg)

    def publish_debug_path_msg(self, path: List[WorldPoint]) -> None:
        if not self.publish_debug_path:
            return

        msg = Path()
        msg.header.stamp = self.get_clock().now().to_msg()
        msg.header.frame_id = self.global_frame

        for x, y in path:
            pose = PoseStamped()
            pose.header = msg.header
            pose.pose.position.x = float(x)
            pose.pose.position.y = float(y)
            pose.pose.position.z = 0.0
            pose.pose.orientation.w = 1.0
            msg.poses.append(pose)

        self.debug_path_pub.publish(msg)

    def world_to_grid(self, wx: float, wy: float) -> Optional[GridCell]:
        assert self.map_msg is not None

        info = self.map_msg.info
        origin_x = info.origin.position.x
        origin_y = info.origin.position.y
        resolution = info.resolution

        gx = int((wx - origin_x) / resolution)
        gy = int((wy - origin_y) / resolution)

        if not self.in_bounds(gx, gy, info.width, info.height):
            return None

        return gx, gy

    def grid_to_world(self, gx: int, gy: int) -> WorldPoint:
        assert self.map_msg is not None

        info = self.map_msg.info
        origin_x = info.origin.position.x
        origin_y = info.origin.position.y
        resolution = info.resolution

        wx = origin_x + (gx + 0.5) * resolution
        wy = origin_y + (gy + 0.5) * resolution

        return wx, wy

    def find_nearest_free_cell(self, cell: GridCell) -> Optional[GridCell]:
        if not self.search_nearest_free_cell:
            return None

        assert self.map_msg is not None

        width = self.map_msg.info.width
        height = self.map_msg.info.height
        resolution = self.map_msg.info.resolution

        max_radius_cells = int(
            math.ceil(self.nearest_free_search_radius_m / resolution)
        )

        cx, cy = cell

        best_cell: Optional[GridCell] = None
        best_dist = float('inf')

        for radius in range(1, max_radius_cells + 1):
            for dy in range(-radius, radius + 1):
                for dx in range(-radius, radius + 1):
                    nx = cx + dx
                    ny = cy + dy

                    if not self.in_bounds(nx, ny, width, height):
                        continue

                    candidate = (nx, ny)

                    if self.is_blocked(candidate):
                        continue

                    dist = math.hypot(dx, dy)

                    if dist < best_dist:
                        best_dist = dist
                        best_cell = candidate

            if best_cell is not None:
                return best_cell

        return None

    def is_blocked(self, cell: GridCell) -> bool:
        assert self.map_msg is not None
        assert self.blocked_grid is not None

        x, y = cell
        width = self.map_msg.info.width
        idx = self.index(x, y, width)

        return self.blocked_grid[idx]

    @staticmethod
    def heuristic(a: GridCell, b: GridCell) -> float:
        return math.hypot(a[0] - b[0], a[1] - b[1])

    @staticmethod
    def index(x: int, y: int, width: int) -> int:
        return y * width + x

    @staticmethod
    def in_bounds(x: int, y: int, width: int, height: int) -> bool:
        return 0 <= x < width and 0 <= y < height

    @staticmethod
    def normalize_angle(angle: float) -> float:
        while angle > math.pi:
            angle -= 2.0 * math.pi
        while angle < -math.pi:
            angle += 2.0 * math.pi
        return angle


def main(args=None) -> None:
    rclpy.init(args=args)
    node = LightweightPlannerNode()

    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        rclpy.shutdown()


if __name__ == '__main__':
    main()
