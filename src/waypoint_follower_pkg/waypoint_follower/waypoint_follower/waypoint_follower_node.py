#!/usr/bin/env python3

import math
import time
from typing import List, Optional, Tuple

import rclpy
from rclpy.node import Node
from rclpy.duration import Duration

from geometry_msgs.msg import Twist, PoseStamped, PoseArray
from sensor_msgs.msg import LaserScan
from std_msgs.msg import Bool

import tf2_ros
from tf_transformations import euler_from_quaternion


class WaypointFollowerNode(Node):
    """
    Constant-speed waypoint follower with smoother waypoint behavior.

    Main idea:
    - Receives one goal on /waypoint_follower/goal, or multiple waypoints on /waypoint_follower/waypoints.
    - Gets current robot pose from TF: global_frame -> robot_frame.
    - Follows waypoints using:
        - rotate in place for large heading error
        - forward + steering for medium heading error
        - forward only for small heading error
    - Does not stop at every intermediate waypoint by default.
    - Stops at the final waypoint.

    Movement:
    - forward_cmd > 0.0 means forward mode.
    - forward_cmd < 0.0 means reverse mode.

    Safety:
    - Front LiDAR obstacle blocks FORWARD movement only.
    - Reverse movement is allowed even if the front is blocked.

    Recovery:
    - If front obstacle is detected while moving forward:
        stop first -> confirm persistent blockage -> reverse -> turn -> retry same waypoint.
    """

    def __init__(self) -> None:
        super().__init__('waypoint_follower_node')

        # Parameters
        self.declare_parameter('global_frame', 'map')
        self.declare_parameter('robot_frame', 'base_link')
        self.declare_parameter('cmd_vel_topic', '/waypoint_follower/cmd_vel')

        self.declare_parameter('waypoint_array_topic', '/waypoint_follower/waypoints')
        self.declare_parameter('single_goal_topic', '/waypoint_follower/goal')
        self.declare_parameter('cancel_topic', '/waypoint_follower/cancel')

        self.declare_parameter('forward_cmd', 0.64)
        self.declare_parameter('turn_cmd', 0.45)

        self.declare_parameter('control_rate_hz', 10.0)

        # Small heading error: move straight.
        self.declare_parameter('heading_tolerance_deg', 20.0)

        # Large heading error: rotate in place.
        # Between heading_tolerance and rotate_only_threshold:
        # move forward while applying angular correction.
        self.declare_parameter('rotate_only_threshold_deg', 45.0)

        self.declare_parameter('waypoint_tolerance', 0.60)
        self.declare_parameter('final_goal_tolerance', 0.45)

        # Smoother path behavior
        self.declare_parameter('stop_at_intermediate_waypoints', False)
        self.declare_parameter('stop_pause_sec', 0.10)
        self.declare_parameter('enable_steering_while_moving', True)
        self.declare_parameter('steering_turn_fraction', 0.60)

        # TF
        self.declare_parameter('tf_lookup_timeout_sec', 0.20)

        # Scan safety
        self.declare_parameter('use_scan_safety', True)
        self.declare_parameter('scan_topic', '/scan_filtered')
        self.declare_parameter('front_stop_distance', 0.65)
        self.declare_parameter('front_fov_deg', 60.0)

        # Recovery
        self.declare_parameter('enable_recovery', True)
        self.declare_parameter('recovery_trigger_delay_sec', 1.00)
        self.declare_parameter('recovery_reverse_sec', 1.00)
        self.declare_parameter('recovery_turn_sec', 0.75)
        self.declare_parameter('recovery_turn_direction', 1.0)
        self.declare_parameter('recovery_cooldown_sec', 2.00)

        self.declare_parameter('log_every_n_cycles', 10)

        # Load parameters
        self.global_frame = str(self.get_parameter('global_frame').value)
        self.robot_frame = str(self.get_parameter('robot_frame').value)
        self.cmd_vel_topic = str(self.get_parameter('cmd_vel_topic').value)

        self.waypoint_array_topic = str(self.get_parameter('waypoint_array_topic').value)
        self.single_goal_topic = str(self.get_parameter('single_goal_topic').value)
        self.cancel_topic = str(self.get_parameter('cancel_topic').value)

        self.forward_cmd = float(self.get_parameter('forward_cmd').value)
        self.turn_cmd = float(self.get_parameter('turn_cmd').value)

        self.control_rate_hz = float(self.get_parameter('control_rate_hz').value)

        self.heading_tolerance = math.radians(
            float(self.get_parameter('heading_tolerance_deg').value)
        )
        self.rotate_only_threshold = math.radians(
            float(self.get_parameter('rotate_only_threshold_deg').value)
        )

        self.waypoint_tolerance = float(self.get_parameter('waypoint_tolerance').value)
        self.final_goal_tolerance = float(self.get_parameter('final_goal_tolerance').value)

        self.stop_at_intermediate_waypoints = bool(
            self.get_parameter('stop_at_intermediate_waypoints').value
        )
        self.stop_pause_sec = float(self.get_parameter('stop_pause_sec').value)
        self.enable_steering_while_moving = bool(
            self.get_parameter('enable_steering_while_moving').value
        )
        self.steering_turn_fraction = float(
            self.get_parameter('steering_turn_fraction').value
        )

        self.tf_lookup_timeout_sec = float(
            self.get_parameter('tf_lookup_timeout_sec').value
        )

        self.use_scan_safety = bool(self.get_parameter('use_scan_safety').value)
        self.scan_topic = str(self.get_parameter('scan_topic').value)
        self.front_stop_distance = float(self.get_parameter('front_stop_distance').value)
        self.front_fov_deg = float(self.get_parameter('front_fov_deg').value)

        self.enable_recovery = bool(self.get_parameter('enable_recovery').value)
        self.recovery_trigger_delay_sec = float(
            self.get_parameter('recovery_trigger_delay_sec').value
        )
        self.recovery_reverse_sec = float(
            self.get_parameter('recovery_reverse_sec').value
        )
        self.recovery_turn_sec = float(
            self.get_parameter('recovery_turn_sec').value
        )
        self.recovery_turn_direction = float(
            self.get_parameter('recovery_turn_direction').value
        )
        self.recovery_cooldown_sec = float(
            self.get_parameter('recovery_cooldown_sec').value
        )

        self.log_every_n_cycles = int(self.get_parameter('log_every_n_cycles').value)

        # Internal state
        self.waypoints: List[Tuple[float, float]] = []
        self.current_index = 0
        self.front_blocked = False
        self.pause_until_time = 0.0
        self.cycle_count = 0

        # Recovery state
        self.recovery_state = 'NORMAL'
        self.recovery_until_time = 0.0
        self.front_blocked_since: Optional[float] = None
        self.last_recovery_end_time = 0.0

        # TF
        self.tf_buffer = tf2_ros.Buffer()
        self.tf_listener = tf2_ros.TransformListener(self.tf_buffer, self)

        # ROS I/O
        self.cmd_pub = self.create_publisher(Twist, self.cmd_vel_topic, 10)

        self.goal_sub = self.create_subscription(
            PoseStamped,
            self.single_goal_topic,
            self.single_goal_callback,
            10
        )

        self.waypoints_sub = self.create_subscription(
            PoseArray,
            self.waypoint_array_topic,
            self.waypoint_array_callback,
            10
        )

        self.cancel_sub = self.create_subscription(
            Bool,
            self.cancel_topic,
            self.cancel_callback,
            10
        )

        if self.use_scan_safety:
            self.scan_sub = self.create_subscription(
                LaserScan,
                self.scan_topic,
                self.scan_callback,
                10
            )

        timer_period = 1.0 / self.control_rate_hz
        self.timer = self.create_timer(timer_period, self.control_loop)

        drive_mode = 'REVERSE' if self.forward_cmd < 0.0 else 'FORWARD'

        self.get_logger().info('Waypoint follower started.')
        self.get_logger().info(f'TF pose source: {self.global_frame} -> {self.robot_frame}')
        self.get_logger().info(f'Single goal topic: {self.single_goal_topic}')
        self.get_logger().info(f'Waypoint array topic: {self.waypoint_array_topic}')
        self.get_logger().info(f'Cancel topic: {self.cancel_topic}')
        self.get_logger().info(f'Publishing cmd_vel to: {self.cmd_vel_topic}')
        self.get_logger().info(f'Drive mode: {drive_mode}')
        self.get_logger().info(
            f'Move cmd: {self.forward_cmd:.2f}, turn cmd: {self.turn_cmd:.2f}'
        )
        self.get_logger().info(
            f'heading_tolerance={math.degrees(self.heading_tolerance):.1f} deg, '
            f'rotate_only_threshold={math.degrees(self.rotate_only_threshold):.1f} deg'
        )
        self.get_logger().info(
            f'stop_at_intermediate_waypoints={self.stop_at_intermediate_waypoints}, '
            f'steering_while_moving={self.enable_steering_while_moving}, '
            f'steering_turn_fraction={self.steering_turn_fraction:.2f}'
        )
        self.get_logger().info(
            f'Scan safety: {self.use_scan_safety}, '
            f'front_stop_distance={self.front_stop_distance:.2f}, '
            f'front_fov={self.front_fov_deg:.1f} deg'
        )
        self.get_logger().info(
            f'Recovery enabled: {self.enable_recovery}, '
            f'trigger_delay={self.recovery_trigger_delay_sec:.2f}s, '
            f'reverse_sec={self.recovery_reverse_sec:.2f}s, '
            f'turn_sec={self.recovery_turn_sec:.2f}s, '
            f'turn_direction={self.recovery_turn_direction:.1f}, '
            f'cooldown={self.recovery_cooldown_sec:.2f}s'
        )

    def single_goal_callback(self, msg: PoseStamped) -> None:
        x = float(msg.pose.position.x)
        y = float(msg.pose.position.y)

        self.waypoints = [(x, y)]
        self.current_index = 0
        self.pause_until_time = 0.0
        self.reset_recovery_state()

        self.get_logger().info(f'New single goal received: x={x:.2f}, y={y:.2f}')

    def waypoint_array_callback(self, msg: PoseArray) -> None:
        new_waypoints: List[Tuple[float, float]] = []

        for pose in msg.poses:
            new_waypoints.append((float(pose.position.x), float(pose.position.y)))

        if not new_waypoints:
            self.get_logger().warn('Received empty waypoint list. Ignoring.')
            return

        self.waypoints = new_waypoints
        self.current_index = 0
        self.pause_until_time = 0.0
        self.reset_recovery_state()

        self.get_logger().info(f'New waypoint list received: {len(self.waypoints)} waypoint(s).')
        for i, (x, y) in enumerate(self.waypoints):
            self.get_logger().info(f'  [{i}] x={x:.2f}, y={y:.2f}')

    def cancel_callback(self, msg: Bool) -> None:
        if msg.data:
            self.get_logger().warn('Cancel received. Stopping waypoint follower.')
            self.clear_route_and_stop()

    def scan_callback(self, msg: LaserScan) -> None:
        if not self.use_scan_safety:
            self.front_blocked = False
            self.front_blocked_since = None
            return

        half_fov = math.radians(self.front_fov_deg / 2.0)
        min_front = float('inf')

        angle = msg.angle_min
        for r in msg.ranges:
            if -half_fov <= angle <= half_fov:
                if math.isfinite(r):
                    min_front = min(min_front, float(r))
            angle += msg.angle_increment

        self.front_blocked = min_front < self.front_stop_distance

        if not self.front_blocked:
            self.front_blocked_since = None

    def enter_recovery(self) -> None:
        self.recovery_state = 'RECOVERY_REVERSE'
        self.recovery_until_time = time.time() + self.recovery_reverse_sec

        self.get_logger().warn(
            'Persistent front obstacle detected while moving forward. '
            'Starting lightweight recovery: reverse then turn.'
        )

    def should_trigger_recovery(self) -> bool:
        if not self.enable_recovery:
            return False

        now = time.time()

        if now - self.last_recovery_end_time < self.recovery_cooldown_sec:
            return False

        if not self.front_blocked:
            self.front_blocked_since = None
            return False

        if self.front_blocked_since is None:
            self.front_blocked_since = now
            return False

        blocked_duration = now - self.front_blocked_since
        return blocked_duration >= self.recovery_trigger_delay_sec

    def handle_recovery(self) -> bool:
        if self.recovery_state == 'NORMAL':
            return False

        if self.recovery_state == 'RECOVERY_REVERSE':
            if time.time() < self.recovery_until_time:
                cmd = Twist()
                cmd.linear.x = -abs(self.forward_cmd)
                cmd.angular.z = 0.0

                if self.should_log():
                    self.get_logger().warn('RECOVERY_REVERSE: backing up.')

                self.cmd_pub.publish(cmd)
                return True

            self.recovery_state = 'RECOVERY_TURN'
            self.recovery_until_time = time.time() + self.recovery_turn_sec
            self.publish_stop()
            return True

        if self.recovery_state == 'RECOVERY_TURN':
            if time.time() < self.recovery_until_time:
                cmd = Twist()
                cmd.linear.x = 0.0
                cmd.angular.z = (
                    self.turn_cmd
                    if self.recovery_turn_direction >= 0.0
                    else -self.turn_cmd
                )

                if self.should_log():
                    self.get_logger().warn('RECOVERY_TURN: turning away from obstacle.')

                self.cmd_pub.publish(cmd)
                return True

            self.recovery_state = 'NORMAL'
            self.last_recovery_end_time = time.time()
            self.front_blocked_since = None
            self.publish_stop()
            self.get_logger().info('Recovery complete. Retrying current waypoint.')
            return True

        self.get_logger().warn(
            f'Unknown recovery state: {self.recovery_state}. Resetting to NORMAL.'
        )
        self.reset_recovery_state()
        self.publish_stop()
        return True

    def control_loop(self) -> None:
        self.cycle_count += 1

        if self.handle_recovery():
            return

        if not self.waypoints:
            self.publish_stop()
            return

        if time.time() < self.pause_until_time:
            self.publish_stop()
            return

        pose = self.get_robot_pose()
        if pose is None:
            self.publish_stop()
            return

        robot_x, robot_y, robot_yaw = pose
        target_x, target_y = self.waypoints[self.current_index]

        dx = target_x - robot_x
        dy = target_y - robot_y
        distance = math.hypot(dx, dy)

        target_angle = math.atan2(dy, dx)

        # Reverse mode:
        # face away from the waypoint so the rear points toward it.
        if self.forward_cmd < 0.0:
            target_angle = self.normalize_angle(target_angle + math.pi)

        angle_error = self.normalize_angle(target_angle - robot_yaw)

        is_final_waypoint = self.current_index == len(self.waypoints) - 1
        tolerance = self.final_goal_tolerance if is_final_waypoint else self.waypoint_tolerance

        if distance <= tolerance:
            self.get_logger().info(
                f'Reached waypoint {self.current_index + 1}/{len(self.waypoints)} '
                f'at distance={distance:.2f}m.'
            )

            if is_final_waypoint:
                self.publish_stop()
                self.get_logger().info('Final waypoint reached. Route complete.')
                self.waypoints = []
                self.current_index = 0
                self.reset_recovery_state()
                return

            self.current_index += 1
            self.reset_recovery_state()

            if self.stop_at_intermediate_waypoints and self.stop_pause_sec > 0.0:
                self.publish_stop()
                self.pause_until_time = time.time() + self.stop_pause_sec

            return

        cmd = Twist()

        abs_angle_error = abs(angle_error)

        if abs_angle_error > self.rotate_only_threshold:
            # Big heading error: rotate in place first.
            cmd.linear.x = 0.0
            cmd.angular.z = self.turn_cmd if angle_error > 0.0 else -self.turn_cmd
            action = 'ROTATE_LEFT' if angle_error > 0.0 else 'ROTATE_RIGHT'

        elif (
            abs_angle_error > self.heading_tolerance
            and self.enable_steering_while_moving
        ):
            # Medium heading error: keep moving but steer.
            # This reduces stop-start behavior and gives smoother path following.
            cmd.linear.x = self.forward_cmd
            cmd.angular.z = (
                self.turn_cmd * self.steering_turn_fraction
                if angle_error > 0.0
                else -self.turn_cmd * self.steering_turn_fraction
            )
            action = 'STEER_LEFT' if angle_error > 0.0 else 'STEER_RIGHT'

        else:
            # Small heading error: move straight.
            cmd.linear.x = self.forward_cmd
            cmd.angular.z = 0.0
            action = 'REVERSE' if self.forward_cmd < 0.0 else 'FORWARD'

        # Front LiDAR safety:
        # Block forward motion only.
        # Reverse and rotation are allowed because the obstacle is in front.
        if self.front_blocked and cmd.linear.x > 0.0:
            if self.should_trigger_recovery():
                self.publish_stop()
                self.enter_recovery()
                return

            if self.should_log():
                if self.enable_recovery:
                    self.get_logger().warn(
                        'Front obstacle detected. Holding stop while confirming blockage.'
                    )
                else:
                    self.get_logger().warn(
                        'Front obstacle detected. Blocking FORWARD movement only.'
                    )

            self.publish_stop()
            return

        if not self.front_blocked or cmd.linear.x <= 0.0:
            self.front_blocked_since = None

        if self.should_log():
            self.get_logger().info(
                f'{action} | waypoint={self.current_index + 1}/{len(self.waypoints)} '
                f'dist={distance:.2f}m angle_error={math.degrees(angle_error):.1f}deg '
                f'cmd_x={cmd.linear.x:.2f} cmd_z={cmd.angular.z:.2f} '
                f'front_blocked={self.front_blocked} '
                f'recovery={self.recovery_state}'
            )

        self.cmd_pub.publish(cmd)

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
            if self.should_log():
                self.get_logger().warn(
                    f'Could not get TF {self.global_frame}->{self.robot_frame}: {exc}'
                )
            return None

    def clear_route_and_stop(self) -> None:
        self.waypoints = []
        self.current_index = 0
        self.pause_until_time = 0.0
        self.reset_recovery_state()
        self.publish_stop()

    def reset_recovery_state(self) -> None:
        self.recovery_state = 'NORMAL'
        self.recovery_until_time = 0.0
        self.front_blocked_since = None

    def publish_stop(self) -> None:
        self.cmd_pub.publish(Twist())

    def should_log(self) -> bool:
        if self.log_every_n_cycles <= 0:
            return False
        return self.cycle_count % self.log_every_n_cycles == 0

    @staticmethod
    def normalize_angle(angle: float) -> float:
        while angle > math.pi:
            angle -= 2.0 * math.pi
        while angle < -math.pi:
            angle += 2.0 * math.pi
        return angle


def main(args=None) -> None:
    rclpy.init(args=args)
    node = WaypointFollowerNode()

    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.publish_stop()
        node.destroy_node()
        rclpy.shutdown()


if __name__ == '__main__':
    main()
