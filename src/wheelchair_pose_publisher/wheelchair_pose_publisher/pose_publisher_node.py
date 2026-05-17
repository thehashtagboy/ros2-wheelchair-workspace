#!/usr/bin/env python3

import rclpy
from rclpy.node import Node
from geometry_msgs.msg import PoseStamped
from tf2_ros import Buffer, TransformListener
from tf2_ros import LookupException, ConnectivityException, ExtrapolationException


class WheelchairPosePublisher(Node):
    def __init__(self):
        super().__init__('wheelchair_pose_publisher')

        self.declare_parameter('target_frame', 'map')
        self.declare_parameter('source_frame', 'base_link')
        self.declare_parameter('publish_topic', '/wheelchair_pose')
        self.declare_parameter('publish_rate', 5.0)
        self.declare_parameter('transform_timeout_sec', 0.2)

        self.target_frame = self.get_parameter('target_frame').value
        self.source_frame = self.get_parameter('source_frame').value
        self.publish_topic = self.get_parameter('publish_topic').value
        self.publish_rate = float(self.get_parameter('publish_rate').value)
        self.transform_timeout_sec = float(
            self.get_parameter('transform_timeout_sec').value
        )

        self.tf_buffer = Buffer()
        self.tf_listener = TransformListener(self.tf_buffer, self)

        self.pose_pub = self.create_publisher(
            PoseStamped,
            self.publish_topic,
            10
        )

        timer_period = 1.0 / self.publish_rate
        self.timer = self.create_timer(timer_period, self.publish_pose)

        self.get_logger().info('Wheelchair Pose Publisher started.')
        self.get_logger().info(
            f'Looking up TF: {self.target_frame} -> {self.source_frame}'
        )
        self.get_logger().info(f'Publishing PoseStamped to: {self.publish_topic}')
        self.get_logger().info(f'Publish rate: {self.publish_rate} Hz')

    def publish_pose(self):
        try:
            timeout = rclpy.duration.Duration(seconds=self.transform_timeout_sec)

            if not self.tf_buffer.can_transform(
                self.target_frame,
                self.source_frame,
                rclpy.time.Time(),
                timeout
            ):
                self.get_logger().warn(
                    f'TF not available: {self.target_frame} -> {self.source_frame}',
                    throttle_duration_sec=2.0
                )
                return

            transform = self.tf_buffer.lookup_transform(
                self.target_frame,
                self.source_frame,
                rclpy.time.Time()
            )

            pose_msg = PoseStamped()

            # Important: use the TF timestamp, not current node time.
            pose_msg.header.stamp = transform.header.stamp
            pose_msg.header.frame_id = self.target_frame

            pose_msg.pose.position.x = transform.transform.translation.x
            pose_msg.pose.position.y = transform.transform.translation.y
            pose_msg.pose.position.z = transform.transform.translation.z
            pose_msg.pose.orientation = transform.transform.rotation

            self.pose_pub.publish(pose_msg)

        except (LookupException, ConnectivityException, ExtrapolationException) as error:
            self.get_logger().warn(
                f'Could not transform {self.target_frame} -> {self.source_frame}: {error}',
                throttle_duration_sec=2.0
            )


def main(args=None):
    rclpy.init(args=args)
    node = WheelchairPosePublisher()

    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        rclpy.shutdown()


if __name__ == '__main__':
    main()
