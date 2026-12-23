#!/usr/bin/env python3
"""Broadcast odom -> base_footprint TF from a nav_msgs/Odometry stream.

Simulation uses diff_drive_controller's built-in TF broadcaster. On the real robot
the ESP32 micro-ROS firmware publishes /bot_1/odom (nav_msgs/Odometry) but does not
publish a TF tree, so real.launch.py starts this small bridge in namespace /bot_1.
The /tf remapping to /bot_1/tf is supplied by control.launch.py.
"""

import rclpy
from rclpy.node import Node
from geometry_msgs.msg import TransformStamped
from nav_msgs.msg import Odometry
from tf2_ros import TransformBroadcaster


class OdomTfBroadcaster(Node):
    """Convert Odometry messages into dynamic odom -> base_footprint transforms."""

    def __init__(self):
        super().__init__('odom_tf_broadcaster')
        self.declare_parameter('odom_topic', 'odom')
        self.declare_parameter('default_odom_frame', 'odom')
        self.declare_parameter('default_base_frame', 'base_footprint')

        self._odom_topic = str(self.get_parameter('odom_topic').value)
        self._default_odom_frame = str(self.get_parameter('default_odom_frame').value)
        self._default_base_frame = str(self.get_parameter('default_base_frame').value)

        self._tf_broadcaster = TransformBroadcaster(self)
        self._subscription = self.create_subscription(
            Odometry, self._odom_topic, self._on_odom, 20
        )
        self._warned_stamp = False
        self.get_logger().info(
            f"Bridging '{self._odom_topic}' odometry to TF "
            f"({self._default_odom_frame} -> {self._default_base_frame})"
        )

    def _on_odom(self, msg: Odometry) -> None:
        transform = TransformStamped()
        stamp = msg.header.stamp
        if stamp.sec == 0 and stamp.nanosec == 0:
            if not self._warned_stamp:
                self.get_logger().warning(
                    'Odometry message has a zero stamp; using local clock time instead.'
                )
                self._warned_stamp = True
            stamp = self.get_clock().now().to_msg()
        transform.header.stamp = stamp
        transform.header.frame_id = msg.header.frame_id or self._default_odom_frame
        transform.child_frame_id = msg.child_frame_id or self._default_base_frame

        pose = msg.pose.pose
        transform.transform.translation.x = pose.position.x
        transform.transform.translation.y = pose.position.y
        transform.transform.translation.z = pose.position.z
        transform.transform.rotation.x = pose.orientation.x
        transform.transform.rotation.y = pose.orientation.y
        transform.transform.rotation.z = pose.orientation.z
        transform.transform.rotation.w = pose.orientation.w
        self._tf_broadcaster.sendTransform(transform)


def main(args=None) -> None:
    rclpy.init(args=args)
    node = OdomTfBroadcaster()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == '__main__':
    main()
