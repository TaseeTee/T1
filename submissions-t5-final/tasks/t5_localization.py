from math import atan2, cos, sin

import rclpy
from geometry_msgs.msg import PoseWithCovarianceStamped, TransformStamped
from nav_msgs.msg import Odometry
from rclpy.node import Node
from tf2_ros import StaticTransformBroadcaster
from std_msgs.msg import Empty


def yaw(q):
    return atan2(2 * (q.w*q.z + q.x*q.y), 1 - 2 * (q.y*q.y + q.z*q.z))


class Origin(Node):
    def __init__(self):
        super().__init__("course_origin")
        self.tf = StaticTransformBroadcaster(self)
        self.reset = self.create_publisher(Empty, "/t5/reset_map", 10)
        self.odom = None
        self.pending = None
        self.send(0., 0., 0.)
        self.create_subscription(Odometry, "/odom", self.on_odom, 10)
        self.create_subscription(PoseWithCovarianceStamped, "/initialpose", self.on_initial, 10)

    def send(self, x, y, heading):
        t = TransformStamped()
        t.header.frame_id, t.child_frame_id = "map", "odom"
        t.header.stamp = self.get_clock().now().to_msg()
        t.transform.translation.x, t.transform.translation.y = x, y
        t.transform.rotation.z = sin(heading / 2)
        t.transform.rotation.w = cos(heading / 2)
        self.tf.sendTransform(t)

    def on_initial(self, msg):
        if msg.header.frame_id in ("map", ""):
            self.pending = msg.pose.pose
            self.align()

    def on_odom(self, msg):
        self.odom = msg.pose.pose
        self.align()

    def align(self):
        if self.pending is None or self.odom is None:
            return
        target, current = self.pending, self.odom
        heading = yaw(target.orientation) - yaw(current.orientation)
        x, y = current.position.x, current.position.y
        self.send(target.position.x - cos(heading)*x + sin(heading)*y,
                  target.position.y - sin(heading)*x - cos(heading)*y, heading)
        self.pending = None
        self.reset.publish(Empty())


if __name__ == "__main__":
    rclpy.init()
    rclpy.spin(Origin())
