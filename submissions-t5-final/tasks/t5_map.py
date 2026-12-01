from array import array
import numpy as np
import rclpy
from nav_msgs.msg import OccupancyGrid
from rclpy.node import Node
from rclpy.qos import DurabilityPolicy, QoSProfile, qos_profile_sensor_data
from rclpy.time import Time
from scipy.spatial.transform import Rotation
from sensor_msgs.msg import LaserScan
from std_msgs.msg import Empty
from tf2_ros import Buffer, TransformException, TransformListener
from t5_grid import EvidenceGrid, clean_ranges


def components(tf):
    q = tf.rotation
    return (np.array([tf.translation.x, tf.translation.y, tf.translation.z]),
            Rotation.from_quat([q.x, q.y, q.z, q.w]).as_matrix())


class CourseMap(Node):
    def __init__(self):
        super().__init__('course_map')
        self.grid = EvidenceGrid()
        self.buffer = Buffer()
        self.listener = TransformListener(self.buffer, self)
        self.publisher = self.create_publisher(OccupancyGrid, '/map',
            QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL))
        self.filtered = self.create_publisher(LaserScan, '/t5/scan_filtered', 5)
        self.scan = None
        self.dirty = True
        self.resume_at = 0
        self.last_integrated = -1
        self.create_subscription(LaserScan, '/scan', self.receive, qos_profile_sensor_data)
        self.create_subscription(Empty, '/t5/reset_map', self.reset, 10)
        self.create_timer(0.10, self.integrate)
        self.create_timer(0.75, self.publish)
        self.publish()

    def reset(self, _):
        self.grid.reset()
        self.scan = None
        self.dirty = True
        self.last_integrated = -1
        self.resume_at = self.get_clock().now().nanoseconds + 250_000_000
        self.publish()
        self.get_logger().info('Map reset after initial pose alignment')

    def receive(self, msg):
        self.scan = msg

    def integrate(self):
        msg = self.scan
        if msg is None or self.get_clock().now().nanoseconds < self.resume_at:
            return
        stamp = Time.from_msg(msg.header.stamp)
        if stamp.nanoseconds <= self.last_integrated:
            self.scan = None
            return
        try:
            pos, rot = components(self.buffer.lookup_transform('map', msg.header.frame_id, stamp).transform)
            bpos, brot = components(self.buffer.lookup_transform('trunk', msg.header.frame_id, stamp).transform)
        except TransformException:
            return
        self.scan = None
        self.last_integrated = stamp.nanoseconds
        ranges = clean_ranges(msg.ranges, msg.angle_min, msg.angle_increment,
                              msg.range_min, msg.range_max, bpos, brot, pos, rot)
        msg.ranges = array('f', ranges.astype(np.float32))
        self.filtered.publish(msg)
        self.dirty |= self.grid.integrate(ranges, msg.angle_min, msg.angle_increment,
                                         min(12.0, msg.range_max), pos, rot)

    def publish(self):
        if not self.dirty:
            return
        msg = OccupancyGrid()
        msg.header.frame_id = 'map'
        msg.header.stamp = self.get_clock().now().to_msg()
        msg.info.width = msg.info.height = self.grid.size
        msg.info.resolution = self.grid.resolution
        msg.info.origin.position.x = msg.info.origin.position.y = self.grid.origin
        msg.info.origin.orientation.w = 1.0
        msg.data = array('b', self.grid.occupancy().tobytes())
        self.publisher.publish(msg)
        self.dirty = False


if __name__ == '__main__':
    rclpy.init()
    rclpy.spin(CourseMap())
