from collections import deque
import numpy as np
from scipy.spatial.transform import Rotation
import rclpy
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data
from rclpy.time import Time
from geometry_msgs.msg import TransformStamped, Twist
from nav_msgs.msg import Odometry
from sensor_msgs.msg import Imu, LaserScan
from tf2_ros import TransformBroadcaster
from t5_scan_odometry import CourseOdometry, planar_points


def sec(stamp):
    return stamp.sec + stamp.nanosec * 1e-9


class CourseNode(Node):
    def __init__(self):
        super().__init__('t5_live_odometry')
        self.estimate = CourseOdometry()
        self.attitudes = deque(maxlen=400)
        self.scans = deque(maxlen=8)
        self.origin = None
        self.command = None
        self.cmd_time = -1.
        self.last_pub = -1.
        self.pub = self.create_publisher(Odometry, '/odom', 10)
        self.tf = TransformBroadcaster(self)
        self.create_subscription(Imu, '/imu/data', self.on_imu, qos_profile_sensor_data)
        self.create_subscription(LaserScan, '/scan', self.on_scan, qos_profile_sensor_data)
        self.create_subscription(Twist, '/cmd_vel', self.on_cmd, 10)
        self.create_timer(5., self.report)

    def now(self):
        return self.get_clock().now().nanoseconds * 1e-9

    def on_cmd(self, msg):
        xy = np.array([msg.linear.x, msg.linear.y])
        if np.isfinite(xy).all():
            self.command, self.cmd_time = xy, self.now()

    def on_scan(self, msg):
        self.scans.append(msg)
        self.drain()

    def drain(self):
        while self.scans and self.attitudes:
            m = self.scans[0]
            t = sec(m.header.stamp)
            if t > self.attitudes[-1][0]:
                return
            self.scans.popleft()
            if t < self.attitudes[0][0]:
                continue
            ts, attitude = min(self.attitudes, key=lambda a: abs(a[0] - t))
            if abs(ts - t) > .05:
                continue
            matrix = attitude.as_matrix()
            yaw = np.arctan2(matrix[1, 0], matrix[0, 0])
            p, idx = planar_points(m.ranges, m.angle_min, m.angle_increment, m.range_min, m.range_max, matrix)
            cmd = self.command if -.1 <= t-self.cmd_time <= .4 else None
            self.estimate.update_scan(p, idx, yaw, t, cmd)

    def on_imu(self, msg):
        t = sec(msg.header.stamp)
        if self.attitudes and t <= self.attitudes[-1][0]:
            return
        q = msg.orientation
        arr = np.array([q.x, q.y, q.z, q.w])
        if not np.isfinite(arr).all() or np.linalg.norm(arr) < .5:
            return
        attitude = Rotation.from_quat(arr)
        mat = attitude.as_matrix()
        if self.origin is None:
            self.origin = Rotation.from_euler('z', -np.arctan2(mat[1,0], mat[0,0]))
        attitude = self.origin * attitude
        self.attitudes.append((t, attitude))
        self.drain()
        if t - self.last_pub >= .019:
            self.last_pub = t
            rate = np.array([msg.angular_velocity.x, msg.angular_velocity.y, msg.angular_velocity.z])
            if not np.isfinite(rate).all():
                rate = np.zeros(3)
            self.publish(msg.header.stamp, t, attitude, np.clip(rate, -3., 3.))

    def publish(self, stamp, t, attitude, gyro):
        core = self.estimate
        fresh = core.last_good is not None and 0 <= t-core.last_good <= .35
        velocity = core.velocity.copy() if fresh else np.zeros(2)
        speed = np.linalg.norm(velocity)
        if speed > .5:
            velocity *= .5/speed
        dt = min(max(t-core.last_time, 0.), .12) if core.last_time is not None and fresh else 0.
        p = core.position + velocity * dt
        od = Odometry()
        od.header.stamp, od.header.frame_id, od.child_frame_id = stamp, 'odom', 'trunk'
        od.pose.pose.position.x, od.pose.pose.position.y = map(float, p)
        q = attitude.as_quat()
        o = od.pose.pose.orientation
        o.x, o.y, o.z, o.w = map(float, q)
        vb = attitude.inv().apply([velocity[0], velocity[1], 0.])
        od.twist.twist.linear.x, od.twist.twist.linear.y = map(float, vb[:2])
        od.twist.twist.angular.x, od.twist.twist.angular.y, od.twist.twist.angular.z = map(float, gyro)
        self.pub.publish(od)
        h = .08
        tf = TransformStamped()
        tf.header.frame_id, tf.child_frame_id = 'odom', 'trunk'
        tf.header.stamp = Time(nanoseconds=int(round(t*1e9))+80_000_000, clock_type=self.get_clock().clock_type).to_msg()
        tf.transform.translation.x, tf.transform.translation.y = map(float, p + velocity*h)
        qq = (attitude * Rotation.from_rotvec(gyro*h)).as_quat()
        r = tf.transform.rotation
        r.x, r.y, r.z, r.w = map(float, qq)
        self.tf.sendTransform(tf)

    def report(self):
        e = self.estimate
        self.get_logger().info(f'ICP accepted={e.accepted} rejected={e.rejected} x={e.position[0]:.2f} y={e.position[1]:.2f}')


def main():
    rclpy.init()
    n = CourseNode()
    try:
        rclpy.spin(n)
    except KeyboardInterrupt:
        pass
    finally:
        n.destroy_node()
        rclpy.try_shutdown()


if __name__ == '__main__':
    main()
