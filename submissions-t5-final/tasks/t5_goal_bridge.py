import rclpy
from rclpy.action import ActionClient
from rclpy.node import Node
from geometry_msgs.msg import PoseStamped
from lifecycle_msgs.srv import GetState
from lifecycle_msgs.msg import State
from nav2_msgs.action import NavigateToPose


class LocalGoalBridge(Node):
    def __init__(self):
        super().__init__('t5_local_goal_bridge')
        self.pending = None
        self.query = None
        self.action = ActionClient(self, NavigateToPose, '/navigate_to_pose')
        self.state = self.create_client(GetState, '/bt_navigator/get_state')
        self.smoother_state = self.create_client(GetState, '/velocity_smoother/get_state')
        self.create_subscription(PoseStamped, '/goal_pose', self.receive, 10)
        self.create_timer(0.25, self.check)

    def receive(self, msg):
        if msg.header.frame_id == 'map':
            self.pending = msg
            self.get_logger().info('Local goal queued; waiting for Nav2 activation')

    def check(self):
        if self.pending is None or self.query is not None:
            return
        if not self.state.service_is_ready() or not self.smoother_state.service_is_ready():
            return
        self.query = self.state.call_async(GetState.Request())
        self.query.add_done_callback(self.nav_ready)

    def nav_ready(self, future):
        if future.result().current_state.id != State.PRIMARY_STATE_ACTIVE:
            self.query = None
            return
        self.query = self.smoother_state.call_async(GetState.Request())
        self.query.add_done_callback(self.ready)

    def ready(self, future):
        self.query = None
        if future.result().current_state.id != State.PRIMARY_STATE_ACTIVE or not self.action.server_is_ready() or self.pending is None:
            return
        goal = NavigateToPose.Goal()
        goal.pose = self.pending
        goal.pose.header.stamp = self.get_clock().now().to_msg()
        self.pending = None
        self.query = self.action.send_goal_async(goal)
        self.query.add_done_callback(self.accepted)

    def accepted(self, future):
        self.query = None
        if future.result().accepted:
            self.get_logger().info('Local goal accepted by Nav2')
        else:
            self.get_logger().error('Local goal rejected by Nav2')


if __name__ == '__main__':
    rclpy.init()
    rclpy.spin(LocalGoalBridge())
