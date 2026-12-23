"""Global planner node for recorded routes and single-pose navigation."""
import time
from nav_msgs.msg import Odometry
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data
from goal_action_server import GoalActionServer
from receipt_feedback import NavigationFeedback
from planner_process import run_node


class GoalCoordinator(Node):
    def __init__(self):
        super().__init__('astribot_global_planner')
        self.nav = NavigationFeedback()
        self.odom = self.create_subscription(Odometry, '/fast_lio/chassis/odometry',
            self.odometry, qos_profile_sensor_data)
        self.navigation = GoalActionServer(self)

    def odometry(self, msg):
        self.nav.receive(msg, now=time.monotonic(), wall_ns=self.get_clock().now().nanoseconds)

    def callback_failed(self, reason):
        self.navigation.fail_active(reason)

    def stop(self):
        self.navigation.close()


if __name__ == '__main__':
    run_node(GoalCoordinator)
