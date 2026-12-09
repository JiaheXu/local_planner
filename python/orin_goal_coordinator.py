"""Public navigation endpoint for the co-located Orin planner."""
from rclpy.node import Node
from goal_action_server import GoalActionServer


class GoalCoordinator(Node):
    def __init__(self, planner):
        # Launch arguments and sensor remaps belong to the planner node.
        super().__init__('astribot_orin_coordinator', use_global_arguments=False)
        self.navigation = GoalActionServer(planner, action_node=self)
