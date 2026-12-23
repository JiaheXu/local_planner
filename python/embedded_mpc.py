"""Run the Eigen solver off the ROS executor and deliver its result on that executor."""
from concurrent.futures import ThreadPoolExecutor
import math

from geometry_msgs.msg import PoseStamped
from local_planner.msg import MpcResult
from _astribot_mpc import Solver


class EmbeddedMpc:
    def __init__(self, node, clearance, margin, weight, steps, position_tolerance, yaw_tolerance):
        self.solver = Solver(clearance, margin, weight, steps, position_tolerance, yaw_tolerance)
        self.deliver = node.mpc_result
        self.pending = None
        self.ready = node.create_guard_condition(self.receive)
        self.worker = ThreadPoolExecutor(max_workers=1, thread_name_prefix='local-mpc')

    def submit(self, request, points):
        if self.pending is not None:
            return False
        # Sensor and cancellation callbacks remain runnable while C++ releases the GIL.
        future = self.worker.submit(self.solver.solve, request.epoch,
            (request.goal.x, request.goal.y),
            (request.previous_velocity.x, request.previous_velocity.y),
            request.plan_yaw, request.goal_yaw, request.previous_yaw_rate,
            points.copy(order='C'), request.follow_waypoint_route)
        self.pending = (request, future)
        future.add_done_callback(lambda _: self.ready.trigger())
        return True

    def receive(self):
        if self.pending is None:
            return
        request, future = self.pending
        if not future.done():
            return
        self.pending = None
        result = MpcResult(header=request.header, epoch=request.epoch)
        result.path.header = request.header
        try:
            solution = future.result()
            result.success, result.blocked = solution.success, solution.blocked
            result.error, result.solve_ms = solution.error, solution.solve_ms
            result.command.linear.x, result.command.linear.y = map(float, solution.velocity)
            result.command.angular.z = solution.yaw_rate
            for x, y, yaw in solution.poses:
                pose = PoseStamped(header=request.header)
                pose.pose.position.x, pose.pose.position.y = float(x), float(y)
                pose.pose.orientation.z, pose.pose.orientation.w = math.sin(yaw/2), math.cos(yaw/2)
                result.path.poses.append(pose)
        except Exception as exc:
            result.success = False
            result.error = f'embedded MPC: {exc}'
        self.deliver(result)

    def close(self):
        self.worker.shutdown(wait=True)
