"""Keep the ROS context valid while planner processes stop their workers and outputs."""
import math
import signal

import rclpy
from rcl_interfaces.msg import ParameterDescriptor
from rclpy.executors import SingleThreadedExecutor
from rclpy.signals import SignalHandlerOptions


def positive_parameter(node, name, default, *, maximum=math.inf):
    value = node.declare_parameter(name, default, ParameterDescriptor(read_only=True)).value
    if not math.isfinite(value) or value <= 0. or value > maximum:
        raise ValueError(f'invalid {name}={value}: expected a positive finite value up to {maximum}')
    return value


def run_node(node_type):
    stopping = False

    def request_stop(_signum, _frame):
        nonlocal stopping
        stopping = True

    rclpy.init(signal_handler_options=SignalHandlerOptions.NO)
    signal.signal(signal.SIGINT, request_stop)
    signal.signal(signal.SIGTERM, request_stop)
    node = node_type()
    executor = SingleThreadedExecutor()
    executor.add_node(node)
    try:
        while not stopping and node.context.ok():
            executor.spin_once(timeout_sec=.05)
    finally:
        node.stop()
        executor.shutdown()
        node.destroy_node()
        rclpy.try_shutdown()
