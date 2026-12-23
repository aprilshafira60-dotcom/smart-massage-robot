"""EventLog must accept info/warn/error in any order (rclpy ties a severity to each call line).

Regression: one shared call line raised 'Logger severity cannot be changed between calls'
and silently aborted the arm connection after the UP command."""

import rclpy
from rclpy.node import Node

from smm_pijat.nodes.ros_common import EventLog


def test_mixed_severities_do_not_raise():
    rclpy.init()
    try:
        node = Node("event_log_test")
        log = EventLog(node, "uji")
        for _ in range(2):
            log.info("info")
            log.warn("peringatan")
            log.error("galat")
            log.warn("diulang", throttle_duration_sec=5.0)
        node.destroy_node()
    finally:
        rclpy.shutdown()
