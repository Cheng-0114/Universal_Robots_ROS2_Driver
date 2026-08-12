#!/usr/bin/env python3
"""
Gello -> UR position bridge.

This node only converts named JointState targets from the Ruckig output into the
Float64MultiArray command expected by UR forward_position_controller. Trajectory
limits and smoothing are intentionally handled upstream by Ruckig.
"""

import numpy as np
import rclpy
from rclpy.executors import ExternalShutdownException
from rclpy.node import Node
from sensor_msgs.msg import JointState
from std_msgs.msg import Float64MultiArray

ROBOT_JOINT_NAMES = [
    'shoulder_pan_joint',
    'shoulder_lift_joint',
    'elbow_joint',
    'wrist_1_joint',
    'wrist_2_joint',
    'wrist_3_joint',
]


class GelloUrBridge(Node):
    """Forward Ruckig JointState outputs to UR forward_position_controller."""

    def __init__(self):
        super().__init__('gello_ur_bridge')

        self.declare_parameter('in_target_joint', 'interpolator/ruckig_target_joint')
        self.declare_parameter('in_reset_joint', 'interpolator/ruckig_specific_target_joint')
        self.declare_parameter('out_commands', '/forward_position_controller/commands')

        self.in_target_joint = self.get_parameter('in_target_joint').value
        self.in_reset_joint = self.get_parameter('in_reset_joint').value
        self.out_commands = self.get_parameter('out_commands').value

        self.cmd_pub = self.create_publisher(Float64MultiArray, self.out_commands, 10)
        self.create_subscription(JointState, self.in_target_joint, self.target_cb, 10)
        self.create_subscription(JointState, self.in_reset_joint, self.target_cb, 10)

        self.get_logger().info(
            f'Forwarding {self.in_target_joint} and {self.in_reset_joint} to '
            f'{self.out_commands}; limits are handled by Ruckig'
        )

    def target_cb(self, msg):
        if not msg.position:
            return

        out = Float64MultiArray()
        out.data = self._positions_in_standard_order(msg).tolist()
        self.cmd_pub.publish(out)

    @staticmethod
    def _positions_in_standard_order(msg):
        if msg.name:
            name_to_pos = dict(zip(msg.name, msg.position))
            if all(name in name_to_pos for name in ROBOT_JOINT_NAMES):
                return np.array([name_to_pos[name] for name in ROBOT_JOINT_NAMES], dtype=float)
        return np.array(msg.position[:6], dtype=float)

    def destroy_node(self):
        super().destroy_node()


def main(args=None):
    rclpy.init(args=args)
    node = GelloUrBridge()

    try:
        rclpy.spin(node)
    except (KeyboardInterrupt, ExternalShutdownException):
        pass
    finally:
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == '__main__':
    main()
