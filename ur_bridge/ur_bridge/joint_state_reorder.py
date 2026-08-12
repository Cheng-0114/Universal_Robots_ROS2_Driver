#!/usr/bin/env python3

import rclpy
from rclpy.executors import ExternalShutdownException
from rclpy.node import Node
from sensor_msgs.msg import JointState


DEFAULT_JOINT_ORDER = [
    'shoulder_pan_joint',
    'shoulder_lift_joint',
    'elbow_joint',
    'wrist_1_joint',
    'wrist_2_joint',
    'wrist_3_joint',
]


class JointStateReorder(Node):
    def __init__(self):
        super().__init__('joint_state_reorder')
        self.declare_parameter('input_topic', '/joint_states')
        self.declare_parameter('output_topic', '/joint_states_ordered')
        self.declare_parameter('joint_order', DEFAULT_JOINT_ORDER)

        self.joint_order = list(self.get_parameter('joint_order').value)
        self.pub = self.create_publisher(
            JointState, self.get_parameter('output_topic').value, 10
        )
        self.create_subscription(
            JointState, self.get_parameter('input_topic').value, self.cb, 10
        )

    def cb(self, msg):
        if not msg.name or not msg.position:
            return
        name_to_index = {name: idx for idx, name in enumerate(msg.name)}
        if not all(name in name_to_index for name in self.joint_order):
            missing = [name for name in self.joint_order if name not in name_to_index]
            self.get_logger().warn(f'Missing joints in JointState: {missing}')
            return

        out = JointState()
        out.header = msg.header
        out.name = self.joint_order
        indexes = [name_to_index[name] for name in self.joint_order]
        out.position = [msg.position[idx] for idx in indexes]
        if msg.velocity:
            out.velocity = [msg.velocity[idx] for idx in indexes]
        if msg.effort:
            out.effort = [msg.effort[idx] for idx in indexes]
        self.pub.publish(out)


def main(args=None):
    rclpy.init(args=args)
    node = JointStateReorder()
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
