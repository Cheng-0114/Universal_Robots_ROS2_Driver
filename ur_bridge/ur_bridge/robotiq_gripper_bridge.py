#!/usr/bin/env python3
"""
Poll a Robotiq 2F gripper's status over Modbus RTU (USB-to-RS485) and publish JointState.

Read-only: only sends a Read Holding Registers (function 0x03) request for the
gripper's 3 status registers (address 0x07D0) on a timer. Never writes an
activation/motion command, so this node cannot move the gripper.

Wiring/protocol confirmed against the physical gripper on 2026-08-14:
request 09 03 07 D0 00 03 04 0E -> response 09 03 06 01 00 09 00 03 00 44 08
(gACT=1, gPR=9, gPO=0, gCU=3), CRC verified.
"""

import rclpy
from rclpy.node import Node
from sensor_msgs.msg import JointState

import serial

STATUS_ADDR = 0x07D0
STATUS_COUNT = 3
RESPONSE_LEN = 5 + 2 * STATUS_COUNT  # slave + func + bytecount + regs + crc


def crc16(data: bytes) -> bytes:
    crc = 0xFFFF
    for b in data:
        crc ^= b
        for _ in range(8):
            crc = (crc >> 1) ^ 0xA001 if crc & 1 else crc >> 1
    return bytes([crc & 0xFF, (crc >> 8) & 0xFF])


class RobotiqGripperBridge(Node):

    def __init__(self):
        super().__init__('robotiq_gripper_bridge')

        self.declare_parameter('port', '/dev/ttyUSB0')
        self.declare_parameter('baudrate', 115200)
        self.declare_parameter('slave_id', 9)
        self.declare_parameter('poll_rate', 30.0)
        self.declare_parameter('output_topic', '/ur/gripper_states')
        self.declare_parameter('joint_name', 'gripper')
        # gPO 是 0-255 的原始开度值，没有官方文档标注对应的物理开合量，
        # 跟 realman 那边 position_scale 的情况一样，先原始值直通，等实测标定。
        self.declare_parameter('position_scale', 1.0)

        port = self.get_parameter('port').value
        baudrate = self.get_parameter('baudrate').value
        self.slave_id = self.get_parameter('slave_id').value
        self.joint_name = self.get_parameter('joint_name').value
        self.position_scale = self.get_parameter('position_scale').value
        output_topic = self.get_parameter('output_topic').value
        poll_rate = self.get_parameter('poll_rate').value

        self.publisher = self.create_publisher(JointState, output_topic, 10)
        self.ser = serial.Serial(port, baudrate=baudrate, bytesize=8,
                                  parity='N', stopbits=1, timeout=0.05)
        self.request = self._build_status_request()
        self.consecutive_errors = 0
        self.warned_not_activated = False

        self.timer = self.create_timer(1.0 / poll_rate, self.poll_once)

        self.get_logger().info(
            f'Polling Robotiq gripper on {port}@{baudrate} (slave {self.slave_id}) -> '
            f'{output_topic} (JointState) at {poll_rate} Hz [read-only status poll, '
            'never sends activation/motion commands]')

    def _build_status_request(self) -> bytes:
        frame = bytes([
            self.slave_id, 0x03,
            (STATUS_ADDR >> 8) & 0xFF, STATUS_ADDR & 0xFF,
            (STATUS_COUNT >> 8) & 0xFF, STATUS_COUNT & 0xFF,
        ])
        return frame + crc16(frame)

    def _validate_response(self, resp: bytes) -> bool:
        if len(resp) != RESPONSE_LEN:
            return False
        if resp[0] != self.slave_id or resp[1] != 0x03 or resp[2] != 2 * STATUS_COUNT:
            return False
        return crc16(resp[:-2]) == resp[-2:]

    def poll_once(self):
        self.ser.reset_input_buffer()
        self.ser.write(self.request)
        resp = self.ser.read(RESPONSE_LEN)

        if not self._validate_response(resp):
            self.consecutive_errors += 1
            if self.consecutive_errors == 1 or self.consecutive_errors % 100 == 0:
                self.get_logger().warn(
                    f'No/invalid response from Robotiq gripper on '
                    f'{self.ser.port} ({self.consecutive_errors} in a row)')
            return
        self.consecutive_errors = 0

        regs = resp[3:3 + 2 * STATUS_COUNT]
        status0, fault = regs[0], regs[1]
        gpr, gpo = regs[2], regs[3]
        gcu = regs[4]
        gact = status0 & 0x01

        if not gact and not self.warned_not_activated:
            self.get_logger().warn('Gripper reports gACT=0 (not activated); gPO may not be meaningful yet')
            self.warned_not_activated = True
        elif gact:
            self.warned_not_activated = False

        if fault:
            self.get_logger().warn(f'Gripper fault code: {fault:#04x}')

        state = JointState()
        state.header.stamp = self.get_clock().now().to_msg()
        state.name = [self.joint_name]
        state.position = [gpo * self.position_scale]
        state.effort = [float(gcu)]
        self.publisher.publish(state)
        _ = gpr  # position request echo, currently unused

    def destroy_node(self):
        try:
            self.ser.close()
        except Exception:
            pass
        super().destroy_node()


def main(args=None):
    rclpy.init(args=args)
    node = RobotiqGripperBridge()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        rclpy.shutdown()


if __name__ == '__main__':
    main()
