import rclpy
from rclpy.parameter import Parameter
from rclpy.node import Node

from freyja_msgs.msg import CtrlCommand

import numpy as np
import socket, struct
from typing import List, TypedDict

import time


class PayloadDict(TypedDict):
    flags: np.uint8
    roll: np.uint16
    pitch: np.uint16
    yaw: np.uint16
    thrust: np.uint16


def construct_swmc_packet(all_payloads: List[PayloadDict]):
    msg_format = (
        '>' + 'BHBHQB' +  # routing header (15 bytes)
        'B' + 'BB' +  # header count and types (1+2 bytes)
        'BHL' +  # stream header (7 bytes)
        ('BHHHH' * len(all_payloads)) +  # payload array
        'B'  # extraneous byte
    )

    routing_header = [0, 0, 0, 0, 0, 0]
    header_count = [0]
    header_types = [5, 255]
    stream_header = [0, 0, 777]
    payload = [value for payload in all_payloads for value in payload.values()]
    extraneous_byte = [0]

    return struct.pack(msg_format, *routing_header, *header_count,
                       *header_types, *stream_header, *payload,
                       *extraneous_byte)


def thrust_to_pwm(thrust: float):
    if thrust == 0.0:
        pwm = 1000
    else:
        pwm = -26.92 * thrust**2 + 296.3 * thrust + 1162
    pwm = int(np.clip(pwm, 1000, 2000))
    return pwm


class RPYTBroadcaster(Node):

    def __init__(self):
        super().__init__('rpyt_broadcaster')

        # Declare parameters
        self.declare_parameter('num_agents', 25)
        self.declare_parameter('esp_ip', "10.0.0.255")
        self.declare_parameter('esp_port', 10240)
        self.declare_parameter('packet_rate', 100)

        self.num_agents = self.get_parameter('num_agents').value
        self.esp_ip = self.get_parameter('esp_ip').value
        self.esp_port = self.get_parameter('esp_port').value
        self.packet_rate = self.get_parameter('packet_rate').value

        self.nominal_ctrl: PayloadDict = {
            'flags': int('00000000', 2),
            'roll': 1500,
            'pitch': 1500,
            'yaw': 1500,
            'thrust': 1000,
        }

        self.payloads: List[PayloadDict] = [
            self.nominal_ctrl for _ in range(self.num_agents + 1)
        ]
        self.rpyt_subscribers = {}

        # Create rpyt subscribers for all drones
        for a_idx in range(self.num_agents + 1):
            if a_idx == 0: continue

            uuid = f'sanity{str(a_idx).zfill(2)}'
            rpyt_subscriber = self.create_subscription(
                CtrlCommand,
                uuid + '/ctrl_command',
                lambda msg, a_idx=a_idx: self.rpyt_update(msg, a_idx),
                1)

            self.rpyt_subscribers[uuid] = rpyt_subscriber

        # Send arm command to all drones
        self.arm()

        # Create a timer for sending udp packets
        self.timer = self.create_timer(timer_period_sec=1 / self.packet_rate,
                                       callback=self.udp_broadcast)

    def rpyt_update(self, msg, a_idx):
        self.payloads[a_idx + 1] = PayloadDict = {
            'flags':
            int('00000001', 2),
            'roll':
            int(np.interp(msg.roll, [-np.pi / 6, np.pi / 6], [1000, 2000])),
            'pitch':
            int(np.interp(-msg.pitch, [-np.pi / 6, np.pi / 6], [1000, 2000])),
            'yaw':
            int(
                np.interp(msg.yaw,
                          [-np.deg2rad(600), np.deg2rad(600)], [1000, 2000])),
            'thrust':
            thrust_to_pwm(msg.thrust),
        }

    def udp_broadcast(self):
        packet = construct_swmc_packet(self.payloads)

        self.sock = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
        self.sock.setsockopt(socket.SOL_SOCKET, socket.SO_BROADCAST, 1)
        self.sock.sendto(packet, (self.esp_ip, self.esp_port))
        self.sock.close()

    def arm(self):
        self.payloads = [self.nominal_ctrl for _ in range(self.num_agents + 1)]
        self.payloads = [{
            **payload, 'flags': int('00000001', 2)
        } for payload in self.payloads]
        print('ARM: all drones arm flag set high. Take cover!')

        for _ in range(10):
            self.udp_broadcast()
            time.sleep(1 / self.packet_rate)

    def disarm(self):
        self.payloads = [self.nominal_ctrl for _ in range(self.num_agents + 1)]
        print('DISARM: all drones arm flag set low')

        for _ in range(10):
            self.udp_broadcast()
            time.sleep(1 / self.packet_rate)


def main():
    rclpy.init()
    node = RPYTBroadcaster()

    try:
        node.get_logger().info("Initialising RPYT Broadcaster Node")
        rclpy.spin(node)
    except SystemExit:
        rclpy.logging.get_logger().info("Destroying RPYT Broadcaster Node")

    except KeyboardInterrupt:
        node.disarm()
        node.get_logger().info("Keyboard Interrupt, shutting down\n")

    finally:
        node.destroy_node()
        rclpy.shutdown()


if __name__ == '__main__':
    main()
