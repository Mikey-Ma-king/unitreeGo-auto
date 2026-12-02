import os
import re
import socket
import subprocess

import rclpy
from rclpy.node import Node
import rclpy.serialization
from unitree_go.msg import WirelessController


def get_destination_ip():
    destination_ip = os.environ.get("ROUTE_CONTROLLER_DESTINATION_IP")
    if destination_ip:
        return destination_ip

    interface = os.environ.get("ROUTE_CONTROLLER_INTERFACE", "wlan0")
    result = subprocess.run(
        ["ip", "-4", "-o", "addr", "show", "dev", interface],
        capture_output=True,
        text=True,
        check=False,
    )
    if result.returncode != 0:
        raise RuntimeError(
            f"Could not inspect network interface '{interface}': {result.stderr.strip()}"
        )

    match = re.search(r"\binet\s+\S+\s+brd\s+(\S+)", result.stdout)
    if match is None:
        raise RuntimeError(
            f"No IPv4 broadcast address found for '{interface}'. "
            "Set ROUTE_CONTROLLER_INTERFACE or ROUTE_CONTROLLER_DESTINATION_IP."
        )
    return match.group(1)


class UDPControllerServer(Node):

    def __init__(self):
        super().__init__('udp_controller_server')
        self.destination_ip = get_destination_ip()
        self.get_logger().info(
            f"Forwarding /wirelesscontroller to {self.destination_ip}:37021"
        )
        self.js_sub = self.create_subscription(WirelessController, '/wirelesscontroller', self.js_callback, 10)

        self.server = socket.socket(socket.AF_INET, socket.SOCK_DGRAM, socket.IPPROTO_UDP)
        self.server.setsockopt(socket.SOL_SOCKET, socket.SO_REUSEPORT, 1)
        self.server.setsockopt(socket.SOL_SOCKET, socket.SO_BROADCAST, 1)
        self.server.settimeout(0.2)

    def js_callback(self, msg:WirelessController):
        data = rclpy.serialization.serialize_message(msg)
        self.server.sendto(data, (self.destination_ip, 37021))


if __name__ == '__main__':
    rclpy.init(args=None)
    controller = UDPControllerServer()
    rclpy.spin(controller)
