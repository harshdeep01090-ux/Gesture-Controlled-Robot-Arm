"""Lets the finger tracking on Windows talk to the arm, as Ubuntu cannot see the webcam.

Listens on this computer only. Each line received is a command for /arm/command,
or "offset x y z" in metres for /arm/steer while steering.
Sends back lines such as "arm at_a", "gripper open" and "save a" on every change and once per second.
"""
import socket
import threading

import rclpy
from geometry_msgs.msg import Vector3
from rclpy.executors import ExternalShutdownException
from rclpy.node import Node
from rclpy.qos import DurabilityPolicy, QoSProfile
from std_msgs.msg import String

from gesture_arm_control.arm_commander import COMMANDS, STEER_COMMANDS


class GestureBridge(Node):
    def __init__(self):
        super().__init__('gesture_bridge')
        port = self.declare_parameter('port', 47700).value
        self.status = {'arm': 'starting', 'gripper': 'unknown', 'save': 'a'}
        self.peers = set()
        self.lock = threading.Lock()
        self.pub = self.create_publisher(String, 'arm/command', 10)
        self.steer_pub = self.create_publisher(Vector3, 'arm/steer', 10)
        keep_last = QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL)
        self.create_subscription(
            String, 'arm/state', lambda m: self.changed('arm', m.data), keep_last)
        self.create_subscription(
            String, 'arm/gripper', lambda m: self.changed('gripper', m.data), keep_last)
        self.create_subscription(
            String, 'arm/next_save', lambda m: self.changed('save', m.data), keep_last)
        self.create_timer(1.0, self.report)
        self.server = socket.create_server(('127.0.0.1', port))
        threading.Thread(target=self.accept, daemon=True).start()
        self.get_logger().info(f'waiting for finger control on port {port}')

    def changed(self, name, value):
        self.status[name] = value
        self.report()

    def report(self):
        data = ''.join(f'{name} {value}\n' for name, value in self.status.items()).encode()
        with self.lock:
            clients = list(self.peers)
        for client in clients:
            try:
                client.sendall(data)
            except OSError:
                self.drop(client)

    def drop(self, client):
        with self.lock:
            self.peers.discard(client)
        client.close()

    def accept(self):
        while True:
            try:
                client, _ = self.server.accept()
            except OSError:
                return
            client.settimeout(1.0)  # for sending, so a stuck client cannot block the node
            with self.lock:
                self.peers.add(client)
            threading.Thread(target=self.listen, args=(client,), daemon=True).start()

    def listen(self, client):
        self.get_logger().info('finger control connected')
        buffer = b''
        while True:
            try:
                data = client.recv(256)
            except TimeoutError:
                continue
            except OSError:
                break
            if not data:
                break
            *lines, buffer = (buffer + data).split(b'\n')
            for line in lines:
                word = line.decode(errors='replace').strip()
                if word.startswith('offset '):
                    try:
                        x, y, z = (float(v) for v in word.split()[1:])
                    except ValueError:
                        continue
                    self.steer_pub.publish(Vector3(x=x, y=y, z=z))
                elif word in COMMANDS + STEER_COMMANDS:
                    self.get_logger().info(f'finger command: {word}')
                    self.pub.publish(String(data=word))
            buffer = buffer[-128:]
        self.drop(client)
        self.get_logger().info('finger control disconnected')


def main():
    rclpy.init()
    try:
        rclpy.spin(GestureBridge())
    except (KeyboardInterrupt, ExternalShutdownException):
        pass
