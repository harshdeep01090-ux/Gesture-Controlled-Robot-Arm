"""Sends commands to the arm: `send next`, or `send` alone to type them one by one."""
import sys
import time

import rclpy
from std_msgs.msg import String

from gesture_arm_control.arm_commander import COMMANDS


def main():
    words = sys.argv[1:]
    wrong = [w for w in words if w not in COMMANDS]
    if wrong:
        sys.exit(f'Unknown command {wrong[0]}. Use: {", ".join(COMMANDS)}')
    rclpy.init()
    node = rclpy.create_node('send_command')
    pub = node.create_publisher(String, 'arm/command', 10)
    print('Looking for the arm...')
    deadline = time.monotonic() + 15
    while pub.get_subscription_count() == 0:
        if time.monotonic() > deadline:
            sys.exit('The arm is not running. Start it first.')
        time.sleep(0.1)

    def send(word):
        pub.publish(String(data=word))
        pub.wait_for_all_acked()

    if words:
        for word in words:
            send(word)
        return
    print(f'Type a command and press Enter: {", ".join(COMMANDS)}. Type q to quit.')
    try:
        while (word := input('> ').strip().lower()) != 'q':
            if word in COMMANDS:
                send(word)
            elif word:
                print('Use:', ', '.join(COMMANDS))
    except (EOFError, KeyboardInterrupt):
        pass
