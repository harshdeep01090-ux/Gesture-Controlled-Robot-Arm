"""Drives the running arm through every command and says PASS or FAIL."""
import math
import sys
import time

import rclpy
from geometry_msgs.msg import PoseStamped, Vector3
from rclpy.node import Node
from rclpy.qos import DurabilityPolicy, QoSProfile
from rclpy.time import Time
from sensor_msgs.msg import JointState
from std_msgs.msg import String
from tf2_ros import Buffer, TransformListener


class Check(Node):
    def __init__(self):
        super().__init__('check_arm')
        self.points = {'a': self.declare_parameter('point_a', [0.0] * 3).value,
                       'b': self.declare_parameter('point_b', [0.0] * 3).value}
        self.state = self.gripper = None
        self.joints = {}
        self.failed = False
        keep_last = QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL)
        self.create_subscription(String, 'arm/state', self.on_state, keep_last)
        self.create_subscription(String, 'arm/gripper', self.on_gripper, keep_last)
        self.create_subscription(JointState, 'joint_states', self.on_joints, 10)
        self.pub = self.create_publisher(String, 'arm/command', 10)
        self.steer_pub = self.create_publisher(Vector3, 'arm/steer', 10)
        self.block = None
        self.create_subscription(PoseStamped, 'block/pose', self.on_block, 10)
        self.tf = Buffer()
        self.listener = TransformListener(self.tf, self)

    def on_state(self, msg):
        self.state = msg.data

    def on_gripper(self, msg):
        self.gripper = msg.data

    def on_joints(self, msg):
        self.joints = dict(zip(msg.name, msg.position))

    def on_block(self, msg):
        p = msg.pose.position
        q = msg.pose.orientation
        self.block = (p.x, p.y, p.z)
        self.upright = 1 - 2 * (q.x**2 + q.y**2) > 0.99

    def wait(self, test, limit):
        end = time.monotonic() + limit
        while time.monotonic() < end:
            rclpy.spin_once(self, timeout_sec=0.05)
            if test():
                return True
        return False

    def pause(self, duration):
        self.wait(lambda: False, duration)

    def send(self, word):
        self.pub.publish(String(data=word))

    def expect(self, what, good, detail=''):
        self.failed |= not good
        print(f'{"ok  " if good else "FAIL"} {what} {detail}', flush=True)

    def tcp(self):
        t = self.tf.lookup_transform('world', 'tcp', Time()).transform
        q = t.rotation
        return ((t.translation.x, t.translation.y, t.translation.z),
                1 - 2 * (q.x**2 + q.y**2))  # -1 when the gripper points straight down

    def go(self, word, point):
        before = dict(self.joints)
        self.send(word)
        began = time.monotonic()
        arrived = (self.wait(lambda: self.state == f'moving_to_{point}', 3)
                   and self.wait(lambda: self.state == f'at_{point}', 15))
        took = time.monotonic() - began
        self.pause(0.2)
        turn = max(abs(self.joints[n] - p) for n, p in before.items())
        detail = f'{took:.1f} s, largest joint turn {math.degrees(turn):.0f} deg'
        good = arrived
        if point in self.points:
            place, down = self.tcp()
            error = math.dist(place, self.points[point])
            good = good and error < 0.002 and down < -0.999
            detail += f', {error * 1000:.2f} mm off'
        self.expect(f'{word}: arm reaches {point}', good, detail if arrived else self.state)

    def steer(self, x, y, z, duration):
        end = time.monotonic() + duration
        while time.monotonic() < end:
            self.steer_pub.publish(Vector3(x=x, y=y, z=z))
            self.pause(0.05)

    def check_steering(self):
        """Expects the arm at home."""
        begin, _ = self.tcp()
        self.send('steer')
        self.wait(lambda: self.state == 'steering', 2)
        self.steer(0.05, 0.10, -0.06, 2.5)
        place, down = self.tcp()
        error = math.dist(place, [b + d for b, d in zip(begin, (0.05, 0.10, -0.06))])
        self.expect('steer: arm follows the hand', error < 0.003 and down < -0.999,
                    f'{error * 1000:.2f} mm off')
        self.steer(0.05, 0.10, -1.0, 2.0)
        low = self.tcp()[0][2]
        self.expect('steer: stays above the floor', 0.015 < low < 0.025, f'{low * 100:.1f} cm')
        self.steer(2.0, 0.0, 0.0, 2.0)
        self.expect('steer: reports its limit', self.state == 'steering_at_limit', self.state)
        self.steer(0.0, 0.0, 0.0, 2.5)
        error = math.dist(self.tcp()[0], begin)
        self.expect('steer: comes back from the limit', error < 0.003, f'{error * 1000:.2f} mm off')
        self.steer(0.0, 0.2, 0.0, 0.4)
        ended = self.wait(lambda: self.state == 'steered', 2)
        self.pause(0.2)
        held = dict(self.joints)
        self.steer(0.0, -0.2, 0.0, 0.5)
        self.expect('steer: ends when the hand is lost', ended and max(
            abs(self.joints[n] - p) for n, p in held.items()) < 0.002)

    def check_carry(self):
        """Carries the block from A to B with the same commands that the fingers send."""
        self.go('a', 'a')
        self.expect('block still stands at A', self.upright
                    and math.dist(self.block[:2], self.points['a'][:2]) < 0.005)
        self.send('grip')
        self.expect('grip: holds the block', self.wait(lambda: self.gripper == 'holding', 3),
                    self.gripper)
        grip = math.dist(self.block, self.tcp()[0])
        self.send('next')
        top = 0.0
        began = time.monotonic()
        while self.state != 'at_b' and time.monotonic() - began < 15:
            rclpy.spin_once(self, timeout_sec=0.05)
            top = max(top, self.block[2])
        self.pause(0.2)
        slip = abs(math.dist(self.block, self.tcp()[0]) - grip)
        self.expect('next: carries the block to B', self.state == 'at_b' and top > 0.12
                    and slip < 0.003, f'{time.monotonic() - began:.1f} s, lifted to '
                    f'{top * 100:.0f} cm, slipped {slip * 1000:.1f} mm')
        self.send('grip')
        self.wait(lambda: self.gripper == 'open', 3)
        self.go('home', 'home')
        error = math.dist(self.block[:2], self.points['b'][:2])
        self.expect('grip: block stands at B', self.upright and error < 0.005
                    and abs(self.block[2] - 0.03) < 0.002, f'{error * 1000:.1f} mm off')
        self.send('close')
        self.wait(lambda: self.gripper == 'closed', 3)
        self.send('b')
        self.expect('closed fingers do not land on the block',
                    self.wait(lambda: self.state == 'open_gripper_first', 2), self.state)
        self.send('open')
        self.wait(lambda: self.gripper == 'open', 3)
        self.send('block')
        self.expect('block: it is back at A', self.wait(
            lambda: math.dist(self.block[:2], self.points['a'][:2]) < 0.005, 2))

    def steer_by(self, x, y, z, duration=1.2):
        """Steers once and returns how far the tool point moved."""
        self.send('steer')
        self.wait(lambda: self.state == 'steering', 2)
        begin = self.tcp()[0]
        self.steer(x, y, z, duration)
        moved = [e - b for b, e in zip(begin, self.tcp()[0])]
        self.send('release')
        self.wait(lambda: self.state == 'steered', 2)
        return moved

    def check_directions(self):
        """At home and next to the block, steering must work in every direction."""
        for start in ('home', 'a'):
            self.go(start, start)
            for name, way in (('up', (0.0, 0.0, 0.1)), ('left', (0.0, 0.1, 0.0)),
                              ('down', (0.0, 0.0, -0.1)), ('right', (0.0, -0.1, 0.0)),
                              ('back', (-0.07, 0.0, 0.0)), ('forward', (0.07, 0.0, 0.0))):
                error = math.dist(self.steer_by(*way), way)
                self.expect(f'steer {name} from {start}', error < 0.01, f'{error * 1000:.1f} mm off')
        # Straight through the block: it may be pushed, but the arm must not get stuck
        self.go('home', 'home')
        self.send('block')
        self.pause(0.5)
        self.go('a', 'a')
        moved = self.steer_by(0.0, 0.1, 0.0)
        self.expect('steer: pushes the block aside', moved[1] > 0.09, f'{moved[1] * 100:.1f} cm')
        moved = self.steer_by(0.0, 0.0, 0.1)
        self.expect('steer: gets away from the block', moved[2] > 0.09, f'{moved[2] * 100:.1f} cm')
        self.go('home', 'home')
        self.steer_by(0.0, 0.0, 0.5, 2.5)
        self.go('home', 'home')  # also from the highest spot
        self.send('block')
        self.pause(0.5)

    def check_task(self):
        """The whole job by itself, there, back, and with the block turned."""
        for name, there in (('A to B', 'b'), ('B to A', 'a')):
            self.run_task(name, there)
        self.go('a', 'a')
        self.steer_by(0.03, 0.06, 0.0)  # knocks the block out of place
        self.go('home', 'home')
        self.run_task('from where it was pushed to', 'b')
        self.send('task')
        self.wait(lambda: self.state == 'moving_to_drop', 12)
        self.pause(1.0)
        self.send('stop')
        good = self.wait(lambda: self.state == 'stopped', 3)
        self.pause(1.0)
        self.expect('task: stop ends it', good and self.state == 'stopped'
                    and self.gripper == 'holding', self.state)
        self.run_task('goes on with the block in the gripper', 'b')

    def run_task(self, name, there):
        begin = self.block[:2]
        self.send('task')
        began = time.monotonic()
        self.wait(lambda: self.state not in ('task_done', 'task_failed'), 2)
        done = self.wait(lambda: self.state in ('task_done', 'task_failed'), 25)
        self.pause(0.3)
        error = math.dist(self.block[:2], self.points[there][:2])
        self.expect(f'task: {name}', done and self.state == 'task_done' and error < 0.01
                    and self.upright, f'{time.monotonic() - began:.1f} s, block from '
                    f'({begin[0]:.2f}, {begin[1]:.2f}) to {error * 1000:.1f} mm from {there.upper()}, '
                    f'{self.state}')

    def check_saving(self):
        """Expects the arm away from A and B."""
        original = dict(self.points)
        here, held = self.tcp()[0], dict(self.joints)
        self.send('save')
        self.expect('save: this spot becomes A', self.wait(lambda: self.state == 'saved_a', 2),
                    self.state)
        self.send('save')
        self.expect('save: B is refused at the same spot',
                    self.wait(lambda: self.state == 'too_close_to_a', 2), self.state)
        self.points['a'] = here
        self.go('next', 'b')
        self.go('next', 'a')
        same = max(abs(self.joints[n] - held[n]) for n in held if 'finger' not in n) < 0.002
        self.expect('next: same arm shape as when saved', same)
        self.send('reset')
        self.wait(lambda: self.state == 'points_reset', 2)
        self.points = original
        self.go('a', 'a')

    def run(self):
        if not self.wait(lambda: self.state == 'ready' and self.joints
                         and self.pub.get_subscription_count()
                         and self.steer_pub.get_subscription_count()
                         and self.tf.can_transform('world', 'tcp', Time()), 45):
            self.expect('arm starts', False, str(self.state))
            return
        self.pause(0.5)
        part = self.declare_parameter('part', 'all').value
        if part in ('all', 'moves'):
            self.check_moves()
        if part in ('all', 'carry') and self.block:
            self.check_carry()
        if part in ('all', 'directions') and self.block:
            self.check_directions()
        if part in ('all', 'task') and self.block:
            self.check_task()
        if part in ('all', 'steer'):
            self.go('home', 'home')
            self.check_steering()
            self.check_saving()

    def check_moves(self):
        self.go('a', 'a')
        self.go('b', 'b')
        self.go('next', 'a')
        self.go('next', 'b')

        for word, state, finger in (('close', 'closed', 0.0), ('open', 'open', 0.04),
                                    ('grip', 'closed', 0.0)):
            self.send(word)
            good = self.wait(lambda: self.gripper == state, 5)
            self.pause(0.1)
            self.expect(f'{word}: gripper is {state}',
                        good and abs(self.joints['left_finger_joint'] - finger) < 1e-3)

        # During a move: the gripper works, another move is ignored, and stop holds the arm
        self.send('open')
        self.wait(lambda: self.gripper == 'open', 3)
        self.send('next')
        self.wait(lambda: self.state == 'moving_to_a', 3)
        self.send('grip')
        self.send('b')
        self.pause(0.6)
        self.expect('gripper closes during a move', self.gripper == 'closing'
                    and self.state == 'moving_to_a')
        self.send('stop')
        good = self.wait(lambda: self.state == 'stopped', 3)
        self.pause(0.2)
        held = dict(self.joints)
        self.pause(0.7)
        drift = max(abs(self.joints[n] - held[n]) for n in held if 'finger' not in n)
        place, _ = self.tcp()
        between = min(math.dist(place, p) for p in self.points.values())
        self.expect('stop: arm holds between A and B', good and drift < 0.002 and between > 0.01,
                    f'{between * 100:.0f} cm from the nearest point')
        self.send('open')
        self.wait(lambda: self.gripper == 'open', 3)
        self.go('next', 'a')
        self.go('home', 'home')


def main():
    rclpy.init()
    check = Check()
    check.run()
    print('FAIL' if check.failed else 'PASS', flush=True)
    sys.exit(check.failed)
