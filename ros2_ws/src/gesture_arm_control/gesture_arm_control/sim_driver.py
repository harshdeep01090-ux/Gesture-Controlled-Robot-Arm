"""Stands in for the motors: follows joint paths and publishes /joint_states.

With physics, MuJoCo moves the arm, and there is a block to pick up. Without it, the joints
follow their paths exactly. It offers the same actions as the standard ROS 2 joint trajectory
controller.
"""
import threading
import time

import rclpy
from control_msgs.action import FollowJointTrajectory
from geometry_msgs.msg import PoseStamped
from rclpy.action import ActionServer, CancelResponse, GoalResponse
from rclpy.callback_groups import ReentrantCallbackGroup
from rclpy.executors import ExternalShutdownException, MultiThreadedExecutor
from rclpy.node import Node
from rclpy.qos import DurabilityPolicy, QoSProfile
from sensor_msgs.msg import JointState
from std_msgs.msg import Bool
from std_srvs.srv import Trigger
from trajectory_msgs.msg import JointTrajectory
from visualization_msgs.msg import Marker

ARM = ['base_joint', 'shoulder_joint', 'elbow_joint',
       'wrist_roll_joint', 'wrist_pitch_joint', 'hand_roll_joint']
FINGER = 'left_finger_joint'
PERIOD = 0.01
CLOSE_ENOUGH = 0.002   # radians: the arm has arrived
BLOCKED = 0.05         # radians: something keeps the arm from arriving


def seconds(duration):
    return duration.sec + duration.nanosec * 1e-9


def interpolate(t, t0, t1, p0, p1, v0, v1):
    """Position between two path points: a smooth cubic if speeds are known, else a line."""
    h = t1 - t0
    s = min(max((t - t0) / h, 0.0), 1.0) if h > 0 else 1.0
    if v0 is None or v1 is None:
        return p0 + s * (p1 - p0)
    return ((2 * s**3 - 3 * s**2 + 1) * p0 + (s**3 - 2 * s**2 + s) * h * v0
            + (3 * s**2 - 2 * s**3) * p1 + (s**3 - s**2) * h * v1)


class Path:
    """Joint goals over time. points: (seconds, positions, speeds or None)."""

    def __init__(self, names, points):
        self.names, self.points = names, points
        self.began = time.monotonic()
        self.length = points[-1][0]
        self.i = 0

    def at(self, now):
        t = now - self.began
        while self.i < len(self.points) - 2 and t > self.points[self.i + 1][0]:
            self.i += 1
        t0, p0, v0 = self.points[self.i]
        t1, p1, v1 = self.points[min(self.i + 1, len(self.points) - 1)]
        return {n: interpolate(t, t0, t1, p0[k], p1[k], v0 and v0[k], v1 and v1[k])
                for k, n in enumerate(self.names)}


class SimDriver(Node):
    def __init__(self):
        super().__init__('sim_driver')

        def setting(name, default):
            return self.declare_parameter(name, default).value
        home = setting('home', [0.0] * 6)
        finger = setting('finger_open', 0.04)
        self.goal = dict(zip(ARM, home)) | {FINGER: finger}  # where the motors pull to
        self.position = dict(self.goal)                      # where the joints are
        self.block_size = setting('block_size', [0.04, 0.04, 0.06])
        self.physics = None
        if setting('physics', False):
            from gesture_arm_control.physics import Physics
            self.physics = Physics(setting('robot_description', ''), self.goal,
                                   setting('point_a', [0.32, 0.2, 0.03])[:2],
                                   self.block_size, setting('block_mass', 0.1))
        self.lock = threading.Lock()
        self.newest = {}   # controller name -> the goal that may move it
        self.paths = {}    # controller name -> its running path
        self.held = False
        self.held_since = 0.0

        group = ReentrantCallbackGroup()
        self.servers = [
            self.make_server('arm_controller', ARM, group),
            self.make_server('gripper_controller', [FINGER], group),
        ]
        self.create_subscription(JointTrajectory, 'arm_controller/joint_trajectory',
                                 self.on_step, 1, callback_group=group)
        self.pub = self.create_publisher(JointState, 'joint_states', 10)
        self.create_timer(0.02, self.publish, callback_group=group)
        if self.physics:
            self.pose_pub = self.create_publisher(PoseStamped, 'block/pose', 10)
            self.marker_pub = self.create_publisher(Marker, 'block/marker', 10)
            self.held_pub = self.create_publisher(
                Bool, 'arm/holding', QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL))
            self.held_pub.publish(Bool(data=False))
            self.create_service(Trigger, 'reset_block', self.on_reset, callback_group=group)
            self.create_timer(0.04, self.publish_block, callback_group=group)
        threading.Thread(target=self.run, daemon=True).start()

    # ----- motion -----
    def run(self):
        """Moves the joints in real time, in steps of 1 ms."""
        step = 0.001  # as in physics.py
        clock = time.monotonic()
        while rclpy.ok():
            now = time.monotonic()
            clock = max(clock, now - 0.1)  # after a hiccup, do not race to catch up
            while clock < now:
                clock += step
                with self.lock:
                    before = dict(self.goal)
                    for path in self.paths.values():
                        self.goal.update(path.at(clock))
                    if self.physics:
                        self.physics.step(self.goal, {n: (g - before[n]) / step
                                                      for n, g in self.goal.items()})
                        self.position = self.physics.positions()
                    else:
                        self.position = dict(self.goal)
            time.sleep(0.002)

    def make_server(self, name, joints, group):
        def on_goal(goal):
            path = goal.trajectory
            times = [seconds(p.time_from_start) for p in path.points]
            good = (sorted(path.joint_names) == sorted(joints) and times
                    and all(a < b for a, b in zip(times, times[1:]))
                    and all(len(p.positions) == len(joints) for p in path.points))
            if not good:
                self.get_logger().error(f'{name}: refused a bad path')
            return GoalResponse.ACCEPT if good else GoalResponse.REJECT

        return ActionServer(
            self, FollowJointTrajectory, f'{name}/follow_joint_trajectory',
            execute_callback=lambda handle: self.follow(name, handle),
            goal_callback=on_goal,
            cancel_callback=lambda _: CancelResponse.ACCEPT,
            callback_group=group)

    def on_step(self, path):
        """Live steering: one point at a time, without an action. Replaces a running path."""
        if sorted(path.joint_names) != sorted(ARM) or len(path.points) != 1:
            self.get_logger().error('refused a bad live step')
            return
        point = path.points[0]
        with self.lock:
            self.newest['arm_controller'] = None
            start = [self.goal[n] for n in path.joint_names]
            self.paths['arm_controller'] = Path(path.joint_names, [
                (0.0, start, None),
                (max(seconds(point.time_from_start), PERIOD), point.positions, None)])

    def follow(self, name, handle):
        request = handle.request.trajectory
        names = request.joint_names
        points = [(seconds(p.time_from_start), p.positions, p.velocities or None)
                  for p in request.points]
        with self.lock:
            self.newest[name] = handle
            if points[0][0] > 0:  # start from where the joints are now
                points.insert(0, (0.0, [self.position[n] for n in names], [0.0] * len(names)))
            path = self.paths[name] = Path(names, points)

        result = FollowJointTrajectory.Result()
        while rclpy.ok():
            time.sleep(PERIOD)
            late = time.monotonic() - path.began - path.length
            with self.lock:
                if self.newest[name] is not handle:
                    result.error_string = 'replaced by a newer path'
                    handle.abort()
                    return result
                if handle.is_cancel_requested:
                    self.paths.pop(name, None)
                    handle.canceled()
                    return result
                error = max(abs(self.position[n] - g) for n, g in zip(names, points[-1][1]))
            # The gripper may stop early, at the block. That is not a fault.
            if late > 0 and (error < CLOSE_ENOUGH or name == 'gripper_controller' or late > 0.5):
                break
        if name == 'arm_controller' and error > BLOCKED:
            result.error_code = FollowJointTrajectory.Result.GOAL_TOLERANCE_VIOLATED
            result.error_string = 'something is in the way'
            handle.abort()
            return result
        handle.succeed()
        return result

    # ----- block -----
    def on_reset(self, _, answer):
        with self.lock:
            answer.success = self.physics.reset_block()
        answer.message = 'block is back' if answer.success else 'the gripper is in the way'
        return answer

    def publish_block(self):
        with self.lock:
            place, turn = self.physics.block()
            touching = self.physics.holding()
        now = time.monotonic()
        if touching == self.held:
            self.held_since = now
        elif now - self.held_since > 0.1:  # ignore flickers
            self.held = touching
            self.held_pub.publish(Bool(data=touching))
        msg = PoseStamped()
        msg.header.frame_id = 'world'
        msg.header.stamp = self.get_clock().now().to_msg()
        p, q = msg.pose.position, msg.pose.orientation
        p.x, p.y, p.z = (float(v) for v in place)
        q.w, q.x, q.y, q.z = (float(v) for v in turn)
        self.pose_pub.publish(msg)
        marker = Marker(header=msg.header, ns='block', type=Marker.CUBE, pose=msg.pose)
        marker.scale.x, marker.scale.y, marker.scale.z = self.block_size
        marker.color.r, marker.color.g, marker.color.b, marker.color.a = 0.95, 0.75, 0.1, 1.0
        self.marker_pub.publish(marker)

    def publish(self):
        msg = JointState()
        msg.header.stamp = self.get_clock().now().to_msg()
        with self.lock:
            joints = dict(self.position)
        joints.setdefault('right_finger_joint', joints[FINGER])
        msg.name = list(joints)
        msg.position = [float(v) for v in joints.values()]
        self.pub.publish(msg)


def main():
    rclpy.init()
    executor = MultiThreadedExecutor(num_threads=6)
    executor.add_node(SimDriver())
    try:
        executor.spin()
    except (KeyboardInterrupt, ExternalShutdownException):
        pass
