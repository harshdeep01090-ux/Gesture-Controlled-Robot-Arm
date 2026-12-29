"""Live steering: the tool point follows a moving target in small, checked steps.

Every step goes through MoveIt's solver, which refuses poses that are out of reach or touch
the floor, the arm itself or an obstacle. The gripper keeps the direction it had at the start.
"""
import math

from geometry_msgs.msg import Pose
from moveit_msgs.srv import GetPositionFK, GetPositionIK
from rclpy.duration import Duration
from trajectory_msgs.msg import JointTrajectory, JointTrajectoryPoint

from gesture_arm_control.sim_driver import ARM

PERIOD = 1 / 30
SILENCE = 0.5          # seconds without a new target before steering ends by itself
PULL = 6.0             # how eagerly the arm closes the gap to the target, per second
JOINT_SPEED = 2.0      # rad/s, the slowest joint's limit
MARGIN = 0.02          # rad: stay this far from a joint's end, as MoveIt refuses to start beyond it


class Steering:
    """Used inside arm_commander, which decides when steering may start."""

    def __init__(self, node, box, speed, acceleration, on_state, limits, forbidden):
        """limits: lowest and highest angle of each joint. forbidden(here, there, turn): True for
        a step that must not be taken."""
        self.node, self.limits, self.forbidden = node, limits, forbidden
        self.low, self.high = box[:3], box[3:]
        self.speed, self.acceleration = speed, acceleration
        self.on_state = on_state
        self.fk = node.create_client(GetPositionFK, 'compute_fk')
        self.ik = node.create_client(GetPositionIK, 'compute_ik')
        self.pub = node.create_publisher(JointTrajectory, 'arm_controller/joint_trajectory', 1)
        self.active = False
        self.session = 0       # answers that belong to an earlier session are ignored
        self.timer = node.create_timer(PERIOD, self.tick)

    def ready(self):
        return self.fk.service_is_ready() and self.ik.service_is_ready()

    def start(self, joints):
        self.active, self.waiting = True, True
        self.session += 1
        self.joints = [joints[n] for n in ARM]
        self.offset = (0.0, 0.0, 0.0)
        self.velocity = [0.0, 0.0, 0.0]
        self.heard = self.stepped = self.free = self.now()
        self.limited = False
        session = self.session
        self.locate(joints, lambda pose: self.on_start_pose(pose, session))

    def locate(self, joints, on_pose):
        """Calls on_pose with the tool point's pose for these joints, or None if that fails."""
        request = GetPositionFK.Request(fk_link_names=['tcp'])
        request.header.frame_id = 'world'
        request.robot_state.is_diff = True
        request.robot_state.joint_state.name = ARM
        request.robot_state.joint_state.position = [joints[n] for n in ARM]

        def on_answer(future):
            answer = future.result()
            on_pose(answer.pose_stamped[0].pose if answer.error_code.val == 1 else None)
        self.fk.call_async(request).add_done_callback(on_answer)

    def on_start_pose(self, pose, session):
        if session != self.session or not self.active:
            return
        if pose is None:
            self.end()
            return
        self.place = [pose.position.x, pose.position.y, pose.position.z]
        self.origin = tuple(self.place)
        self.turn = pose.orientation
        self.waiting = False

    def move_to(self, offset):
        """offset: metres from where the tool point was when steering began."""
        if self.active and all(math.isfinite(v) for v in offset):
            self.offset, self.heard = offset, self.now()

    def end(self):
        if self.active:
            self.active = False
            self.on_state('steered')

    def now(self):
        return self.node.get_clock().now().nanoseconds * 1e-9

    def tick(self):
        if not self.active:
            return
        now = self.now()
        if now - self.heard > SILENCE:
            self.node.get_logger().warning('No hand position any more, steering ends')
            self.end()
            return
        if self.waiting:
            return
        dt = min(max(now - self.stepped, 0.001), 0.1)
        self.stepped = now
        # The start may be outside the box, for example after home. It must not jump in.
        goal = [min(max(o + d, min(lo, p)), max(hi, p)) for o, d, lo, hi, p in
                zip(self.origin, self.offset, self.low, self.high, self.place)]
        wish = [PULL * (g - p) for g, p in zip(goal, self.place)]
        wish = shorten(wish, self.speed)
        change = shorten([w - v for w, v in zip(wish, self.velocity)], self.acceleration * dt)
        self.velocity = [v + c for v, c in zip(self.velocity, change)]
        step = [v * dt for v in self.velocity]
        if math.hypot(*step) < 1e-5:
            return
        # If the full step is refused, slide along the limit by leaving out one direction
        steps = [step] + [[0.0 if i == k else s for i, s in enumerate(step)] for k in range(3)]
        steps = [s for i, s in enumerate(steps) if i == 0 or 1e-4 < math.hypot(*s)]
        self.waiting = True
        self.attempt(steps, 0, dt, self.session)

    def attempt(self, steps, number, dt, session):
        place = [p + s for p, s in zip(self.place, steps[number])]
        if self.forbidden(self.place, place, self.turn):
            self.refused(steps, number, dt, session)
            return
        request = GetPositionIK.Request()
        ask = request.ik_request
        ask.group_name, ask.ik_link_name, ask.avoid_collisions = 'arm', 'tcp', True
        ask.timeout = Duration(seconds=0.01).to_msg()
        ask.robot_state.is_diff = True
        ask.robot_state.joint_state.name = ARM
        ask.robot_state.joint_state.position = self.joints
        ask.pose_stamped.header.frame_id = 'world'
        pose = Pose(orientation=self.turn)
        pose.position.x, pose.position.y, pose.position.z = place
        ask.pose_stamped.pose = pose

        def on_answer(future):
            if session != self.session or not self.active:
                return
            answer = future.result()
            good = answer.error_code.val == 1
            if good:
                found = dict(zip(answer.solution.joint_state.name,
                                 answer.solution.joint_state.position))
                joints = [found[n] for n in ARM]
                # The solver may jump to a different arm shape. Never follow that.
                good = all(abs(a - b) <= JOINT_SPEED * dt and inside(a, b, *limit)
                           for a, b, limit in zip(joints, self.joints, self.limits))
            if good:
                self.velocity = [s / dt for s in steps[number]]
                self.place, self.joints = place, joints
                self.publish(dt)
                self.waiting = False
                self.report_limit(number == 0)
            else:
                self.refused(steps, number, dt, session)
        self.ik.call_async(request).add_done_callback(on_answer)

    def refused(self, steps, number, dt, session):
        if number + 1 < len(steps):
            self.attempt(steps, number + 1, dt, session)
            return
        self.velocity = [0.0, 0.0, 0.0]
        self.waiting = False
        self.report_limit(False)

    def report_limit(self, free):
        now = self.now()
        if free:
            self.free = now
        limited = now - self.free > 0.3
        if limited != self.limited:
            self.limited = limited
            self.on_state('steering_at_limit' if limited else 'steering')

    def publish(self, dt):
        path = JointTrajectory(joint_names=ARM)
        # A little longer than one step, so that the arm does not stop and go between steps
        path.points = [JointTrajectoryPoint(
            positions=self.joints, time_from_start=Duration(seconds=1.5 * dt).to_msg())]
        self.pub.publish(path)


def inside(new, old, low, high):
    """True if the angle keeps away from the joint's ends, or at least does not get closer."""
    return (new >= low + MARGIN or new >= old) and (new <= high - MARGIN or new <= old)


def shorten(vector, limit):
    size = math.hypot(*vector)
    return [v * limit / size for v in vector] if size > limit else list(vector)
