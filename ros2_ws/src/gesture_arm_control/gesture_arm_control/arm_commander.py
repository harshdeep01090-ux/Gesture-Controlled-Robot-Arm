"""Turns one-word commands on /arm/command into motion.

  a, b     move to point A or B          open, close   move the gripper
  next     move to the other point       grip          open if closed, close if open
  home     go back to the start pose     stop          stop the arm where it is
  save     make this spot the new A, and the next time the new B, and so on
  save_a, save_b   choose the point      reset         back to the points in arm.yaml
  block    put the block back at its start
  task     by itself: fetch the block, put it at B (or at A if it is at B already), go home

Moves between points go up, across and down, so that they do not knock over the block.
A new move is ignored while the arm is moving; stop always works. The gripper is
independent, so it can open or close during a move.
Hand steering uses two more words, steer and release. In between, /arm/steer holds how far
the tool point should be from where it was at steer, in metres.
During a task only stop is accepted.
Publishes /arm/state (such as moving_to_a, at_a, stopped, steering, saved_a), /arm/gripper
and /arm/next_save (a or b).
"""
import json
import math
import xml.etree.ElementTree as ElementTree
from pathlib import Path

import rclpy
from control_msgs.action import FollowJointTrajectory
from geometry_msgs.msg import Pose, PoseStamped, Quaternion, Vector3
from moveit_msgs.action import MoveGroup
from moveit_msgs.msg import (AttachedCollisionObject, CollisionObject, Constraints,
                             JointConstraint, MoveItErrorCodes, OrientationConstraint,
                             PlanningScene, PlanningSceneComponents, PositionConstraint)
from moveit_msgs.srv import ApplyPlanningScene, GetPlanningScene
from rclpy.action import ActionClient
from rclpy.duration import Duration
from rclpy.executors import ExternalShutdownException
from rclpy.node import Node
from rclpy.qos import DurabilityPolicy, QoSProfile
from sensor_msgs.msg import JointState
from shape_msgs.msg import SolidPrimitive
from std_msgs.msg import Bool, String
from std_srvs.srv import Trigger
from trajectory_msgs.msg import JointTrajectoryPoint
from visualization_msgs.msg import Marker, MarkerArray

from gesture_arm_control.sim_driver import ARM, FINGER
from gesture_arm_control.steering import Steering

COMMANDS = ('a', 'b', 'next', 'home', 'open', 'close', 'grip', 'stop',
            'save', 'save_a', 'save_b', 'reset', 'block', 'task')
STEER_COMMANDS = ('steer', 'release')
# PTP takes the same direct path every time, LIN moves the tool point in a straight line.
# OMPL searches for a way around obstacles.
PTP, LIN = ('pilz_industrial_motion_planner', 'PTP'), ('pilz_industrial_motion_planner', 'LIN')
OMPL = ('ompl', '')
DOWN = Quaternion(x=0.0, y=1.0, z=0.0, w=0.0)
TRAVEL = 0.16        # metres: height of the tool point on the way between points
SHRINK = 0.004       # metres: MoveIt sees the block this much smaller, so touching it is fine
FINGER_SPEED = 0.05  # m/s
CLOSEST = 0.03       # metres: A and B must be at least this far apart
TIP = 0.01           # metres: the fingertips reach this far below the tool point
FINGER_SIZE = (0.022, 0.012)  # metres: across and along the way the fingers slide
LOWEST = 0.02        # metres: lowest tool point for a grip


class ArmCommander(Node):
    def __init__(self):
        super().__init__('arm_commander')
        def setting(name, default):
            return self.declare_parameter(name, default).value
        self.points = {'a': setting('point_a', [0.32, 0.20, 0.10]),
                       'b': setting('point_b', [0.32, -0.20, 0.10])}
        self.original = {name: list(place) for name, place in self.points.items()}
        self.saved = {}          # joint angles of the points saved by hand
        self.next_save = 'a'
        self.points_file = setting('points_file', 'none')
        self.load_points()
        self.home = setting('home', [0.0, 0.4, 1.2, 0.0, 1.5416, 0.0])
        self.finger = {'open': setting('finger_open', 0.04),
                       'closed': setting('finger_closed', 0.0)}
        self.speed = setting('speed', 0.5)

        self.ready = False
        self.at = None           # where the arm rests, if it is at a known place
        self.target = None       # where it is going, or was going last
        self.moving = False
        self.stopping = False
        self.goal = None         # MoveIt's handle of the running move
        self.stages = []         # what is left of the running move
        self.block = None        # the block's pose, if there is a block
        self.shown = None        # the block's pose that MoveIt knows
        self.scene_block = 'hidden'  # in MoveIt's scene: hidden, shown or held
        self.leaving = False     # the arm moves away from the block and may touch it
        self.task = None         # steps left of the running task
        self.spots = {}          # places of the running task: x, y, z, turn
        self.holding = False     # the fingers press on the block
        self.gripper = 'open'
        self.gripper_goals = 0

        keep_last = QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL)
        self.state_pub = self.create_publisher(String, 'arm/state', keep_last)
        self.gripper_pub = self.create_publisher(String, 'arm/gripper', keep_last)
        self.save_pub = self.create_publisher(String, 'arm/next_save', keep_last)
        self.marker_pub = self.create_publisher(MarkerArray, 'arm/points', keep_last)
        self.create_subscription(String, 'arm/command', self.on_command, 10)

        self.move_client = ActionClient(self, MoveGroup, 'move_action')
        self.gripper_client = ActionClient(
            self, FollowJointTrajectory, 'gripper_controller/follow_joint_trajectory')
        self.scene_client = self.create_client(ApplyPlanningScene, 'apply_planning_scene')
        self.known_client = self.create_client(GetPlanningScene, 'get_planning_scene')

        self.joints = {}
        self.create_subscription(JointState, 'joint_states', self.on_joints, 10)
        self.steering = Steering(self, setting('steer_box', [0.15, -0.4, 0.04, 0.5, 0.4, 0.45]),
                                 setting('steer_speed', 0.3), setting('steer_acceleration', 1.5),
                                 self.set_state, joint_limits(setting('robot_description', '')),
                                 self.lands_on_block)
        self.create_subscription(
            Vector3, 'arm/steer', lambda m: self.steering.move_to((m.x, m.y, m.z)), 10)

        self.block_size = setting('block_size', [0.04, 0.04, 0.06])
        self.create_subscription(PoseStamped, 'block/pose', self.on_block, 10)
        self.create_subscription(Bool, 'arm/holding', self.on_holding, keep_last)
        self.reset_client = self.create_client(Trigger, 'reset_block')
        self.create_timer(0.2, self.sync_block)

        self.show_points()
        self.set_state('starting')
        self.startup = self.create_timer(0.5, self.wait_for_moveit)

    # ----- start -----
    def wait_for_moveit(self):
        if not (self.move_client.server_is_ready() and self.gripper_client.server_is_ready()
                and self.scene_client.service_is_ready() and self.known_client.service_is_ready()
                and self.steering.ready()
                and self.joints):
            return
        self.startup.cancel()
        # The floor, 5 mm below the base so that they do not touch
        floor = CollisionObject(id='floor', operation=CollisionObject.ADD)
        floor.header.frame_id = 'world'
        floor.primitives = [SolidPrimitive(type=SolidPrimitive.BOX, dimensions=[2.0, 2.0, 0.02])]
        pose = Pose()
        pose.position.z = -0.015
        floor.primitive_poses = [pose]
        scene = PlanningScene(is_diff=True)
        scene.robot_state.is_diff = True
        scene.world.collision_objects = [floor]
        future = self.scene_client.call_async(ApplyPlanningScene.Request(scene=scene))
        future.add_done_callback(self.on_floor)

    def on_floor(self, future):
        if not future.result().success:
            self.get_logger().error('MoveIt did not accept the floor. The arm stays off.')
            return
        self.startup = self.create_timer(0.2, self.ask_moveit)

    def ask_moveit(self):
        """MoveIt refuses moves until it knows where the joints are, so wait for that."""
        ask = GetPlanningScene.Request()
        ask.components.components = PlanningSceneComponents.ROBOT_STATE
        self.known_client.call_async(ask).add_done_callback(self.on_known)

    def on_known(self, future):
        state = future.result().scene.robot_state.joint_state
        known = dict(zip(state.name, state.position))
        if self.ready or any(abs(known.get(n, 9.0) - self.joints[n]) > 0.005 for n in ARM):
            return
        self.startup.cancel()
        self.ready = True
        self.gripper_pub.publish(String(data=self.gripper))
        self.save_pub.publish(String(data=self.next_save))
        self.set_state('ready')

    # ----- commands -----
    def on_joints(self, msg):
        self.joints = dict(zip(msg.name, msg.position))

    def on_command(self, msg):
        word = msg.data.strip().lower()
        if word not in COMMANDS + STEER_COMMANDS:
            self.get_logger().warning(f'Unknown command "{word}". Use: {", ".join(COMMANDS)}')
        elif not self.ready:
            self.get_logger().warning(f'Ignored "{word}": still starting')
        elif word == 'stop':
            self.stop()
        elif self.task is not None:
            self.get_logger().warning(f'Ignored "{word}": a task is running')
        elif word in ('open', 'close', 'grip'):
            wanted = {'open': 'open', 'close': 'closed'}.get(
                word, 'closed' if self.gripper == 'open' else 'open')
            self.move_gripper(wanted)
        elif word == 'block':
            self.reset_block()
        elif word == 'release':
            self.steering.end()
        elif self.moving or self.steering.active:
            self.get_logger().warning(f'Ignored "{word}": the arm is still moving')
        elif word == 'steer':
            self.at = self.target = None
            self.set_state('steering')
            self.steering.start(self.joints)
            self.sync_block()
        elif word.startswith('save'):
            self.save(word[-1] if '_' in word else self.next_save)
        elif word == 'reset':
            self.reset_points()
        elif word == 'task':
            self.start_task()
        else:
            if word == 'next':
                # After a stop, carry on to where it was going
                resume = self.target if self.target in self.points else 'a'
                word = {'a': 'b', 'b': 'a'}.get(self.at, resume)
            self.start_move(word)

    # ----- points -----
    def save(self, name):
        joints = dict(self.joints)
        self.moving = True  # no other move until MoveIt has answered

        def on_pose(pose):
            if pose is None:
                self.finish('save_failed')
                return
            place = [pose.position.x, pose.position.y, pose.position.z]
            other = 'b' if name == 'a' else 'a'
            if math.dist(place, self.points[other]) < CLOSEST:
                self.finish(f'too_close_to_{other}')
                return
            self.points[name] = place
            self.saved[name] = [joints[n] for n in ARM]
            self.at = self.target = name
            self.next_save = other
            self.store_points()
            self.show_points()
            self.save_pub.publish(String(data=other))
            self.finish(f'saved_{name}')
        self.steering.locate(joints, on_pose)

    def reset_points(self):
        self.points = {name: list(place) for name, place in self.original.items()}
        self.saved, self.next_save = {}, 'a'
        self.at = self.target = None
        self.store_points()
        self.show_points()
        self.save_pub.publish(String(data='a'))
        self.set_state('points_reset')

    def store_points(self):
        if self.points_file == 'none':
            return
        try:
            Path(self.points_file).write_text(json.dumps(
                {'original': self.original, 'points': self.points, 'joints': self.saved}))
        except OSError as error:
            self.get_logger().error(f'Points will be lost at restart: {error}')

    def load_points(self):
        """Saved points last until arm.yaml gets other points or reset is used."""
        if self.points_file == 'none' or not Path(self.points_file).exists():
            return
        try:
            data = json.loads(Path(self.points_file).read_text())
            if data['original'] != self.original:
                self.get_logger().info('arm.yaml has new points, so the saved ones are not used')
                return
            points = {n: [float(v) for v in data['points'][n]] for n in ('a', 'b')}
            saved = {n: [float(v) for v in j] for n, j in data['joints'].items()}
            if any(len(p) != 3 for p in points.values()) or any(
                    len(j) != len(ARM) for j in saved.values()):
                raise ValueError('wrong number of values')
        except (OSError, ValueError, KeyError, TypeError, AttributeError) as error:
            self.get_logger().error(f'Cannot use the saved points: {error}')
            return
        self.points, self.saved = points, saved
        if saved:
            self.get_logger().info(f'using saved points: {", ".join(sorted(saved))}')

    # ----- block -----
    def on_block(self, msg):
        self.block = msg.pose

    def on_holding(self, msg):
        self.holding = msg.data
        if self.gripper == 'closed' and not msg.data:
            self.gripper_pub.publish(String(data='closed'))

    def reset_block(self):
        if not self.reset_client.service_is_ready():
            self.get_logger().warning('There is no block without physics')
            return
        self.reset_client.call_async(Trigger.Request()).add_done_callback(
            lambda future: self.get_logger().info(future.result().message))

    def sync_block(self, then=None):
        """Tells MoveIt where the block is and whether it moves with the gripper."""
        def finish():
            if then:
                then()
        if not self.ready or self.block is None:
            finish()
            return
        # While steering or moving away, the fingers may touch and push the block. MoveIt would
        # refuse every step, so it does not see the block then.
        wanted = ('held' if self.holding else
                  'hidden' if self.steering.active or self.leaving else 'shown')
        moved = self.shown is None or apart(self.block, self.shown) > 0.002
        if wanted == self.scene_block and (wanted != 'shown' or not moved):
            finish()
            return
        thing = CollisionObject(id='block', operation=CollisionObject.ADD)
        thing.header.frame_id = 'world'
        thing.primitives = [SolidPrimitive(type=SolidPrimitive.BOX,
                                           dimensions=[s - SHRINK for s in self.block_size])]
        thing.primitive_poses = [self.block]
        scene = PlanningScene(is_diff=True)
        scene.robot_state.is_diff = True
        if wanted == 'held':
            scene.robot_state.attached_collision_objects = [AttachedCollisionObject(
                link_name='gripper_link', object=thing,
                touch_links=['gripper_link', 'left_finger_link', 'right_finger_link'])]
        else:
            if self.scene_block == 'held':
                scene.robot_state.attached_collision_objects = [AttachedCollisionObject(
                    link_name='gripper_link',
                    object=CollisionObject(id='block', operation=CollisionObject.REMOVE))]
            if wanted == 'hidden':
                thing = CollisionObject(id='block', operation=CollisionObject.REMOVE)
            scene.world.collision_objects = [thing]
        self.scene_block, self.shown = wanted, self.block

        def on_answer(future):
            if not future.result().success:
                self.get_logger().error('MoveIt did not accept the block')
                self.shown = None
            finish()
        self.scene_client.call_async(
            ApplyPlanningScene.Request(scene=scene)).add_done_callback(on_answer)

    def lands_on_block(self, here, there, turn):
        """True if a steering step would set a finger down on top of the block."""
        if self.block is None or self.holding or there[2] >= here[2]:
            return False
        flat, height = lying(self.block, self.block_size)
        top = self.block.position.z + height / 2
        if there[2] - TIP >= top or here[2] - TIP < top - 0.005:
            return False
        across, slide, _ = axes(turn)
        for side in (-1, 1):
            middle = side * (self.joints[FINGER] + FINGER_SIZE[1] / 2)
            for i in range(5):
                for j in range(5):
                    u = (i / 4 - 0.5) * FINGER_SIZE[0]
                    v = middle + (j / 4 - 0.5) * FINGER_SIZE[1]
                    x = there[0] + u * across[0] + v * slide[0] - self.block.position.x
                    y = there[1] + u * across[1] + v * slide[1] - self.block.position.y
                    if all(abs(x * way[0] + y * way[1]) < size / 2 for way, size in flat):
                        return True
        return False

    # ----- task -----
    def start_task(self):
        if self.block is None:
            self.set_state('no_block')
            return
        self.task = []
        self.set_state('task_started')
        if self.holding:
            self.steering.locate(self.joints, self.plan_drop)
            return
        p = self.block.position
        flat, _ = lying(self.block, self.block_size)
        narrow = min(size for _, size in flat)
        # The fingers close along a narrow side. Take the one that needs the smallest turn.
        turns = [math.atan2(-way[0], way[1]) for way, size in flat if size < narrow + 0.001]
        turns = [(t + math.pi / 2) % math.pi - math.pi / 2 for t in turns]
        height = max(p.z, LOWEST)
        self.spots['block'] = (p.x, p.y, height, turned_down(min(turns, key=abs)))
        self.plan_task(['open', 'block', 'close'], height)

    def plan_drop(self, pose):
        """The task began with the block in the gripper."""
        if pose is None:
            self.end_task('task_failed')
            return
        _, tall = lying(self.block, self.block_size)
        self.plan_task([], max(pose.position.z - self.block.position.z + tall / 2, LOWEST))

    def plan_task(self, first, height):
        p = self.block.position
        goal = 'a' if first and math.dist((p.x, p.y), self.points['b'][:2]) < 0.04 else 'b'
        # The block is set down on the floor, also if the point was saved in the air
        self.spots['drop'] = (*self.points[goal][:2], height + 0.001, DOWN)
        self.task = first + ['drop', 'open', 'home']
        self.next_task_step()

    def next_task_step(self):
        if not self.task:
            self.end_task('task_done')
            return
        step = self.task.pop(0)
        if step in ('open', 'close'):
            self.move_gripper({'open': 'open', 'close': 'closed'}[step], self.on_task_grip)
        else:
            self.start_move(step)

    def on_task_grip(self, state):
        if self.task is None:
            return
        if state in ('open', 'holding'):
            self.next_task_step()
        else:
            self.get_logger().error(f'The gripper is {state}, so the task ends')
            self.end_task('task_failed')

    def end_task(self, state):
        self.task = None
        self.set_state(state)

    # ----- arm -----
    def place_of(self, target):
        """x, y, z and turn of the tool point."""
        return self.spots[target] if target in self.spots else (*self.points[target], DOWN)

    def start_move(self, target):
        if (target in self.points and self.block and self.gripper == 'closed'
                and not self.holding and math.dist(
                    self.points[target], (self.block.position.x, self.block.position.y,
                                          self.block.position.z)) < 0.06):
            # The closed fingers would land on the block
            self.set_state('open_gripper_first')
            return
        self.target, self.at = target, None
        self.moving, self.stopping, self.leaving = True, False, True
        self.set_state(f'moving_to_{target}')
        self.sync_block(lambda: self.steering.locate(self.joints, self.plan_stages))

    def plan_stages(self, pose):
        """Splits the move into up, across and down. Each stage: goal, planners, may be skipped."""
        if pose is None:
            self.finish('failed')
            return
        here = pose.position
        final = self.goal_for(self.target)
        self.stages = []
        if self.target == 'home':
            aside = low = False
            near = 1.0
        else:
            x, y, z, turn = self.place_of(self.target)
            near = math.dist((x, y), (here.x, here.y))
            low, aside = z < TRAVEL - 0.01, near > 0.01
        if here.z < TRAVEL - 0.01 and near > 0.01:
            self.stages.append((place_goal(here.x, here.y, TRAVEL, pose.orientation), [LIN], True))
        if low and aside:
            self.stages.append((place_goal(x, y, TRAVEL, turn), [PTP, OMPL], True))
        self.stages.append((final, [LIN, PTP, OMPL] if low else [PTP, OMPL], False))
        if here.z < TRAVEL - 0.01 and near > 0.01:
            self.next_stage()  # up, away from the block
        else:
            self.show_block_again()

    def show_block_again(self):
        self.leaving = False
        self.sync_block(self.next_stage)

    def next_stage(self):
        if self.stopping:
            self.finish('stopped')
            return
        self.stage = self.stages.pop(0)
        self.send_move(0)

    def send_move(self, attempt):
        wanted, planners, _ = self.stage
        goal = MoveGroup.Goal()
        request = goal.request
        request.group_name = 'arm'
        request.pipeline_id, request.planner_id = planners[attempt]
        request.num_planning_attempts = 1
        request.allowed_planning_time = 3.0
        request.max_velocity_scaling_factor = float(self.speed)
        request.max_acceleration_scaling_factor = float(self.speed)
        request.start_state.is_diff = True
        request.goal_constraints = [wanted]
        goal.planning_options.planning_scene_diff.is_diff = True
        goal.planning_options.planning_scene_diff.robot_state.is_diff = True
        self.move_client.send_goal_async(goal).add_done_callback(
            lambda future: self.on_accepted(future.result(), attempt))

    def on_accepted(self, handle, attempt):
        if not handle.accepted:
            self.finish('failed')
            return
        self.goal = handle
        handle.get_result_async().add_done_callback(
            lambda future: self.on_done(future.result().result.error_code.val, attempt))
        if self.stopping:  # stop came before MoveIt had answered
            handle.cancel_goal_async()

    def on_done(self, code, attempt):
        self.goal = None
        moved = (MoveItErrorCodes.CONTROL_FAILED, MoveItErrorCodes.TIMED_OUT,
                 MoveItErrorCodes.PREEMPTED)
        _, planners, optional = self.stage
        if code == MoveItErrorCodes.SUCCESS and self.stages:
            self.show_block_again()
        elif code == MoveItErrorCodes.SUCCESS:
            self.at = self.target
            self.finish(f'at_{self.target}')
        elif self.stopping:
            self.finish('stopped')
        elif code not in moved and attempt + 1 < len(planners):
            if planners[attempt + 1] == OMPL:
                self.get_logger().info('No direct path, looking for a way around')
            self.send_move(attempt + 1)
        elif code not in moved and optional:
            self.show_block_again()
        else:
            self.get_logger().error(f'Could not reach {self.target} (MoveIt code {code})')
            self.finish('failed')

    def finish(self, state):
        self.moving = self.stopping = self.leaving = False
        self.set_state(state)
        if self.task is not None:
            if state == f'at_{self.target}':
                self.next_task_step()
            else:
                self.end_task('stopped' if state == 'stopped' else 'task_failed')

    def stop(self):
        if self.steering.active:
            self.steering.end()
            self.set_state('stopped')
        if self.moving and not self.stopping:
            self.stopping = True
            if self.goal:
                self.goal.cancel_goal_async()
        elif self.task is not None and not self.moving:  # between two moves
            self.end_task('stopped')

    def goal_for(self, target):
        joints = self.home if target == 'home' else self.saved.get(target)
        if joints:
            return Constraints(joint_constraints=[
                JointConstraint(joint_name=n, position=float(p), weight=1.0,
                                tolerance_above=0.001, tolerance_below=0.001)
                for n, p in zip(ARM, joints)])
        return place_goal(*self.place_of(target))

    # ----- gripper -----
    def move_gripper(self, wanted, then=None):
        """A newer gripper command replaces the running one. then: called with how it ended."""
        self.gripper = wanted
        self.gripper_goals += 1
        number = self.gripper_goals
        travel = abs(self.finger['open'] - self.finger['closed'])
        goal = FollowJointTrajectory.Goal()
        goal.trajectory.joint_names = [FINGER]
        goal.trajectory.points = [JointTrajectoryPoint(
            positions=[float(self.finger[wanted])], velocities=[0.0],
            time_from_start=Duration(seconds=max(travel / FINGER_SPEED, 0.1)).to_msg())]
        self.gripper_pub.publish(String(data='opening' if wanted == 'open' else 'closing'))

        def report(state):
            if number == self.gripper_goals:
                if state == 'closed' and self.holding:
                    state = 'holding'
                self.gripper_pub.publish(String(data=state))
                if then:
                    then(state)

        def on_accepted(future):
            handle = future.result()
            if not handle.accepted:
                report('failed')
                return
            handle.get_result_async().add_done_callback(
                lambda f: report('failed' if f.result().result.error_code else wanted))
        self.gripper_client.send_goal_async(goal).add_done_callback(on_accepted)

    # ----- output -----
    def set_state(self, state):
        self.get_logger().info(state)
        self.state_pub.publish(String(data=state))

    def show_points(self):
        markers = MarkerArray()
        for i, (name, (x, y, z)) in enumerate(self.points.items()):
            for kind, size, dz in ((Marker.SPHERE, 0.025, 0.0),
                                   (Marker.TEXT_VIEW_FACING, 0.05, -0.05)):
                m = Marker(ns=name, id=kind, type=kind, action=Marker.ADD, text=name.upper())
                m.header.frame_id = 'world'
                m.pose.position.x, m.pose.position.y = float(x), float(y)
                m.pose.position.z = float(z) + dz
                m.pose.orientation.w = 1.0
                m.scale.x = m.scale.y = m.scale.z = size
                m.color.r, m.color.g, m.color.b = ((0.2, 0.9, 0.4), (0.3, 0.6, 1.0))[i]
                m.color.a = 0.9
                markers.markers.append(m)
        self.marker_pub.publish(markers)


def place_goal(x, y, z, turn):
    """Goal for MoveIt: tool point at x, y, z with this orientation."""
    place = PositionConstraint(link_name='tcp', weight=1.0)
    place.header.frame_id = 'world'
    pose = Pose()
    pose.position.x, pose.position.y, pose.position.z = float(x), float(y), float(z)
    place.constraint_region.primitives = [
        SolidPrimitive(type=SolidPrimitive.SPHERE, dimensions=[0.001])]
    place.constraint_region.primitive_poses = [pose]
    face = OrientationConstraint(link_name='tcp', weight=1.0, orientation=turn)
    face.header.frame_id = 'world'
    face.absolute_x_axis_tolerance = 0.01
    face.absolute_y_axis_tolerance = 0.01
    face.absolute_z_axis_tolerance = 0.01
    return Constraints(position_constraints=[place], orientation_constraints=[face])


def axes(q):
    """The x, y and z direction of something with this orientation."""
    return ((1 - 2 * (q.y**2 + q.z**2), 2 * (q.x * q.y + q.z * q.w), 2 * (q.x * q.z - q.y * q.w)),
            (2 * (q.x * q.y - q.z * q.w), 1 - 2 * (q.x**2 + q.z**2), 2 * (q.y * q.z + q.x * q.w)),
            (2 * (q.x * q.z + q.y * q.w), 2 * (q.y * q.z - q.x * q.w), 1 - 2 * (q.x**2 + q.y**2)))


def lying(pose, sizes):
    """How a box lies: its two flat directions with their sizes, and its height."""
    sides = sorted(zip(axes(pose.orientation), sizes), key=lambda side: abs(side[0][2]))
    return sides[:2], sides[2][1]


def turned_down(angle):
    """Pointing straight down, turned around the vertical."""
    return Quaternion(x=-math.sin(angle / 2), y=math.cos(angle / 2), z=0.0, w=0.0)


def joint_limits(urdf):
    limits = {joint.get('name'): joint.find('limit')
              for joint in ElementTree.fromstring(urdf).iter('joint')}
    return [(float(limits[n].get('lower')), float(limits[n].get('upper'))) for n in ARM]


def apart(a, b):
    """Rough difference of two poses: metres, with a turn of 1 radian counted as 5 cm."""
    p, q, s, t = a.position, b.position, a.orientation, b.orientation
    same = abs(s.x * t.x + s.y * t.y + s.z * t.z + s.w * t.w)
    return math.dist((p.x, p.y, p.z), (q.x, q.y, q.z)) + 0.1 * math.acos(min(same, 1.0))


def main():
    rclpy.init()
    try:
        rclpy.spin(ArmCommander())
    except (KeyboardInterrupt, ExternalShutdownException):
        pass
