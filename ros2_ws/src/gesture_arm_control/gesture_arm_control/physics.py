"""The arm, a floor and a block in the MuJoCo physics engine. No ROS here.

The arm comes from the same robot model that RViz and MoveIt use. Motors are springs that pull
each joint to its goal with limited force, so the fingers stop at the block and squeeze it.
"""
import math

import mujoco
import numpy as np

STEP = 0.001  # seconds
# Contacts this stiff keep a held block from drifting outwards while the arm swings
CONTACT = [0.002, 1.0]
# How stiff each motor holds its goal: N m per radian, or N per metre for the finger
STIFFNESS = {'base_joint': 2000, 'shoulder_joint': 3000, 'elbow_joint': 2000,
             'wrist_roll_joint': 500, 'wrist_pitch_joint': 500, 'hand_roll_joint': 200,
             'left_finger_joint': 1500}
GRIP_FORCE = 20.0      # N, shared by both fingers
TOUCH_FORCE = 0.5      # N on each finger that counts as holding
ROBOT, THINGS = 1, 2   # collision groups: the robot touches things, but not itself (MoveIt's job)


class Physics:
    def __init__(self, urdf, start, block_place, block_size, block_mass):
        """start: joint name to position. block_place: x, y of the block on the floor."""
        spec = mujoco.MjSpec.from_string(urdf)
        spec.option.timestep = STEP
        spec.option.integrator = mujoco.mjtIntegrator.mjINT_IMPLICITFAST
        spec.option.cone = mujoco.mjtCone.mjCONE_ELLIPTIC
        spec.option.impratio = 10          # these two keep a held block from sliding down
        spec.option.noslip_iterations = 5
        for body in spec.bodies:
            body.gravcomp = 1  # as in real arms, the motors carry the arm's own weight
        for geom in spec.geoms:
            geom.contype, geom.conaffinity = ROBOT, THINGS
            geom.condim, geom.friction, geom.solref = 4, [1.0, 0.01, 0.0001], CONTACT
        for joint in spec.joints:
            joint.armature = 0.1 if 'finger' in joint.name else 0.05
        things = dict(contype=THINGS, conaffinity=ROBOT | THINGS, condim=4,
                      friction=[1.0, 0.01, 0.0001], solref=CONTACT)
        spec.worldbody.add_geom(name='floor', type=mujoco.mjtGeom.mjGEOM_PLANE,
                                size=[2, 2, 0.1], **things)
        self.block_start = [*block_place, block_size[2] / 2]
        block = spec.worldbody.add_body(name='block', pos=self.block_start)
        block.add_freejoint(name='block')
        block.add_geom(name='block', type=mujoco.mjtGeom.mjGEOM_BOX,
                       size=[s / 2 for s in block_size], mass=block_mass, **things)
        # The right finger follows the left one, as if geared together
        if not list(spec.equalities):
            spec.add_equality(type=mujoco.mjtEq.mjEQ_JOINT, objtype=mujoco.mjtObj.mjOBJ_JOINT,
                              name1='right_finger_joint', name2='left_finger_joint',
                              data=[0, 1, 0, 0, 0, 0, 0, 0, 0, 0, 0], solref=[0.002, 1])
        for name in STIFFNESS:
            spec.add_actuator(name=name, target=name, trntype=mujoco.mjtTrn.mjTRN_JOINT,
                              gaintype=mujoco.mjtGain.mjGAIN_FIXED,
                              biastype=mujoco.mjtBias.mjBIAS_AFFINE)
        self.model = model = spec.compile()
        self.data = data = mujoco.MjData(model)

        self.joints = [model.joint(i).name for i in range(model.njnt)
                       if model.joint(i).name != 'block']
        self.where = {n: model.joint(n).qposadr[0] for n in self.joints}
        for name in self.joints:
            data.qpos[self.where[name]] = start.get(name, start['left_finger_joint'])
        mujoco.mj_forward(model, data)
        masses = np.zeros((model.nv, model.nv))
        mujoco.mj_fullM(model, data, masses)
        self.lead = {}  # seconds a motor lags behind a moving goal, made up for in step()
        for name, stiffness in STIFFNESS.items():
            motor, joint = model.actuator(name), model.joint(name)
            damping = 2 * math.sqrt(stiffness * masses[joint.dofadr[0], joint.dofadr[0]])
            motor.gainprm[0] = stiffness
            motor.biasprm[:3] = 0, -stiffness, -damping
            limit = GRIP_FORCE if 'finger' in name else joint_effort(urdf, name)
            motor.forcelimited, motor.forcerange[:] = 1, (-limit, limit)
            self.lead[name] = damping / stiffness
        self.fingers = [model.body(f'{s}_finger_link').id for s in ('left', 'right')]
        self.block_id = model.body('block').id

    def step(self, goals, speeds):
        for name, goal in goals.items():
            self.data.ctrl[self.model.actuator(name).id] = goal + self.lead[name] * speeds[name]
        mujoco.mj_step(self.model, self.data)

    def positions(self):
        return {n: float(self.data.qpos[a]) for n, a in self.where.items()}

    def block(self):
        """Place (x, y, z) and turn (w, x, y, z) of the block."""
        body = self.data.body('block')
        return body.xpos.copy(), body.xquat.copy()

    def holding(self):
        """True while both fingers press on the block."""
        push = [0.0, 0.0]
        force = np.zeros(6)
        for i in range(self.data.ncon):
            contact = self.data.contact[i]
            bodies = {self.model.geom_bodyid[contact.geom1], self.model.geom_bodyid[contact.geom2]}
            if self.block_id in bodies:
                for k, finger in enumerate(self.fingers):
                    if finger in bodies:
                        mujoco.mj_contactForce(self.model, self.data, i, force)
                        push[k] += force[0]
        return bool(min(push) > TOUCH_FORCE)

    def reset_block(self):
        """Puts the block back where it started. False if the gripper is in the way."""
        gripper = self.data.xpos[self.fingers].mean(axis=0)
        if math.dist(gripper, self.block_start) < 0.17:
            return False
        joint = self.data.joint('block')
        joint.qpos[:] = [*self.block_start, 1, 0, 0, 0]
        joint.qvel[:] = 0
        mujoco.mj_forward(self.model, self.data)
        return True


def joint_effort(urdf, name):
    import xml.etree.ElementTree as xml
    return float(xml.fromstring(urdf).find(f"joint[@name='{name}']/limit").get('effort'))
