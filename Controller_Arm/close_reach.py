"""Lower the fingertip midpoint near the base while keeping it over the same spot."""
from math import hypot, radians
from xml.etree import ElementTree

import numpy as np
import PyKDL as kdl
from scipy.optimize import lsq_linear


TIP = (.000131643, -.195898435, 0.)  # Link7 to fingertip midpoint in metres
TABLE_Z = -.026  # mounting plate underside in base_link, m
DROP = .055
RADIUS_FULL, RADIUS_OFF = .205, .270
HEIGHT_FULL, HEIGHT_OFF = .040, .095
JOINT_TRAVEL = radians(25.)
TASK_WEIGHTS = np.array([1., 1., 1., .10, .10, .10])  # 0.10 m/rad of orientation error
DAMPING = .025


def fade(value, full, zero):
    u = min(1., max(0., (zero - value) / (zero - full)))
    return u * u * (3. - 2. * u)


class CloseReach:
    def __init__(self, urdf, lower, upper):
        model = ElementTree.parse(urdf)
        chain = kdl.Chain()
        for i in range(1, 8):
            name = f'J{i}'
            element = model.find(f"joint[@name='{name}']")
            origin = element.find('origin')
            position = kdl.Vector(*map(float, origin.get('xyz').split()))
            rotation = kdl.Rotation.RPY(*map(float, origin.get('rpy').split()))
            axis = kdl.Vector(*map(float, element.find('axis').get('xyz').split()))
            joint = kdl.Joint(name, position, rotation * axis, kdl.Joint.RotAxis)
            chain.addSegment(kdl.Segment(name, joint, kdl.Frame(rotation, position)))
        chain.addSegment(kdl.Segment('fingertips', kdl.Joint(kdl.Joint.Fixed), kdl.Frame(kdl.Vector(*TIP))))
        self.chain = chain
        self.fk = kdl.ChainFkSolverPos_recursive(chain)
        self.jacobian = kdl.ChainJntToJacSolver(chain)
        self.lower, self.upper = np.asarray(lower), np.asarray(upper)

    def correct(self, nominal):
        joints = kdl.JntArray(7)
        for i, angle in enumerate(nominal):
            joints[i] = angle
        pose = kdl.Frame()
        self.fk.JntToCart(joints, pose)
        # Use the unmodified fingertip position, so the correction never feeds itself.
        radius = hypot(pose.p[0], pose.p[1])
        drop = (DROP * fade(radius, RADIUS_FULL, RADIUS_OFF)
                * fade(pose.p[2] - TABLE_Z, HEIGHT_FULL, HEIGHT_OFF))
        if drop == 0.:
            return nominal

        target = kdl.Frame(pose.M, pose.p - kdl.Vector(0., 0., drop))
        start = np.asarray(nominal)
        q = start.copy()
        lower = np.maximum(self.lower, start - JOINT_TRAVEL)
        upper = np.minimum(self.upper, start + JOINT_TRAVEL)
        jac = kdl.Jacobian(7)
        # Match XYZ and tool orientation; regularization favors the original joint posture.
        regularization = DAMPING * np.eye(7)
        for _ in range(3):
            self.jacobian.JntToJac(joints, jac)
            twist = kdl.diff(pose, target)
            error = np.array([twist[i] for i in range(6)])
            matrix = np.array([[jac[i, j] for j in range(7)] for i in range(6)])
            system = np.vstack((TASK_WEIGHTS[:, None] * matrix, regularization))
            desired = np.concatenate((TASK_WEIGHTS * error, DAMPING * (start - q)))
            step = lsq_linear(system, desired, bounds=(lower - q, upper - q), method='bvls').x
            q = np.clip(q + step, lower, upper)
            for i, angle in enumerate(q):
                joints[i] = angle
            self.fk.JntToCart(joints, pose)
        return tuple(q)
