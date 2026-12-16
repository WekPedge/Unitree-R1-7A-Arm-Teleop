"""Keep the lower fingertip on a calibrated horizontal plane during table work."""
from math import radians
from xml.etree import ElementTree

import numpy as np
import PyKDL as kdl
from scipy.optimize import lsq_linear
from scipy.spatial import ConvexHull
from scipy.spatial.transform import Rotation


TIP = (.000131643, -.195898435, 0.)  # Link7 to fingertip midpoint in metres
TABLE_Z = -.026  # mounting plate underside in base_link, m
CONTACT_Z = TABLE_Z - .036  # lowest finger, 10 mm higher than the old touch references
OVERTRAVEL_M = .010  # allow for proxy geometry error before projecting an unreachable hand pose
JOINT_TRAVEL = radians(25.)
TASK_WEIGHTS = np.array([1., 1., 4., .10, .10, .10])
DAMPING = .025


def smoothstep(value, low, high):
    u = min(1., max(0., (value - low) / (high - low)))
    return u * u * (3. - 2. * u)


def finger_geometry(model, mesh_dir):
    """Express the two visual hulls and slide vectors relative to TIP in Link7."""
    for i in (1, 2):
        name = f'Link_finger_{i}'
        joint = model.find(f"joint[@name='Joint_finger_{i}']")
        origin = joint.find('origin')
        rotation = Rotation.from_euler('xyz', np.fromstring(origin.get('rpy'), sep=' '))
        shift = np.fromstring(origin.get('xyz'), sep=' ') - TIP
        axis = np.fromstring(joint.find('axis').get('xyz'), sep=' ')
        travel = float(joint.find('limit').get('upper'))
        # The supplied binary STL files use the finger link frame, in metres.
        vertices = np.fromfile(mesh_dir / f'{name}.STL', offset=84, dtype=[
            ('normal', '<f4', 3), ('xyz', '<f4', (3, 3)), ('attr', '<u2')
        ])['xyz'].reshape(-1, 3)
        hull = vertices[ConvexHull(vertices).vertices]
        yield rotation.apply(hull) + shift, rotation.apply(axis) * travel


class CloseReach:
    def __init__(self, urdf, lower, upper):
        model = ElementTree.parse(urdf)
        self.fingers = tuple(finger_geometry(model, urdf.parents[1] / 'meshes'))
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

    def forward(self, q):
        joints = kdl.JntArray(7)
        for i, angle in enumerate(q):
            joints[i] = angle
        pose = kdl.Frame()
        self.fk.JntToCart(joints, pose)
        return joints, pose

    def lowest_offset(self, rotation, open_fraction):
        vertical = np.array([rotation[2, i] for i in range(3)])
        points = [vertices[np.argmin(vertices @ vertical)] + slide * open_fraction
                  for vertices, slide in self.fingers]
        lowest = min(points, key=lambda point: point @ vertical)
        return rotation * kdl.Vector(*lowest)

    def project_hand(self, nominal, joints, hand, contact_height):
        # Large overtravel can make the requested XY, wrist orientation and Z
        # incompatible. Project the virtual hand first. Using all axes avoids
        # flipping shoulders near a pose where J2 has no vertical leverage.
        q = nominal.copy()
        jac = kdl.Jacobian(7)
        for _ in range(4):
            excess = contact_height - hand.p[2] - OVERTRAVEL_M
            if excess <= 0.:
                break
            self.jacobian.JntToJac(joints, jac)
            xyz = np.array([[jac[i, j] for j in range(7)] for i in range(3)])
            xyz[:2] *= .6  # penalize horizontal motion while recovering height
            bounds = (np.maximum(self.lower - q, -.20), np.minimum(self.upper - q, .20))
            delta = lsq_linear(np.vstack((xyz, .10 * np.eye(7))), np.r_[0., 0., excess, np.zeros(7)],
                               bounds=bounds, method='bvls').x
            q = np.clip(q + delta, self.lower, self.upper)
            for i, angle in enumerate(delta):
                joints[i] += angle
            self.fk.JntToCart(joints, hand)
        return q

    def correct(self, nominal, linear, contact_height, open_fraction):
        # Only the untrimmed encoder geometry measures hand lift. The J2 curve
        # changes with extension, so use the trimmed pose for XY and rotation only.
        hand_joints, hand = self.forward(linear)
        lift = max(0., hand.p[2] - contact_height)
        # Keep folded pickup and high, free-space motions on their original path.
        weight = smoothstep(linear[1], radians(8), radians(35)) * (1. - smoothstep(lift, .110, .210))
        if weight == 0.:
            return nominal

        start = np.array(nominal, dtype=float)
        if hand.p[2] < contact_height - OVERTRAVEL_M:
            projected = self.project_hand(start, hand_joints, hand, contact_height)
            start += weight * (projected - start)
        joints, pose = self.forward(start)
        offset = self.lowest_offset(pose.M, open_fraction)
        z = pose.p[2] + offset[2]
        target_z = z + weight * (CONTACT_Z + lift - z)
        target = kdl.Frame(pose)
        q = start.copy()
        lower = np.maximum(self.lower, start - JOINT_TRAVEL)
        upper = np.minimum(self.upper, start + JOINT_TRAVEL)
        jac = kdl.Jacobian(7)
        regularization = DAMPING * np.eye(7)
        for _ in range(3):
            self.jacobian.JntToJac(joints, jac)
            twist = kdl.diff(pose, target)
            error = np.array([twist[i] for i in range(6)])
            error[2] = target_z - (pose.p[2] + offset[2])
            matrix = np.array([[jac[i, j] for j in range(7)] for i in range(6)])
            # The Z row controls the lower finger. XY still tracks the midpoint.
            matrix[2] += offset[1] * matrix[3] - offset[0] * matrix[4]
            system = np.vstack((TASK_WEIGHTS[:, None] * matrix, regularization))
            desired = np.concatenate((TASK_WEIGHTS * error, DAMPING * (start - q)))
            step = lsq_linear(system, desired, bounds=(lower - q, upper - q), method='bvls').x
            q = np.clip(q + step, lower, upper)
            for i, angle in enumerate(q):
                joints[i] = angle
            self.fk.JntToCart(joints, pose)
            offset = self.lowest_offset(pose.M, open_fraction)
        return tuple(q)
