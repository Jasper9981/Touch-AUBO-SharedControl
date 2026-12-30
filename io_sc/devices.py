"""Offline kinematic model for virtual Touch and AUBO i5. Distances in m, q in rad.

The input to step_touch is a desired *single period* displacement in the task
plane. We encode it by tip deflection and decode the FK result. No device
connections, persistent cursor, clutch, or hidden actuator model are used.
"""
import xml.etree.ElementTree as ET
from pathlib import Path

import numpy as np

ASSETS = Path(__file__).resolve().parent / "assets"
DT = 0.1
MAX_STEP = 0.012
TOUCH_NEUTRAL = np.array([0., .18, .125])
DEAD_ZONE = .001
ACTIVE_SPAN = .020
TASK_OFFSET = np.array([-.25, .30, .15])
# In world coordinates the flange points down. Its X and Y axes align with Y and X.
FLANGE_ROTATION = np.array([[0., 1., 0.], [1., 0., 0.], [0., 0., -1.]])


def _rot(axis, angle):
    """Right handed rotation about a positive Cartesian axis (scalar or batch)."""
    theta = np.asarray(angle)
    r = np.zeros(theta.shape + (3, 3))
    i, j = (axis+1) % 3, (axis+2) % 3
    r[..., axis, axis] = 1
    r[..., i, i] = r[..., j, j] = np.cos(theta)
    r[..., j, i] = np.sin(theta)
    r[..., i, j] = -r[..., j, i]
    return r


class _Chain:
    """Load the revolute chain directly from the two supplied URDFs."""
    def __init__(self, filename, base):
        self.base = base
        xyz, rot, axes, limits, self.names = [], [], [], [], []
        last = base
        for joint in ET.parse(ASSETS / filename).findall('joint'):
            if joint.get('type') not in ('revolute', 'continuous'):
                continue
            if joint.find('parent').get('link') != last:
                raise ValueError("Expected URDF serial chain")
            last = joint.find('child').get('link')
            self.names.append(last)
            origin = joint.find('origin')
            xyz.append(np.fromstring(origin.get('xyz'), sep=' '))
            a, b, c = np.fromstring(origin.get('rpy', '0 0 0'), sep=' ')
            rot.append(_rot(2, c) @ _rot(1, b) @ _rot(0, a))
            v = np.fromstring(joint.find('axis').get('xyz'), sep=' ')
            if not np.array_equal(np.eye(3)[v.argmax()], v):
                raise ValueError("Expected positive Cartesian joint axis")
            axes.append(int(v.argmax()))
            limit = joint.find('limit')
            if joint.get('type') == 'continuous':
                # Touch FBX carries pivots but no calibrated stops.
                limits.append([-np.inf, np.inf])
            else:
                limits.append([float(limit.get('lower')), float(limit.get('upper'))])
        self.xyz, self.rot = np.array(xyz), np.array(rot)
        self.axes, self.limits = axes, np.array(limits)

    def check(self, q):
        if not np.isfinite(q).all() or np.any((q < self.limits[:, 0]) | (q > self.limits[:, 1])):
            raise ValueError(self.base + ': joint angle out of bounds or non-finite')

    def fk(self, q):
        """(..., 6) → (..., 7, 4, 4). Base identity comes first."""
        q = np.asarray(q, dtype=float)
        if q.shape[-1:] != (6,):
            raise ValueError("Expected six joint angles")
        out = np.zeros(q.shape[:-1] + (7, 4, 4))
        out[..., 0, :, :] = np.eye(4)
        out[..., 3, 3] = 1.
        for i, axis in enumerate(self.axes):
            prev = out[..., i, :3, :]
            out[..., i+1, :3, 3] = prev[..., :3] @ self.xyz[i] + prev[..., 3]
            out[..., i+1, :3, :3] = prev[..., :3] @ self.rot[i] @ _rot(axis, q[..., i])
        return out


AUBO = _Chain('aubo_i5.urdf', 'base_link')
TOUCH_MODEL = 'touch.urdf'
TOUCH = _Chain(TOUCH_MODEL, 'base')
aubo_frames = AUBO.fk
touch_frames = TOUCH.fk


def aubo_links(q):
    return aubo_frames(q)[..., :3, 3]


def touch_links(q):
    return touch_frames(q)[..., :3, 3]


def _pairs(x):
    x = np.asarray(x, dtype=float)
    if x.ndim not in (1, 2) or x.shape[-1] != 2 or not np.isfinite(x).all():
        raise ValueError("Expected finite pair or batch of pairs")
    return x


def world(xy):
    xy = _pairs(xy)
    out = np.broadcast_to(TASK_OFFSET, xy.shape[:-1]+(3,)).copy()
    out[..., :2] += xy
    return out


def aubo_path(xy):
    """Fixed-branch down-facing flange IK and URDF FK, one position or a batch."""
    pos = world(xy)
    x, y, z = np.moveaxis(pos, -1, 0)
    # Solve in the vertical arm plane. The shoulder has a lateral offset;
    # the last two wrist links contribute radial and vertical offsets.
    oz, d, a, b, w, u = AUBO.xyz[(0, 1, 2, 3, 4, 5), (2, 1, 0, 0, 1, 1)]
    r2 = x*x + y*y - d*d
    r = np.sqrt(np.maximum(0, r2))
    radial = r-w
    height = z-u-oz
    elbow_cos = (radial**2 + height**2-a*a-b*b)/(2*a*b)
    if np.any((r2 <= 0) | (np.abs(elbow_cos) >= 1)):
        raise ValueError('AUBO target outside nonsingular working region')
    yaw = np.arctan2(y, x) - np.arctan2(d, r)
    elbow = -np.arccos(elbow_cos)
    shoulder = np.arctan2(radial, height) + np.arctan2(b*np.sin(elbow), a+b*elbow_cos)
    q = np.stack([yaw-np.pi, shoulder, elbow, np.pi/2-shoulder+elbow,
                  np.full_like(yaw, -np.pi/2), yaw], axis=-1)

    # Original URDF rpy angles are rounded. Correct the analytic seed with a
    # spatial Jacobian step in the exact URDF and verify the actual FK below.
    frames = aubo_frames(q)[..., 1:, :3, :]
    axes = frames[..., 2]
    current = frames[..., -1, :, 3]
    jac = np.concatenate([np.cross(axes, current[..., None, :] - frames[..., 3]), axes], axis=-1)
    rot_error = FLANGE_ROTATION @ frames[..., -1, :, :3].swapaxes(-2, -1)
    skew = (rot_error - rot_error.swapaxes(-2, -1)) * .5
    err = np.concatenate([pos-current, skew[..., (2, 0, 1), (1, 2, 0)]], axis=-1)
    q += np.linalg.solve(jac.swapaxes(-2, -1), err[..., None])[..., 0]
    AUBO.check(q)
    flange = aubo_frames(q)[..., -1, :3, :]
    if np.any(np.abs(flange[..., 3]-pos) > 1.e-8) or np.any(
            np.abs(flange[..., :3]-FLANGE_ROTATION) > 1.e-8):
        raise ValueError('AUBO joint solution failed FK verification')
    return q, flange[..., :2, 3] - TASK_OFFSET[:2]


def _touch_ik(position):
    """Place the FBX Joint4 pivot using Joint0..2, holding the wrist fixed.

    The mesh pivots have small off-axis translations.  In the yaw frame
    shoulder and elbow turn about X, so the entire X offset is invariant.
    These angles are model coordinates, not OpenHaptics encoder readings.
    """
    p = np.asarray(position, dtype=float)
    if p.shape[-1:] != (3,) or not np.isfinite(p).all():
        raise ValueError('Expected finite Touch position(s) in metres')
    x, y, z = np.moveaxis(p - TOUCH.xyz[0], -1, 0)
    lateral = TOUCH.xyz[1:5, 0].sum()
    r2 = x*x + y*y - lateral*lateral
    if np.any(r2 <= 0):
        raise ValueError('Touch target at or inside the yaw singularity')
    radial = np.sqrt(r2)
    yaw = np.arctan2(y, x) - np.arctan2(radial, lateral)
    reach = radial - TOUCH.xyz[1, 1]
    height = z - TOUCH.xyz[1, 2]
    upper = TOUCH.xyz[2, 1:]
    lower = TOUCH.xyz[3:5, 1:].sum(axis=0)
    a, b = np.linalg.norm(upper), np.linalg.norm(lower)
    alpha, beta = np.arctan2(upper[1], upper[0]), np.arctan2(lower[1], lower[0])
    c = (reach**2 + height**2 - a*a - b*b)/(2*a*b)
    if np.any(np.abs(c) >= 1):
        raise ValueError('Touch target outside nonsingular geometric reach')
    bend = -np.arccos(c)
    shoulder = (np.arctan2(height, reach)
                - np.arctan2(b*np.sin(bend), a+b*np.cos(bend)) - alpha)
    elbow = bend + alpha - beta
    zero = np.zeros_like(x)
    # The pen tilt is for display only; it leaves the Joint4 input point fixed.
    q = np.stack([yaw, shoulder, elbow, zero, zero - np.pi/4, zero], axis=-1)
    TOUCH.check(q)
    return q


def touch_displacement(q):
    """Velocity control from measured FK tip XY, radial dead zone and saturation."""
    return _tip_step(touch_links(q)[..., 5, :2])


def _tip_step(xy):
    delta = xy - TOUCH_NEUTRAL[:2]
    offset = np.linalg.norm(delta, axis=-1, keepdims=True)
    span = np.clip(offset - DEAD_ZONE, 0., ACTIVE_SPAN)
    return (MAX_STEP / ACTIVE_SPAN) * span * delta / np.maximum(offset, 1.e-12)


def archived_touch_displacement(trial):
    """Decode only archived angles in their original, explicitly bounded format."""
    source = trial.get('touch_model', 'omni.urdf')  # pre-migration files had no tag
    if source == TOUCH_MODEL:
        return touch_displacement(trial['touch_q'])
    if source == 'omni.urdf':
        legacy = _Chain('omni.urdf', 'base')
        return _tip_step(legacy.fk(trial['touch_q'])[..., 5, :2, 3])
    raise ValueError(f'Unrecognized archived master model: {source}')


def touch_path(dxy):
    """Generate prescribed human input with the simulated stylus, then read it."""
    dxy = _pairs(dxy)
    distance = np.linalg.norm(dxy, axis=-1, keepdims=True)
    if np.any(distance > MAX_STEP + 1.e-8):
        raise ValueError("Touch requested displacement exceeds 12 mm/step")
    position = np.broadcast_to(TOUCH_NEUTRAL, dxy.shape[:-1]+(3,)).copy()
    position[..., :2] += dxy * (ACTIVE_SPAN / MAX_STEP +
                               DEAD_ZONE / np.maximum(distance, 1.e-12))
    q = _touch_ik(position)
    reconstructed = touch_displacement(q)
    if np.any(np.abs(reconstructed-dxy) > 1.e-8):
        raise ValueError("Touch IK failed FK verification")
    return q, reconstructed, np.zeros(dxy.shape[:-1], dtype=bool)


class DevicePair:
    """One-step API for the same memoryless motion map as the batch functions."""
    def __init__(self, p=None):
        if p is not None:
            self.step_aubo(p)

    def step_touch(self, dxy):
        q, displacement, _ = touch_path(dxy)
        return q, displacement, False

    def step_aubo(self, xy):
        return aubo_path(xy)
