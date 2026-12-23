"""Pose solvers: ``Solver.solve(skeleton, pose, targets) -> pose``.

Works on the rig-independent `retarget.Skeleton` / `retarget.Pose` in armature
space, so it never touches bpy. `FullBodyIK` is the classical phase 1 solver;
a learned solver (phase 2) implements the same interface.
"""
import math
from dataclasses import dataclass, field
from typing import Dict, Optional, Set

import numpy as np
from mathutils import Matrix, Quaternion, Vector

from ..rig import canonical as C
from ..rig import limits
from ..rig.retarget import Pose, Skeleton, fk


@dataclass
class Targets:
    positions: Dict[str, Vector] = field(default_factory=dict)     # canonical -> head position
    rotations: Dict[str, Matrix] = field(default_factory=dict)     # canonical -> world frame (3x3)
    pins: Set[str] = field(default_factory=set)   # hold world position and rotation; none -> hips
    offsets: Dict[str, Vector] = field(default_factory=dict)  # target point in the bone's frame (default: head)
    use_limits: bool = True


class Solver:
    def solve(self, skel: Skeleton, pose: Pose, targets: Targets) -> Pose:
        raise NotImplementedError


# per-group stiffness: how readily a joint takes part in reaching a target
_WEIGHT = {"core": 0.5, "spine": 0.3, "head": 0.3, "arm": 1.0, "leg": 1.0}
_DRIVEN = set(C.CORE_NAMES)
# hinges and the direction they bend (sign of the canonical x bend); a straight
# hinge is a singularity where the gradient cannot start the bend
_HINGE = {"lower_arm": 1.0, "lower_leg": -1.0}
_PREBEND = math.radians(3)


def _exp(w) -> Matrix:
    a = float(np.linalg.norm(w))
    if a < 1e-12:
        return Matrix.Identity(3)
    return Quaternion(Vector(w / a), a).to_matrix()


def _log(m: Matrix) -> np.ndarray:
    # from the skew part, not to_axis_angle(): mathutils is float32 and acos(w)
    # rounds rotations under ~1e-3 rad to zero, which made pins drift
    v = 0.5 * np.array((m[2][1] - m[1][2], m[0][2] - m[2][0], m[1][0] - m[0][1]))
    s = float(np.linalg.norm(v))
    if s < 1e-12:
        return v
    return v / s * math.atan2(s, 0.5 * (m[0][0] + m[1][1] + m[2][2] - 1.0))


class FullBodyIK(Solver):
    """Damped least squares over every driven joint (3 DOF each) plus the hips position.

    Tasks: position/rotation targets, and pins that hold the world position and
    rotation they had in the input pose (weighted higher). With no pins the hips
    are pinned. Joints without a task in their subtree do not move. Straight
    elbows/knees on an active chain start 3 degrees bent the natural way. With
    `use_limits`, every joint is clamped to `limits` after each iteration
    (ranges widened to include the input value, so nothing snaps).
    """

    def __init__(self, iterations: int = 60, damping: float = 0.05, pin_weight: float = 10.0,
                 tolerance: float = 1e-6):
        self.iterations = iterations
        self.damping = damping
        self.pin_weight = pin_weight
        self.tolerance = tolerance

    def solve(self, skel: Skeleton, pose: Pose, targets: Targets) -> Pose:
        pose = pose.copy()
        frames, heads = fk(skel, pose)
        root = skel.order[0]
        pins = set(targets.pins) or {root}
        pins -= set(targets.positions) | set(targets.rotations)
        pos_t = dict(targets.positions)
        rot_t = dict(targets.rotations)
        for p in pins:
            if p in heads:
                pos_t[p] = heads[p].copy()
                rot_t[p] = frames[p].copy()
        pos_t = {k: v for k, v in pos_t.items() if k in heads}
        rot_t = {k: v for k, v in rot_t.items() if k in heads}
        offs = {k: v for k, v in targets.offsets.items() if k in pos_t and k not in pins}

        def point(k):
            return heads[k] + frames[k] @ offs[k] if k in offs else heads[k]
        if not (set(targets.positions) | set(targets.rotations)) & set(heads):
            return pose
        weight = {k: (self.pin_weight if k in pins else 1.0) for k in set(pos_t) | set(rot_t)}

        # DOFs: root translation, then 3 world-axis rotations per driven joint
        joints = [n for n in skel.order if n in _DRIVEN]
        ancestors = {}
        for n in skel.order:
            p = skel.parent[n]
            ancestors[n] = ({n} | ancestors[p]) if p is not None else {n}
        dof_w = np.repeat([1.0] + [_WEIGHT[C.BY_NAME[j].group] for j in joints], 3)
        tasks = set(pos_t) | set(rot_t)
        for j in joints:
            sign = _HINGE.get(C.BY_NAME[j].part)
            if sign is None or not any(j in ancestors[k] and j != k for k in tasks):
                continue
            t, bx, bz = limits.decompose(pose.rotations[j])
            if abs(bx) < _PREBEND:
                pose.rotations[j] = Quaternion(limits.compose(t, sign * _PREBEND, bz))
                frames, heads = fk(skel, pose)
        keep = {}
        if targets.use_limits:
            keep = {j: limits.decompose(pose.rotations[j]) for j in joints}
        lims = {j: limits.limit(j) for j in joints} if targets.use_limits else {}

        eye = np.eye(3)
        for _ in range(self.iterations):
            rows, errs = [], []
            for k, t in pos_t.items():
                pk = point(k)
                e = np.array(t - pk)
                J = np.zeros((3, 3 + 3 * len(joints)))
                J[:, :3] = eye
                for i, j in enumerate(joints):
                    if j in ancestors[k] and (j != k or k in offs):
                        r = np.array(pk - heads[j])
                        # d(head_k)/d(omega_j) = omega x r  ->  -[r]x
                        J[:, 3 + 3 * i: 6 + 3 * i] = np.array(
                            [[0, r[2], -r[1]], [-r[2], 0, r[0]], [r[1], -r[0], 0]])
                rows.append(J * weight[k])
                errs.append(e * weight[k])
            for k, t in rot_t.items():
                e = _log(t @ frames[k].transposed())
                J = np.zeros((3, 3 + 3 * len(joints)))
                for i, j in enumerate(joints):
                    if j in ancestors[k]:
                        J[:, 3 + 3 * i: 6 + 3 * i] = eye
                rows.append(J * weight[k])
                errs.append(e * weight[k])
            J = np.vstack(rows)
            e = np.concatenate(errs)
            if float(np.max(np.abs(e))) < self.tolerance:
                break
            JW = J * dof_w
            step = JW.T @ np.linalg.solve(JW @ J.T + self.damping ** 2 * np.eye(len(e)), e)

            pose.root += Vector(step[:3])
            for i, j in enumerate(joints):
                w = step[3 + 3 * i: 6 + 3 * i]
                if not w.any():
                    continue
                p = skel.parent[j]
                base = skel.link[j] if p is None else frames[p] @ skel.link[j]
                q = (base.transposed() @ _exp(w) @ base @ pose.rotations[j].to_matrix()).to_quaternion()
                if lims.get(j) is not None:
                    q = Quaternion(limits.clamp(q, lims[j], keep[j]))
                pose.rotations[j] = q   # bases use this pass's frames: first-order exact
            frames, heads = fk(skel, pose)
        return pose
