"""Whole-pose edits built on `retarget`: mirror and straighten.

Each returns local rotations for `pose_io.write_pose` (and leaves the rig
showing the result, unkeyed); only the bones they change are returned.
"""
from typing import Dict, Iterable

from mathutils import Matrix, Quaternion

from . import canonical as C
from . import limits
from .retarget import Pose, Rig, Skeleton, fk, mirror_rotation

MIRROR_GROUPS = {"arms": "arm", "hands": "hand", "legs": "leg"}


def mirror(rig: Rig, groups: Iterable[str] = ("arms", "hands", "legs"),
           source: str = "l") -> Dict[str, Quaternion]:
    """Copy the `source` side ('l' or 'r') onto the other side, mirrored across X.

    `groups`: any of 'arms' (shoulder to hand), 'hands' (fingers), 'legs'.
    Works through canonical names, so rigs without symmetric naming work too.
    """
    want = {MIRROR_GROUPS[g] for g in groups}
    skel, pose = rig.read()
    changed = []
    for c in skel.order:
        b = C.BY_NAME[c]
        src = C.mirror(c)
        if b.side and b.side != source and b.group in want and src in pose.rotations:
            pose.rotations[c] = mirror_rotation(pose.rotations[src])
            changed.append(c)
    if not changed:
        return {}
    frames, _ = fk(skel, pose)
    return rig.local_rotations({c: frames[c] for c in changed})


STRAIGHTEN = {
    "torso": (("spine", "chest", "upper_chest"),
              ("neck", "head", "shoulder_l", "shoulder_r", "upper_arm_l", "upper_arm_r")),
    "neck": (("neck", "head"), ()),
}


def _heading(rig: Rig, canon: str, frames) -> Matrix:
    """Turn about the character's up axis of a bone, relative to its rest frame."""
    d = frames[canon] @ rig.rest_frame[canon].transposed()
    f = d @ rig.forward
    f -= rig.up * f.dot(rig.up)
    if f.length < 1e-4:     # facing straight up or down: no heading
        return Matrix.Identity(3)
    return rig.forward.rotation_difference(f).to_matrix()


def straighten(rig: Rig, part: str = "torso") -> Dict[str, Quaternion]:
    """Set the spine (part='torso') or neck and head (part='neck') upright, as at rest,
    turned only by the heading of the bone below. The bones above keep their world
    rotation, so the rest of the pose stays as it was (arms, head)."""
    bones, keep = STRAIGHTEN[part]
    frames, _ = rig.frames()
    bones = [c for c in bones if c in frames]
    if not bones:
        return {}
    base = rig.parent[bones[0]]
    turn = _heading(rig, base, frames) if base else Matrix.Identity(3)
    new = {c: turn @ rig.rest_frame[c] for c in bones}
    # first mapped bone of each kept chain (neck, else head; shoulder, else upper arm)
    for c in keep:
        if c in frames and rig.parent[c] in new:
            new[c] = frames[c]
    return rig.local_rotations(new)


AXES = {"twist": 0, "x": 1, "z": 2}


def set_angle(pose: Pose, canon: str, axis: str, value: float, use_limits: bool = True,
              keep=None) -> Pose:
    """Set one component of a joint rotation: 'twist' (about the bone), 'x' or 'z'
    bend (canonical frame, see `limits`), radians. Returns a new pose."""
    pose = pose.copy()
    vals = list(limits.decompose(pose.rotations[canon]))
    vals[AXES[axis]] = value
    q = limits.compose(*vals)
    if use_limits:
        q = limits.clamp(q, limits.limit(canon), keep)
    pose.rotations[canon] = Quaternion(q)
    return pose


def limb(lower: str):
    """(upper, lower, end) canonical names of the arm or leg that `lower` belongs to."""
    side = lower[-2:]
    if lower.startswith("lower_arm"):
        return "upper_arm" + side, lower, "hand" + side
    return "upper_leg" + side, lower, "foot" + side


def swivel(skel: Skeleton, pose: Pose, lower: str, angle: float) -> Pose:
    """Turn an elbow/knee around the shoulder->wrist (hip->ankle) line by `angle`.
    Wrist position and elbow angle are unchanged; the hand/foot keeps its world
    rotation. Returns a new pose."""
    upper, lower, end = limb(lower)
    pose = pose.copy()
    frames, heads = fk(skel, pose)
    axis = heads[end] - heads[upper]
    if axis.length < 1e-6:
        return pose
    turn = Quaternion(axis.normalized(), angle).to_matrix()
    p = skel.parent[upper]
    base = skel.link[upper] if p is None else frames[p] @ skel.link[upper]
    pose.rotations[upper] = (base.transposed() @ turn @ frames[upper]).to_quaternion()
    new, _ = fk(skel, pose)
    pose.rotations[end] = (skel.link[end].transposed() @ new[lower].transposed()
                           @ frames[end]).to_quaternion()
    return pose


def move_root(skel: Skeleton, pose: Pose, delta=None, angle: float = 0.0, up=None,
              pivot=None) -> Pose:
    """Move the whole body by `delta` and turn it by `angle` about `up` through `pivot`
    (armature space). Every joint rotation below the hips is kept. Returns a new pose."""
    pose = pose.copy()
    root = skel.order[0]
    if angle and up is not None:
        turn = Quaternion(up, angle).to_matrix()
        if pivot is not None:
            pose.root = pivot + turn @ (pose.root - pivot)
        link = skel.link[root]
        pose.rotations[root] = (link.transposed() @ turn @ link
                                @ pose.rotations[root].to_matrix()).to_quaternion()
    if delta is not None:
        pose.root = pose.root + delta
    return pose
