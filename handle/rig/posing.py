"""Whole-pose edits built on `retarget`: mirror and straighten.

Each returns local rotations for `pose_io.write_pose` (and leaves the rig
showing the result, unkeyed); only the bones they change are returned.
"""
from typing import Dict, Iterable

from mathutils import Matrix, Quaternion

from . import canonical as C
from .retarget import Rig, fk, mirror_rotation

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
