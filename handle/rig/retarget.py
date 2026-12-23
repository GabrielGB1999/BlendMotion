"""Rig-independent pose representation: canonical frames and joint rotations.

Every mapped bone gets a *canonical frame*, a rotation in armature space whose
columns are (x, y, z):

* y (primary): from the bone's head to the head of its main canonical child
  (upper_arm -> lower_arm, hips -> spine, hand -> middle_1, ...), or along the
  bone when it has none. Using the child, not the bone's own tail, makes it
  independent of how the rig points its bones (UE pelvis, Rigify hips).
* z (secondary): character forward, or up for feet/toes/thumbs, made
  perpendicular to y. x = y × z.

The frame is fixed to the bone (computed at rest, then carried by the bone's
pose), so a posed frame is absolute: two rigs whose frames match show the same
pose, whatever their rest poses (T or A), bone rolls or names.

The *joint rotation* Q of a bone is its frame relative to its canonical
parent, measured from the canonical T-pose (`T_DIR`):
``F_bone = F_parent · L · Q`` with ``L = T_parent⁻¹ · T_bone``. Q is identity in
a perfect T-pose on any rig; `limits` are defined on Q; mirroring a pose is
``Q_r = (w, x, -y, -z)`` of ``Q_l``.

Character space follows the mapper: faces -Y, left is +X, +Z up, after the
object's X/Y tilt (FBX Y-up imports); its turn about Z does not matter.
"""
import math
from dataclasses import dataclass, field
from typing import Dict, List, Optional, Tuple

import bpy
from mathutils import Matrix, Quaternion, Vector

from . import canonical as C
from .mapper import RigMapping
from .pose_io import set_rotation

FORWARD = Vector((0.0, -1.0, 0.0))
UP = Vector((0.0, 0.0, 1.0))

# canonical T-pose bone directions, left side / centre, character space
_T_DIR = {
    "hips": (0, 0, 1), "spine": (0, 0, 1), "chest": (0, 0, 1), "upper_chest": (0, 0, 1),
    "neck": (0, 0, 1), "head": (0, 0, 1),
    "shoulder": (1, 0, 0), "upper_arm": (1, 0, 0), "lower_arm": (1, 0, 0), "hand": (1, 0, 0),
    "upper_leg": (0, 0, -1), "lower_leg": (0, 0, -1), "foot": (0, -2, -1), "toes": (0, -1, 0),
}
_UP_REF = {"foot", "toes", "thumb_1", "thumb_2", "thumb_3"}

# main child, in order of preference (first one that is mapped)
_CHILD = {
    "hips": ("spine",), "spine": ("chest", "upper_chest", "neck", "head"),
    "chest": ("upper_chest", "neck", "head"), "upper_chest": ("neck", "head"), "neck": ("head",),
    "shoulder": ("upper_arm",), "upper_arm": ("lower_arm",), "lower_arm": ("hand",),
    "hand": ("middle_1", "index_1", "ring_1"), "upper_leg": ("lower_leg",),
    "lower_leg": ("foot",), "foot": ("toes",),
}
for _f in C.FINGERS:
    _CHILD[f"{_f}_1"] = (f"{_f}_2",)
    _CHILD[f"{_f}_2"] = (f"{_f}_3",)


def _sided(canon: str, part: str) -> str:
    side = C.BY_NAME[canon].side
    return part if side is None or part in ("spine", "chest", "upper_chest", "neck", "head") \
        else f"{part}_{side}"


def t_direction(canon: str) -> Vector:
    """Canonical T-pose direction of a bone in character space."""
    b = C.BY_NAME[canon]
    d = Vector(_T_DIR.get(b.part, (1, 0, 0))).normalized()
    if b.side == "r":
        d.x = -d.x
    return d


def make_frame(primary: Vector, ref: Vector, alt: Vector) -> Matrix:
    """Rotation with y = primary, z = ref made perpendicular (alt if ref is parallel)."""
    y = primary.normalized()
    z = ref - y * ref.dot(y)
    if z.length < 1e-4:
        z = alt - y * alt.dot(y)
    z.normalize()
    x = y.cross(z)
    return Matrix((x, y, z)).transposed()


@dataclass
class Skeleton:
    """What FK needs, rig independent: canonical tree, links and bone offsets."""
    order: List[str]                       # parents before children
    parent: Dict[str, Optional[str]]       # resolved canonical parent
    link: Dict[str, Matrix]                # L = T_parent^-1 T_bone (T_bone for the root)
    offset: Dict[str, Vector]              # head in parent frame coordinates
    tip: Dict[str, Vector] = field(default_factory=dict)  # bone tail in own frame coordinates


@dataclass
class Pose:
    rotations: Dict[str, Quaternion]       # canonical joint rotations Q
    root: Vector                           # hips head, armature space

    def copy(self) -> "Pose":
        return Pose({k: q.copy() for k, q in self.rotations.items()}, self.root.copy())


def fk(skel: Skeleton, pose: Pose) -> Tuple[Dict[str, Matrix], Dict[str, Vector]]:
    """World (armature space) frames and head positions of every bone."""
    frames: Dict[str, Matrix] = {}
    heads: Dict[str, Vector] = {}
    for n in skel.order:
        p = skel.parent[n]
        q = pose.rotations[n].to_matrix()
        if p is None:
            frames[n] = skel.link[n] @ q
            heads[n] = pose.root.copy()
        else:
            fp = frames[p]
            frames[n] = fp @ skel.link[n] @ q
            heads[n] = heads[p] + fp @ skel.offset[n]
    return frames, heads


def joints(skel: Skeleton, frames: Dict[str, Matrix]) -> Dict[str, Quaternion]:
    """Joint rotations Q from world frames: Q = L^-1 F_parent^-1 F_bone."""
    out = {}
    for n in skel.order:
        p = skel.parent[n]
        rel = frames[n] if p is None else frames[p].transposed() @ frames[n]
        out[n] = (skel.link[n].transposed() @ rel).to_quaternion()
    return out


def mirror_rotation(q: Quaternion) -> Quaternion:
    """Joint rotation of the opposite-side bone in a left/right mirrored pose."""
    return Quaternion((q.w, q.x, -q.y, -q.z))


def _rot(m) -> Matrix:
    return m.to_quaternion().to_matrix()   # drops scale and shear


class Rig:
    """One mapped armature object seen through the canonical skeleton."""

    def __init__(self, obj, mapping: RigMapping):
        self.obj = obj
        self.mapping = mapping
        bones = obj.data.bones
        present = {c: n for c, n in mapping.mapped_items() if n in bones}
        self.bone = present                                  # canonical -> bone name
        self.canon = {n: c for c, n in present.items()}      # bone name -> canonical
        self.order = [c for c in C.NAMES if c in present]    # C.NAMES is parent-first
        self.parent = {c: C.resolved_parent(c, present) for c in self.order}

        turn = obj.matrix_world.to_euler()
        turn.z = 0.0
        to_arm = turn.to_matrix().transposed()                # character -> armature space
        fwd, up = to_arm @ FORWARD, to_arm @ UP
        self.forward, self.up = fwd, up                      # character axes, armature space
        self.to_arm = to_arm                                 # character -> armature rotation
        self.rest_frame: Dict[str, Matrix] = {}

        self.offset_local: Dict[str, Matrix] = {}            # O = R_rest^-1 C, bone-local frame
        self.t_frame: Dict[str, Matrix] = {}
        for c in self.order:
            b = bones[present[c]]
            ref, alt = (up, fwd) if C.BY_NAME[c].part in _UP_REF else (fwd, up)
            primary = None
            for part in _CHILD.get(C.BY_NAME[c].part, ()):
                child = present.get(_sided(c, part))
                if child is not None:
                    d = bones[child].head_local - b.head_local
                    if d.length > 1e-6:
                        primary = d
                        break
            if primary is None:
                primary = b.tail_local - b.head_local
            rest = make_frame(primary, ref, alt)
            self.rest_frame[c] = rest
            self.offset_local[c] = _rot(b.matrix_local).transposed() @ rest
            self.t_frame[c] = make_frame(to_arm @ t_direction(c), ref, alt)

    # -- reading ------------------------------------------------------------
    def frames(self) -> Tuple[Dict[str, Matrix], Dict[str, Vector]]:
        """Current posed canonical frames and head positions, armature space."""
        pbs = self.obj.pose.bones
        frames, heads = {}, {}
        for c in self.order:
            pb = pbs[self.bone[c]]
            frames[c] = _rot(pb.matrix) @ self.offset_local[c]
            heads[c] = pb.head.copy()
        return frames, heads

    def read(self) -> Tuple[Skeleton, Pose]:
        """Skeleton and pose of the current state (offsets taken from the current pose,
        so unmapped bones in between, e.g. extra spine bones, are carried as they are)."""
        frames, heads = self.frames()
        link, offset, tip = {}, {}, {}
        pbs = self.obj.pose.bones
        for c in self.order:
            p = self.parent[c]
            tp = self.t_frame[c]
            link[c] = tp if p is None else self.t_frame[p].transposed() @ tp
            if p is not None:
                offset[c] = frames[p].transposed() @ (heads[c] - heads[p])
            tip[c] = frames[c].transposed() @ (pbs[self.bone[c]].tail - heads[c])
        skel = Skeleton(list(self.order), dict(self.parent), link, offset, tip)
        return skel, Pose(joints(skel, frames), heads[self.order[0]].copy())

    # -- writing ------------------------------------------------------------
    def _guess(self, frames: Dict[str, Matrix]) -> Dict[str, Quaternion]:
        """Local rotations assuming unmapped bones follow their nearest mapped ancestor."""
        pbs = self.obj.pose.bones
        delta: Dict[str, Matrix] = {}   # bone name -> world rotation change

        def change(pb) -> Matrix:
            if pb is None:
                return Matrix.Identity(3)
            d = delta.get(pb.name)
            if d is None:
                d = change(pb.parent)
                delta[pb.name] = d
            return d

        out = {}
        for c in self.order:
            if c not in frames:
                continue
            pb = pbs[self.bone[c]]
            new = frames[c] @ self.offset_local[c].transposed()
            delta[pb.name] = new @ _rot(pb.matrix).transposed()
            rest = _rot(pb.bone.matrix_local)
            if pb.parent is None:
                local = rest.transposed() @ new
            else:
                par_new = change(pb.parent) @ _rot(pb.parent.matrix)
                local = rest.transposed() @ _rot(pb.parent.bone.matrix_local) \
                    @ par_new.transposed() @ new
            out[c] = local.to_quaternion()
        return out

    def local_rotations(self, frames: Dict[str, Matrix], passes: int = 4,
                        tolerance: float = 1e-4) -> Dict[str, Quaternion]:
        """Local pose-bone rotations (for `pose_io.write_pose`) that give `frames`.

        Bones not in `frames` keep their local rotation. Starts from a
        hierarchy-based guess, then corrects against the evaluated pose, so
        parents driven by constraints (Rigify MCH bones) are handled too.
        Leaves the rig showing the result (not keyed).
        """
        out = self._guess(frames)
        pbs = self.obj.pose.bones
        for _ in range(passes):
            for c, q in out.items():
                set_rotation(pbs[self.bone[c]], q)
            bpy.context.view_layer.update()
            worst = 0.0
            for c in out:
                pb = pbs[self.bone[c]]
                want = frames[c] @ self.offset_local[c].transposed()
                fix = (_rot(pb.matrix).transposed() @ want).to_quaternion()
                worst = max(worst, min(fix.angle, 2 * math.pi - fix.angle))   # q ~ -q
                out[c] = (out[c] @ fix).normalized()
            if worst < tolerance:
                break
        return out

    def hips_location(self, head: Vector) -> Optional[Vector]:
        """Local location of the hips bone that puts its head at `head` (armature space)."""
        name = self.bone.get("hips")
        if name is None:
            return None
        pb = self.obj.pose.bones[name]
        rest = pb.bone.matrix_local
        if pb.parent is None:
            local = head
        else:
            local = pb.parent.bone.matrix_local @ pb.parent.matrix.inverted() @ head
        return _rot(rest).transposed() @ (local - rest.translation)

    def write(self, skel: Skeleton, pose: Pose):
        """(local rotations, hips location) for a solved pose."""
        frames, heads = fk(skel, pose)
        return self.local_rotations(frames), self.hips_location(heads[skel.order[0]])
