"""Read CLIP STUDIO `.pose` pose materials (import only). Pure Python, no bpy.

Format: docs/clip-studio-pose-format.md. A C2F container (magic, then chunks
of 4-byte type + 8-byte big-endian length + payload) holds an SQLite page store
in which the pose is an embedded XML file spread over 4096-byte overflow pages.
The XML is a Mixamo-like node tree; each node has a full local transform
(`rotquat` w x y z, `trans` in cm, Y up). Bone local X points along the bone,
local Y is the lateral / hinge axis.
"""
import math
import xml.etree.ElementTree as ET
from dataclasses import dataclass, field
from typing import Dict, List, Optional, Tuple

from . import canonical as C

MAGIC = b"\x89C2F\r\n\x1a\n"
PAGE = 4096
END_TAG = b"</celsysdocument>"
SQLITE = b"SQLite format 3\x00"

Quat = Tuple[float, float, float, float]
Vec = Tuple[float, float, float]


# --------------------------------------------------------------------------
# Container
# --------------------------------------------------------------------------

def _chunks(data: bytes):
    """(type, payload start, payload end) of every chunk after the 12-byte header."""
    i = 12
    while i + 12 <= len(data):
        kind, n = data[i:i + 4], int.from_bytes(data[i + 4:i + 12], "big")
        yield kind, i + 12, i + 12 + n
        if n <= 0 and kind == b"TAIL":
            return
        i += 12 + n


def _db_start(data: bytes, pos: int) -> int:
    """Start of the page store holding byte `pos`: the SQLite header, else its dATA chunk."""
    s = data.rfind(SQLITE, 0, pos)
    if s >= 0:
        return s
    for kind, a, b in _chunks(data):
        if kind == b"dATA" and a <= pos < b:
            return a
    raise ValueError("cannot locate the page store in the .pose file")


def unpack(data: bytes) -> str:
    """The pose XML from a `.pose` container (or a bare `.pep`, which is XML already)."""
    if data.lstrip()[:5] == b"<?xml":
        return data.decode("utf-8")
    if not data.startswith(MAGIC):
        raise ValueError("not a CLIP STUDIO pose file (bad magic)")
    start = data.find(b"<?xml")
    if start < 0:
        raise ValueError("no pose XML found in the file")
    nul = data.find(b"\x00", start)
    if nul < 0:
        raise ValueError("truncated .pose file")
    out = bytearray(data[start:nul])
    if END_TAG in out:
        return out[:out.index(END_TAG) + len(END_TAG)].decode("utf-8")
    db = _db_start(data, start)
    ptr = int.from_bytes(data[nul:nul + 4], "big")   # the cell's overflow pointer
    seen = set()
    while ptr:
        if ptr in seen:
            raise ValueError("corrupt .pose file (page loop)")
        seen.add(ptr)
        off = db + (ptr - 1) * PAGE
        if off + 4 > len(data):
            raise ValueError("corrupt .pose file (page pointer past the end)")
        page = data[off:off + PAGE]
        out += page[4:]
        if END_TAG in out:
            return out[:out.index(END_TAG) + len(END_TAG)].decode("utf-8")
        ptr = int.from_bytes(page[:4], "big")
    raise ValueError("truncated .pose file (pose XML does not end)")


# --------------------------------------------------------------------------
# Nodes
# --------------------------------------------------------------------------

@dataclass
class Node:
    name: str
    parent: Optional[str]
    rot: Quat      # w x y z, local
    trans: Vec     # cm, local, Y up
    children: List[str] = field(default_factory=list)


def parse(xml: str) -> Dict[str, Node]:
    """Nodes by name, in tree order (parents first)."""
    try:
        root = ET.fromstring(xml)
    except ET.ParseError as e:   # a SyntaxError, not a ValueError
        raise ValueError(f"broken pose XML: {e}")
    pose = root.find("pose")
    if pose is None:
        raise ValueError("no <pose> in the pose XML")
    nodes: Dict[str, Node] = {}

    def walk(el, parent):
        name = el.get("name", "")
        try:
            rot = tuple(float(v) for v in el.get("rotquat", "1 0 0 0").split())
            trans = tuple(float(v) for v in el.get("trans", "0 0 0").split())
        except ValueError:
            raise ValueError(f"bad numbers on node {name!r}")
        if len(rot) != 4 or len(trans) != 3:
            raise ValueError(f"bad transform on node {name!r}")
        if abs(math.sqrt(sum(v * v for v in rot)) - 1.0) > 1e-3:
            raise ValueError(f"node {name!r} has a non-unit rotation")
        nodes[name] = Node(name, parent, rot, trans)
        if parent is not None:
            nodes[parent].children.append(name)
        for ch in el.findall("node"):
            walk(ch, name)

    for el in pose.findall("node"):
        walk(el, None)
    return nodes


def _name_table() -> Dict[str, str]:
    t = {"hips_bb_": "hips", "spine_bb_": "spine", "spine1_bb_": "chest",
         "spine2_bb_": "upper_chest", "neck_bb_": "neck", "head_bb_": "head"}
    parts = {"shoulder": "shoulder", "arm": "upper_arm", "forearm": "lower_arm", "hand": "hand",
             "upleg": "upper_leg", "leg": "lower_leg", "foot": "foot", "toebase": "toes"}
    for side, s in (("left", "l"), ("right", "r")):
        for src, part in parts.items():
            t[f"{side}{src}_bb_"] = f"{part}_{s}"
        for f in C.FINGERS:
            for i in (1, 2, 3):
                t[f"{side}hand{f}{i}_bb_"] = f"{f}_{i}_{s}"
    return t


NAME_TO_CANON = _name_table()


def is_tip(name: str) -> bool:
    """End nodes (`*4_bb_`, `*_end_bb_`): tip points, not bones."""
    return name.endswith("4_bb_") or name.endswith("_end_bb_")


def unknown_names(nodes) -> List[str]:
    return [n for n in nodes if n != "root_group_" and n not in NAME_TO_CANON and not is_tip(n)]


# --------------------------------------------------------------------------
# FK and axes
# --------------------------------------------------------------------------

def qmul(a: Quat, b: Quat) -> Quat:
    aw, ax, ay, az = a
    bw, bx, by, bz = b
    return (aw * bw - ax * bx - ay * by - az * bz, aw * bx + ax * bw + ay * bz - az * by,
            aw * by - ax * bz + ay * bw + az * bx, aw * bz + ax * by - ay * bx + az * bw)


def qrot(q: Quat, v: Vec) -> Vec:
    w, x, y, z = qmul(qmul(q, (0.0,) + tuple(v)), (q[0], -q[1], -q[2], -q[3]))
    return (x, y, z)


def to_blender(v: Vec, scale: float = 1.0) -> Vec:
    """CLIP STUDIO (Y up, left +X, facing +Z) -> Blender character space (Z up, faces -Y)."""
    return (v[0] * scale, -v[2] * scale, v[1] * scale)


@dataclass
class Frame:
    pos: Vec               # metres, Blender character space
    axes: Tuple[Vec, Vec, Vec]   # the bone's local X, Y, Z in Blender character space


def world_frames(nodes: Dict[str, Node], keep_root: bool = False) -> Dict[str, Frame]:
    """Canonical name -> world frame of every known bone (and the hips position)."""
    rot: Dict[str, Quat] = {}
    pos: Dict[str, Vec] = {}
    for name, n in nodes.items():   # parents first
        if n.parent is None:
            if name == "root_group_" and not keep_root:
                rot[name], pos[name] = (1.0, 0.0, 0.0, 0.0), (0.0, 0.0, 0.0)
            else:
                rot[name], pos[name] = n.rot, n.trans
            continue
        pr, pp = rot[n.parent], pos[n.parent]
        rot[name] = qmul(pr, n.rot)
        off = qrot(pr, n.trans)
        pos[name] = (pp[0] + off[0], pp[1] + off[1], pp[2] + off[2])
    out = {}
    for name, canon in NAME_TO_CANON.items():
        if name in rot:
            q = rot[name]
            axes = tuple(to_blender(qrot(q, a)) for a in ((1, 0, 0), (0, 1, 0), (0, 0, 1)))
            out[canon] = Frame(to_blender(pos[name], 0.01), axes)
    return out


def leg_length(frames: Dict[str, Frame]) -> Optional[float]:
    """Hip to ankle along the left (or right) leg, metres."""
    for s in ("l", "r"):
        names = (f"upper_leg_{s}", f"lower_leg_{s}", f"foot_{s}")
        if all(n in frames for n in names):
            p = [frames[n].pos for n in names]
            return sum(math.dist(p[i], p[i + 1]) for i in range(2))
    return None
