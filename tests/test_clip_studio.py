"""CLIP STUDIO .pose import: container, parsing, FK, and retargeting onto rigs.

No CLIP STUDIO asset is committed: files are synthesised from a posed test rig.
The synthetic files mirror the lateral axis on the right side and use local Z
for thumbs, so the importer's axis/sign choice is exercised.
"""
import math
import os
import random
import tempfile
import xml.etree.ElementTree as ET

import bpy
from mathutils import Matrix, Quaternion, Vector

import handle
import rigs
from handle.rig import canonical as C
from handle.rig import clip_studio as CS
from handle.rig import limits, mapper, pose_io, posing, retarget, store
from handle.ui import operators

CANON_TO_NAME = {c: n for n, c in CS.NAME_TO_CANON.items()}


# ---- synthetic files --------------------------------------------------------

def make_pose_file(xml: str, first: int = 700, sqlite_header: bool = True) -> bytes:
    """C2F container: magic, HEAD, an opaque dATA, a page store holding the XML in a cell
    of `first` bytes plus 4096-byte overflow pages (4-byte next pointer each), TAIL."""
    data = xml.encode("utf-8")
    local, rest = data[:first], data[first:]
    pieces = [rest[i:i + CS.PAGE - 4] for i in range(0, len(rest), CS.PAGE - 4)]
    page1 = bytearray((CS.SQLITE if sqlite_header else b"\x00" * 16) + b"\x00" * 84)
    page1 += local + (2 if pieces else 0).to_bytes(4, "big")
    page1 += b"\x00" * (CS.PAGE - len(page1))
    db = bytes(page1)
    for i, p in enumerate(pieces):
        nxt = i + 3 if i + 1 < len(pieces) else 0
        db += nxt.to_bytes(4, "big") + p + b"\x00" * (CS.PAGE - 4 - len(p))

    def chunk(kind, payload):
        return kind + len(payload).to_bytes(8, "big") + payload

    return (CS.MAGIC + b"\x00\x00\x00\x01" + chunk(b"HEAD", b"") + chunk(b"dATA", os.urandom(200))
            + chunk(b"dATA", db) + chunk(b"TAIL", b""))


def _to_clip(v):
    """Blender character space -> CLIP STUDIO space (inverse of CS.to_blender)."""
    return Vector((v[0], v[2], -v[1]))


def xml_from_rig(obj, m, root_turn=0.0, root_offset=(0, 0, 0)):
    """Pose XML of a rig's current pose, in CLIP STUDIO's conventions."""
    rig = retarget.Rig(obj, m)
    frames, heads = rig.frames()
    world = {}
    for c in rig.order:
        f = frames[c]
        X = f.col[1]
        if C.BY_NAME[c].part.startswith("thumb"):
            Y = f.col[2]                         # thumbs: lateral axis is local Z
        else:
            Y = f.col[0] * (-1 if C.BY_NAME[c].side == "r" else 1)   # mirrored sign
        Z = X.cross(Y)
        rot = Matrix((_to_clip(X), _to_clip(Y), _to_clip(Z))).transposed().to_quaternion()
        world[c] = (rot, _to_clip(heads[c]) * 100)
    root = ET.Element("celsysdocument", version="1.0.0")
    pose = ET.SubElement(root, "pose", version="1.0.0")
    rq = Quaternion((0, 1, 0), root_turn)
    rg = ET.SubElement(pose, "node", id="-1", name="root_group_",
                       rotquat=" ".join(f"{v:.9f}" for v in rq), trans="%f %f %f" % tuple(root_offset))
    els = {}
    for c in rig.order:
        p = C.resolved_parent(c, set(rig.order))
        q, t = world[c]
        if p is None:
            lq, lt = q, t
        else:
            pq, pt = world[p]
            lq, lt = pq.conjugated() @ q, pq.conjugated() @ (t - pt)
        els[c] = ET.SubElement(els[p] if p else rg, "node", id="-1", name=CANON_TO_NAME[c],
                               rotquat=" ".join(f"{v:.9f}" for v in lq),
                               trans=" ".join(f"{v:.6f}" for v in lt))
    ET.SubElement(els["head"], "node", id="-1", name="head_end_bb_", rotquat="1 0 0 0", trans="0 10 0")
    return '<?xml version="1.0" encoding="UTF-8"?>' + ET.tostring(root, encoding="unicode")


def _posed(build=rigs.build_mixamo, seed=3, angle=0.5, twist=0.0):
    rigs.reset()
    obj = build()
    m = mapper.map_armature(obj)
    bpy.context.view_layer.objects.active = obj
    bpy.ops.object.mode_set(mode='POSE')
    rnd = random.Random(seed)
    rot = {c: Quaternion(Vector([rnd.uniform(-1, 1) for _ in range(3)]).normalized(),
                         rnd.uniform(-angle, angle)) for c, _ in m.mapped_items()}
    if twist:
        rot["lower_arm_l"] = Quaternion((0, 1, 0), twist)   # Blender bone Y = along the bone
    pose_io.write_pose(obj, m, rot, key=False, undo_label=None)
    bpy.context.view_layer.update()
    return obj, m


def _target(rows_or_build):
    if callable(rows_or_build):
        obj = rows_or_build()
    else:
        obj = rigs.build_armature("Target", rows_or_build)
    m = mapper.map_armature(obj)
    bpy.context.view_layer.objects.active = obj
    bpy.ops.object.mode_set(mode='POSE')
    return obj, m


def _import(obj, m, xml, scope="FULL", keep_root=False):
    frames = CS.world_frames(CS.parse(xml), keep_root)
    rot, loc, done = operators.import_frames(obj, m, frames, scope)
    pose_io.write_pose(obj, m, rot, key=False, hips_location=loc, undo_label=None)
    bpy.context.view_layer.update()
    return done


def _deg(a, b):
    return math.degrees(a.angle(b))


# ---- container and parsing ------------------------------------------------------

def _sample_xml():
    obj, m = _posed()
    return xml_from_rig(obj, m)


def test_unpack_round_trip_and_page_edges():
    xml = _sample_xml()
    assert CS.unpack(make_pose_file(xml)) == xml
    assert CS.unpack(make_pose_file(xml, sqlite_header=False)) == xml   # chunk walk path
    rest = (len(xml.encode()) - 700) % (CS.PAGE - 4)
    assert CS.unpack(make_pose_file(xml, first=700 + rest)) == xml      # ends exactly on a page
    assert CS.unpack(make_pose_file(xml, first=len(xml.encode()))) == xml   # no overflow at all
    assert CS.unpack(xml.encode()) == xml                                  # bare .pep


def _raises(data, words):
    try:
        CS.unpack(data)
    except ValueError as e:
        assert words in str(e), e
    else:
        raise AssertionError("no error")


def test_unpack_errors():
    xml = _sample_xml()
    good = make_pose_file(xml)
    _raises(b"PNG" + good[3:], "bad magic")
    _raises(good[:len(good) // 2], "page pointer past the end")
    loop = bytearray(good)
    db = good.find(CS.SQLITE)
    p2 = db + CS.PAGE
    loop[p2:p2 + 4] = (2).to_bytes(4, "big")       # page 2 points to itself
    _raises(bytes(loop), "page loop")
    _raises(CS.MAGIC + b"\x00" * 50, "no pose XML")


def test_parse_and_fk():
    xml = _sample_xml()
    nodes = CS.parse(xml)
    assert "hips_bb_" in nodes and nodes["hips_bb_"].parent == "root_group_"
    assert CS.unknown_names(nodes) == []
    rigs.reset()
    obj = rigs.build_mixamo()
    frames = CS.world_frames(CS.parse(xml_from_rig(obj, mapper.map_armature(obj))))
    assert frames["hand_l"].pos[0] > 0.5 and frames["hand_r"].pos[0] < -0.5   # left is +X
    assert abs(frames["hips"].pos[2] - 1.0) < 1e-4 and frames["foot_l"].pos[2] < 0.15
    l = math.dist(frames["upper_arm_l"].pos, frames["lower_arm_l"].pos)
    r = math.dist(frames["upper_arm_r"].pos, frames["lower_arm_r"].pos)
    assert abs(l - r) < 1e-6
    import re
    bad = re.sub(r'(name="neck_bb_" rotquat=")[^"]*', r"\g<1>1 1 0 0", xml)
    for broken, words in ((bad, "non-unit"), (xml[:-30], "broken pose XML")):
        try:
            CS.parse(broken)
        except ValueError as e:
            assert words in str(e), e
        else:
            raise AssertionError(words)
    renamed = xml.replace("lefthandindex1_bb_", "weird_bb_")
    assert CS.unknown_names(CS.parse(renamed)) == ["weird_bb_"]


# ---- retargeting ----------------------------------------------------------------

def _check_matches(src, dst, tol=2.0, skip=()):
    for c in dst:
        if c in src and not c.startswith(skip):
            assert _deg(src[c].col[1], dst[c].col[1]) < tol, (c, "direction")
            assert _deg(src[c].col[2], dst[c].col[2]) < tol, (c, "secondary")


def test_full_body_import_onto_other_rigs():
    obj, m = _posed(twist=math.radians(80))
    src, src_heads = retarget.Rig(obj, m).frames()
    xml = xml_from_rig(obj, m, root_turn=0.7, root_offset=(40, 0, -25))
    a_pose = rigs._render(_a_pose_rows(), rigs.ue5)
    for target in (rigs.build_ue5, rigs.build_layered, rigs.build_game_dotted, a_pose):
        t_obj, t_m = _target(target)
        _import(t_obj, t_m, xml)
        dst, heads = retarget.Rig(t_obj, t_m).frames()
        _check_matches(src, dst)
        assert (heads["hips"] - src_heads["hips"]).length < 1e-3   # root placement dropped
        bpy.data.objects.remove(t_obj)


def test_keep_root_placement():
    obj, m = _posed()
    xml = xml_from_rig(obj, m, root_turn=math.radians(90), root_offset=(50, 0, 0))
    t_obj, t_m = _target(rigs.build_ue5)
    _import(t_obj, t_m, xml, keep_root=True)
    _, heads = retarget.Rig(t_obj, t_m).frames()
    _, src_heads = retarget.Rig(obj, m).frames()
    assert (heads["hips"] - src_heads["hips"]).length > 0.3


def test_hand_scope_moves_only_fingers():
    obj, m = _posed(seed=8)
    xml = xml_from_rig(obj, m)
    src, _ = retarget.Rig(obj, m).frames()
    t_obj, t_m = _target(rigs.build_mixamo)
    before, _ = retarget.Rig(t_obj, t_m).frames()
    done = _import(t_obj, t_m, xml, scope="LEFT_HAND")
    assert done and all(C.BY_NAME[c].group == "hand" and c.endswith("_l") for c in done)
    after, _ = retarget.Rig(t_obj, t_m).frames()
    for c in after:
        if c not in done:
            assert _deg(before[c].col[1], after[c].col[1]) < 1e-3, c
    # finger joints relative to the hand match the source
    for c in ("index_2_l", "thumb_1_l"):
        p = C.BY_NAME[c].parent
        rs = src[p].transposed() @ src[c]
        rd = after[p].transposed() @ after[c]
        assert (rs.to_quaternion().rotation_difference(rd.to_quaternion())).angle < 0.02, c


def test_operator_imports_file_and_keys():
    obj, m = _posed(seed=4)
    xml = xml_from_rig(obj, m)
    path = os.path.join(tempfile.mkdtemp(), "test.pose")
    with open(path, "wb") as f:
        f.write(make_pose_file(xml))
    t_obj, t_m = _target(rigs.build_ue5)
    store.store_mapping(t_obj, t_m)
    handle.register()
    try:
        assert bpy.ops.handle.import_clip_pose(filepath=path) == {'FINISHED'}
        assert t_obj.animation_data and t_obj.animation_data.action
        with open(path, "wb") as f:
            f.write(b"junk")
        try:   # the operator reports an error, which bpy.ops raises in background mode
            bpy.ops.handle.import_clip_pose(filepath=path)
            raise AssertionError("junk file imported")
        except RuntimeError as e:
            assert "bad magic" in str(e)
    finally:
        handle.unregister()


def _a_pose_rows():
    import test_retarget
    return test_retarget._a_pose_rows()


def test_real_sample_if_available():
    """HANDLE_CLIP_POSE=/path/to/material.pose: check a real CLIP STUDIO file (kept out of git)."""
    import unittest
    path = os.environ.get("HANDLE_CLIP_POSE")
    if not path or not os.path.exists(path):
        raise unittest.SkipTest("set HANDLE_CLIP_POSE to a real .pose file")
    with open(path, "rb") as f:
        nodes = CS.parse(CS.unpack(f.read()))
    assert CS.unknown_names(nodes) == [], CS.unknown_names(nodes)
    frames = CS.world_frames(nodes)
    assert len(frames) >= 20 and "hips" in frames
    for a, b in (("upper_arm", "lower_arm"), ("upper_leg", "lower_leg")):
        l = math.dist(frames[a + "_l"].pos, frames[b + "_l"].pos)
        r = math.dist(frames[a + "_r"].pos, frames[b + "_r"].pos)
        assert abs(l - r) < 1e-3, (a, l, r)
    rigs.reset()
    t_obj, t_m = _target(rigs.build_mixamo)
    rig = retarget.Rig(t_obj, t_m)
    src = posing.source_frames(rig, frames)
    skel, _ = rig.read()
    for c in src:   # the chosen lateral axis gives plausible joint twists everywhere
        p = skel.parent[c]
        base = skel.link[c] if p is None else src[p] @ skel.link[c]
        t = limits.decompose((base.transposed() @ src[c]).to_quaternion())[0]
        assert abs(math.degrees(t)) < 80, (c, math.degrees(t))
