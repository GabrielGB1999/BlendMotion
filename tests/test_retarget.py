"""Canonical frames and joint rotations across rigs; write-back through real hierarchies."""
import math
import random

import bpy
from mathutils import Quaternion, Vector

import rigs
from handle.rig import mapper, pose_io, retarget


def _angle(a, b):
    """Angle between two rotations (matrices or quaternions), sign-safe."""
    qa = a.to_quaternion() if hasattr(a, "to_quaternion") else a
    qb = b.to_quaternion() if hasattr(b, "to_quaternion") else b
    d = qa.conjugated() @ qb
    return 2 * math.atan2(math.sqrt(d.x ** 2 + d.y ** 2 + d.z ** 2), abs(d.w))


def _rig(build):
    rigs.reset()
    obj = build()
    m = mapper.map_armature(obj)
    bpy.context.view_layer.objects.active = obj
    bpy.ops.object.mode_set(mode='POSE')
    return obj, m, retarget.Rig(obj, m)


def _random_pose(obj, m, seed, angle=0.6, parts=None):
    rnd = random.Random(seed)
    rot = {}
    for c, _ in m.mapped_items():
        if parts and not any(c.startswith(p) for p in parts):
            continue
        axis = Vector([rnd.uniform(-1, 1) for _ in range(3)]).normalized()
        rot[c] = Quaternion(axis, rnd.uniform(-angle, angle))
    pose_io.write_pose(obj, m, rot, key=False, undo_label=None)
    bpy.context.view_layer.update()
    return rot


def _a_pose_rows():
    """Template with arms lowered 40 degrees (A-pose rest)."""
    rows = rigs.template()
    piv = {s: next(h for c, _, h, _ in rows if c == f"upper_arm_{s}") for s in "lr"}
    out = []
    for c, p, h, t in rows:
        s = c[-1]
        arm = (c[-2:] in ("_l", "_r") and not c.startswith(("shoulder", "upper_leg", "lower_leg",
                                                            "foot", "toes", "nub:toes")))
        if arm:
            q = Quaternion((0, 1, 0), math.radians(40) * (1 if s == "l" else -1))
            o = Vector(piv[s])
            h, t = tuple(q @ (Vector(h) - o) + o), tuple(q @ (Vector(t) - o) + o)
        out.append((c, p, h, t))
    return out


def test_rest_tpose_joints_are_identity():
    for build in (rigs.build_mixamo, rigs.build_ue5, rigs.build_game_dotted):
        obj, m, rig = _rig(build)
        _, pose = rig.read()
        exact = ("hips", "spine", "chest", "upper_chest", "neck", "head", "shoulder", "upper_arm",
                 "lower_arm", "upper_leg", "lower_leg")   # bones that lie exactly on T in the template
        for c, q in pose.rotations.items():
            if c.startswith(exact):
                assert q.angle < 1e-4, (build.__name__, c, q.angle)


def test_local_rotations_round_trip():
    """frames -> local rotations reproduces the local pose, on rigs with twist/IK/ORG/DEF bones."""
    for build in (rigs.build_mixamo, rigs.build_ue5, rigs.build_layered):
        obj, m, rig = _rig(build)
        want = _random_pose(obj, m, 7)
        frames, _ = rig.frames()
        got = rig.local_rotations(frames)
        for c, q in want.items():
            if c in got:
                assert _angle(got[c], q) < 1e-4, (build.__name__, c)


def test_write_back_after_fk_edit():
    """Edit joint rotations, write them, and the rig shows exactly the FK result."""
    obj, m, rig = _rig(rigs.build_ue5)
    _random_pose(obj, m, 3, angle=0.3)
    skel, pose = rig.read()
    pose.rotations["upper_arm_l"] = Quaternion((1, 0, 0), 0.7) @ pose.rotations["upper_arm_l"]
    pose.rotations["spine"] = Quaternion((0, 0, 1), 0.4) @ pose.rotations["spine"]
    pose.root += Vector((0.1, 0.0, -0.2))
    rot, loc = rig.write(skel, pose)
    pose_io.write_pose(obj, m, rot, key=False, hips_location=loc, undo_label=None)
    bpy.context.view_layer.update()
    frames, heads = retarget.fk(skel, pose)
    got_f, got_h = rig.frames()
    for c in skel.order:
        assert (got_h[c] - heads[c]).length < 1e-4, c
        assert _angle(got_f[c], frames[c]) < 1e-4, c


def test_pose_transfers_between_t_and_a_pose_rigs():
    """Same joint rotations on a T-pose and an A-pose rig give the same bone directions."""
    obj_a, m_a, rig_a = _rig(rigs.build_mixamo)
    _random_pose(obj_a, m_a, 11, angle=0.5)
    _, pose_a = rig_a.read()
    fa, ha = rig_a.frames()
    obj_b = rigs.build_armature("APose", rigs._render(_a_pose_rows(), rigs.ue5))
    m_b = mapper.map_armature(obj_b)
    rig_b = retarget.Rig(obj_b, m_b)
    skel_b, pose_b = rig_b.read()
    assert pose_b.rotations["upper_arm_l"].angle > math.radians(35)   # A-pose seen as a lowered arm
    pose_b.rotations = {c: q for c, q in pose_a.rotations.items() if c in pose_b.rotations}
    bpy.context.view_layer.objects.active = obj_b
    bpy.ops.object.mode_set(mode='POSE')
    rot, _ = rig_b.write(skel_b, pose_b)
    pose_io.write_pose(obj_b, m_b, rot, key=False, undo_label=None)
    bpy.context.view_layer.update()
    fb, _ = rig_b.frames()
    for c in fb:
        ya, yb = fa[c].col[1], fb[c].col[1]
        assert ya.angle(yb) < math.radians(2), (c, math.degrees(ya.angle(yb)))
        za, zb = fa[c].col[2], fb[c].col[2]
        assert za.angle(zb) < math.radians(2), (c, math.degrees(za.angle(zb)))


def test_rotated_fbx_style_object():
    """Y-up armature data on an object tilted 90 degrees (FBX import) reads as upright."""
    obj, m, rig = _rig(rigs.build_mixamo)
    _random_pose(obj, m, 5, angle=0.4)
    want = rig.read()[1].rotations
    frames, _ = rig.frames()
    to_y_up = Quaternion((1, 0, 0), math.radians(-90))
    rows = [(n, p, tuple(to_y_up @ Vector(h)), tuple(to_y_up @ Vector(t)))
            for n, p, h, t in rigs._render(rigs.template(), rigs.mixamo)]
    obj2 = rigs.build_armature("FBX", rows)
    obj2.rotation_euler = (math.radians(90), 0, math.radians(30))
    bpy.context.view_layer.update()
    m2 = mapper.map_armature(obj2)
    bpy.context.view_layer.objects.active = obj2
    bpy.ops.object.mode_set(mode='POSE')
    rig2 = retarget.Rig(obj2, m2)
    turned = {c: to_y_up.to_matrix() @ f for c, f in frames.items()}   # same shape, Y-up data
    pose_io.write_pose(obj2, m2, rig2.local_rotations(turned), key=False, undo_label=None)
    bpy.context.view_layer.update()
    got = rig2.read()[1].rotations
    for c, q in want.items():
        assert _angle(q, got[c]) < 1e-4, c


def test_write_back_through_rigify_constraint_parents():
    """Generated Rigify: FK controls hang off constraint-driven MCH bones; frames still land."""
    rigs.reset()
    obj = rigs.build_rigify()
    for pb in obj.pose.bones:
        if "IK_FK" in pb:
            pb["IK_FK"] = 1.0
    bpy.context.view_layer.update()
    m = mapper.map_armature(obj)
    rig = retarget.Rig(obj, m)
    frames, _ = rig.frames()
    turn = Quaternion((0, 1, 0), 0.5).to_matrix()
    want = {c: (turn @ f if c in ("upper_chest", "chest", "shoulder_l", "upper_arm_l") else f)
            for c, f in frames.items()}
    pose_io.write_pose(obj, m, rig.local_rotations(want), key=False, undo_label=None)
    bpy.context.view_layer.update()
    got, _ = rig.frames()
    for c in want:
        err = _angle(got[c], want[c])
        assert err < 1e-3, (c, m.bone(c), err)
