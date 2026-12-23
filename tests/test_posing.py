"""Mirror and straighten, on the functions and through the operators."""
import math
import random

import bpy
from mathutils import Quaternion, Vector

import handle
import rigs
from handle.rig import mapper, pose_io, posing, retarget, store


def _setup(build=rigs.build_mixamo, seed=2, angle=0.5):
    rigs.reset()
    obj = build()
    m = mapper.map_armature(obj)
    bpy.context.view_layer.objects.active = obj
    bpy.ops.object.mode_set(mode='POSE')
    rnd = random.Random(seed)
    rot = {c: Quaternion(Vector([rnd.uniform(-1, 1) for _ in range(3)]).normalized(),
                         rnd.uniform(-angle, angle)) for c, _ in m.mapped_items()}
    pose_io.write_pose(obj, m, rot, key=False, undo_label=None)
    bpy.context.view_layer.update()
    return obj, m, retarget.Rig(obj, m)


def _apply(obj, m, rot):
    pose_io.write_pose(obj, m, rot, key=False, undo_label=None)
    bpy.context.view_layer.update()


def _ang(a, b):
    d = a.to_quaternion().conjugated() @ b.to_quaternion()
    return 2 * math.atan2(math.sqrt(d.x ** 2 + d.y ** 2 + d.z ** 2), abs(d.w))


def _flip(v):
    return Vector((-v.x, v.y, v.z))


def test_mirror_gives_mirror_image_shape():
    for build in (rigs.build_mixamo, rigs.build_ue5):
        obj, m, rig = _setup(build)
        # centre upright and unrotated, so the whole body is mirror symmetric afterwards
        _apply(obj, m, {c: Quaternion() for c in ("hips", "spine", "chest", "upper_chest", "neck", "head")})
        before, heads0 = rig.frames()
        rot = posing.mirror(rig, source="l")
        assert rot and all(c.endswith("_r") for c in rot)
        _apply(obj, m, rot)
        frames, heads = rig.frames()
        for c in frames:
            if c.endswith("_l"):
                r = c[:-2] + "_r"
                assert (heads[r] - _flip(heads[c])).length < 1e-4, (build.__name__, r)
                y_l, y_r = frames[c].col[1], frames[r].col[1]
                assert (y_r - _flip(y_l)).length < 1e-3, (build.__name__, r)
                assert _ang(frames[c], before[c]) < 1e-4    # source side untouched


def test_mirror_groups_and_direction():
    obj, m, rig = _setup()
    before, _ = rig.frames()
    rot = posing.mirror(rig, groups=("legs",), source="r")
    assert rot and set(rot) <= {c for c in m.bones if c.endswith("_l")}
    assert all(c.startswith(("upper_leg", "lower_leg", "foot", "toes")) for c in rot)


def test_mirror_twice_is_identity_on_target():
    obj, m, rig = _setup(seed=9)
    _apply(obj, m, posing.mirror(rig, source="l"))
    once, _ = rig.frames()
    _apply(obj, m, posing.mirror(rig, source="r"))   # back from the mirrored copy
    twice, _ = rig.frames()
    for c in once:
        assert _ang(once[c], twice[c]) < 1e-3, c


def test_straighten_torso_keeps_arms_and_head():
    for build in (rigs.build_mixamo, rigs.build_ue5):
        obj, m, rig = _setup(build, seed=4)
        before, _ = rig.frames()
        _apply(obj, m, posing.straighten(rig, "torso"))
        frames, _ = rig.frames()
        for c in ("spine", "chest", "upper_chest"):
            assert frames[c].col[1].angle(rig.up) < 1e-3, (build.__name__, c)
        for c in ("neck", "head", "hand_l", "hand_r", "lower_arm_l", "upper_leg_l", "foot_r", "hips"):
            assert _ang(frames[c], before[c]) < 1e-3, (build.__name__, c)


def test_straighten_neck():
    obj, m, rig = _setup(seed=6)
    before, _ = rig.frames()
    _apply(obj, m, posing.straighten(rig, "neck"))
    frames, _ = rig.frames()
    for c in ("neck", "head"):
        assert frames[c].col[1].angle(rig.up) < 1e-3, c
    for c in ("spine", "upper_chest", "hand_l"):
        assert _ang(frames[c], before[c]) < 1e-4, c


def test_operators_key_only_with_auto_key():
    obj, m, rig = _setup()
    store.store_mapping(obj, m)
    handle.register()
    try:
        assert bpy.ops.handle.mirror_pose(direction='L_TO_R') == {'FINISHED'}
        assert not (obj.animation_data and obj.animation_data.action)
        bpy.context.scene.tool_settings.use_keyframe_insert_auto = True
        assert bpy.ops.handle.straighten(part='torso') == {'FINISHED'}
        assert obj.animation_data and obj.animation_data.action
    finally:
        handle.unregister()
