"""Drag session (what the modal tool runs), picking, and the lock operators."""
import math

import bpy
from mathutils import Euler, Vector

import handle
import rigs
from handle.rig import mapper, store
from handle.ui import drag, props


def _setup():
    rigs.reset()
    handle.register()
    obj = rigs.build_mixamo()
    obj.location = (1.0, 2.0, 0.0)
    obj.rotation_euler = Euler((0, 0, math.radians(35)))   # world <-> armature space matters
    bpy.context.view_layer.update()
    m = mapper.map_armature(obj)
    store.store_mapping(obj, m)
    bpy.context.view_layer.objects.active = obj
    bpy.ops.object.mode_set(mode='POSE')
    return obj, m


def _head(obj, m, c):
    return obj.matrix_world @ obj.pose.bones[m.bone(c)].head


def _fcurves(obj):
    ad = obj.animation_data
    if ad is None or ad.action is None:
        return []
    return [fc for layer in ad.action.layers for strip in layer.strips
            for cb in strip.channelbags for fc in cb.fcurves]


def test_drag_hand_follows_mouse_with_pins():
    obj, m = _setup()
    try:
        props.set_pins(obj, {"shoulder_l"})
        hand_r, shoulder = _head(obj, m, "hand_r"), _head(obj, m, "shoulder_l")
        s = drag.DragSession(obj, m, "hand_r", props.get_pins(obj))
        for k in range(1, 6):   # several mouse moves, each from the start pose
            # toward the body in the rig's own space: the arm starts fully stretched
            goal = s.start + obj.matrix_world.to_3x3() @ (Vector((0.15, -0.2, 0.1)) * k / 5)
            s.move(goal)
        bpy.context.view_layer.update()
        assert (_head(obj, m, "hand_r") - goal).length < 2e-3, (_head(obj, m, "hand_r") - goal).length
        assert (_head(obj, m, "shoulder_l") - shoulder).length < 1e-3
        assert s.finish(key=False) == 0 and not _fcurves(obj)
        assert (hand_r - goal).length > 0.1
    finally:
        handle.unregister()


def test_finish_keys_only_changed_bones_and_cancel_restores():
    obj, m = _setup()
    try:
        s = drag.DragSession(obj, m, "foot_l")
        s.move(s.start + Vector((0.0, -0.2, 0.15)))
        n = s.finish(key=True)
        keyed = {fc.group.name for fc in _fcurves(obj)}
        assert 0 < n < len(m.bones), n
        assert m.bone("hand_r") not in keyed and m.bone("lower_leg_l") in keyed

        start = {pb.name: pb.matrix.copy() for pb in obj.pose.bones}
        s = drag.DragSession(obj, m, "hand_l")
        s.move(s.start + Vector((0.0, -0.3, -0.3)))
        s.cancel()
        bpy.context.view_layer.update()
        for pb in obj.pose.bones:
            assert all(abs(a - b) < 1e-5 for ra, rb in zip(pb.matrix, start[pb.name])
                       for a, b in zip(ra, rb)), pb.name
    finally:
        handle.unregister()


def test_nearest_part():
    segs = {"hand_l": (Vector((100, 100)), Vector((140, 100))),
            "lower_arm_l": (Vector((40, 100)), Vector((100, 100))),
            "head": None}
    assert drag.nearest_part(segs, Vector((120, 108)), 25) == "hand_l"
    assert drag.nearest_part(segs, Vector((60, 90)), 25) == "lower_arm_l"
    assert drag.nearest_part(segs, Vector((60, 200)), 25) is None
    assert drag.nearest_part(segs, Vector((101, 102)), 25) == "hand_l"   # joint: bone starting there


def test_lock_and_release_operators():
    obj, m = _setup()
    try:
        for b in obj.pose.bones:
            b.select = b.name in (m.bone("hand_l"), m.bone("foot_r"))
        assert bpy.ops.handle.pin_selected(lock=True) == {'FINISHED'}
        assert props.get_pins(obj) == {"hand_l", "foot_r"}
        for b in obj.pose.bones:
            b.select = b.name == m.bone("foot_r")
        assert bpy.ops.handle.pin_selected(lock=False) == {'FINISHED'}
        assert props.get_pins(obj) == {"hand_l"}
        assert len(drag.pin_points()) == 1
        props.toggle_pin(obj, "head")
        assert props.get_pins(obj) == {"hand_l", "head"}
        assert bpy.ops.handle.release_pins() == {'FINISHED'}
        assert props.get_pins(obj) == set()
    finally:
        handle.unregister()
