"""Pose controllers: offset targets, planted feet, hips rings by IK, root move/turn."""
import math

import bpy
from mathutils import Vector

import handle
import rigs
from handle.rig import mapper, posing, retarget, store
from handle.solver import FullBodyIK, Targets
from handle.ui import controllers, drag, props, rings


def _setup(build=rigs.build_mixamo):
    rigs.reset()
    handle.register()
    obj = build()
    m = mapper.map_armature(obj)
    store.store_mapping(obj, m)
    bpy.context.view_layer.objects.active = obj
    bpy.ops.object.mode_set(mode='POSE')
    return obj, m


def _heads(obj, m):
    bpy.context.view_layer.update()
    return retarget.Rig(obj, m).frames()[1]


def test_solver_offset_target_reaches_point_inside_bone():
    obj, m = _setup()
    try:
        skel, pose = retarget.Rig(obj, m).read()
        off = skel.tip["head"] * 0.5
        f, h = retarget.fk(skel, pose)
        goal = h["head"] + f["head"] @ off + Vector((0.06, -0.08, -0.05))
        out = FullBodyIK().solve(skel, pose, Targets(positions={"head": goal}, offsets={"head": off}))
        f2, h2 = retarget.fk(skel, out)
        assert (h2["head"] + f2["head"] @ off - goal).length < 1e-3
    finally:
        handle.unregister()


def test_controller_ignores_locks_and_plants_feet():
    obj, m = _setup()
    try:
        props.set_pins(obj, {"shoulder_l", "hips"})
        assert controllers.controller_pins(obj, "hand_l") == {"foot_l", "foot_r"}
        assert controllers.controller_pins(obj, "foot_l") == {"foot_r"}
        h0 = _heads(obj, m)
        s = drag.DragSession(obj, m, "hand_l", controllers.controller_pins(obj, "hand_l"))
        goal = s.start + Vector((-0.3, -0.35, -0.3))
        s.move(goal)
        h1 = _heads(obj, m)
        assert (h1["hand_l"] - goal).length < 2e-3
        assert (h1["shoulder_l"] - h0["shoulder_l"]).length > 1e-3     # lock ignored
        for c in ("foot_l", "foot_r"):
            assert (h1[c] - h0[c]).length < 1e-3, c
        obj.handle_pose.plant_feet = False
        assert controllers.controller_pins(obj, "hips") == set()
    finally:
        handle.unregister()


def test_head_controller_drags_middle_of_head():
    obj, m = _setup()
    try:
        skel, _ = retarget.Rig(obj, m).read()
        off = controllers.controller_offset(skel, "head")
        s = drag.DragSession(obj, m, "head", controllers.controller_pins(obj, "head"), offset=off)
        pb = obj.pose.bones[m.bone("head")]
        assert (s.start - (pb.head + pb.tail) / 2).length < 1e-4
        s.move(s.start + Vector((0.1, -0.1, -0.1)))
        bpy.context.view_layer.update()
        assert ((pb.head + pb.tail) / 2 - (s.start + Vector((0.1, -0.1, -0.1)))).length < 2e-3
    finally:
        handle.unregister()


def test_hips_ring_with_planted_feet():
    obj, m = _setup()
    try:
        h0 = _heads(obj, m)
        s = rings.RingSession(obj, m, "hips", "x", plant=("foot_l", "foot_r"))
        s.turn(0.3)
        h1 = _heads(obj, m)
        f1, _ = retarget.Rig(obj, m).frames()
        for c in ("foot_l", "foot_r", "hips"):
            assert (h1[c] - h0[c]).length < 1e-3, c
        assert (h1["head"] - h0["head"]).length > 0.1       # upper body tipped
        s.cancel()
        fk = rings.RingSession(obj, m, "hips", "x")         # no plant: FK swings the legs
        fk.turn(0.3)
        assert (_heads(obj, m)["foot_l"] - h0["foot_l"]).length > 0.1
    finally:
        handle.unregister()


def test_root_move_and_turn():
    for build in (rigs.build_mixamo, rigs.build_rigify):
        obj, m = _setup(build)
        try:
            for pb in obj.pose.bones:
                if "IK_FK" in pb:
                    pb["IK_FK"] = 1.0
            h0 = _heads(obj, m)
            s = controllers.RootSession(obj, m)
            s.move(s.start + Vector((0.3, -0.2, 0.0)))
            h1 = _heads(obj, m)
            for c in ("head", "hand_l", "foot_r"):
                assert (h1[c] - h0[c] - Vector((0.3, -0.2, 0))).length < 2e-3, (build.__name__, c)
            s.cancel()
            s = controllers.RootSession(obj, m)
            s.turn(math.radians(90))
            h2 = _heads(obj, m)
            piv = s.pivot
            for c in ("head", "hand_l", "foot_r"):
                a, b = h0[c] - piv, h2[c] - piv
                assert abs(a.z - b.z) < 2e-3 and abs(a.length - b.length) < 2e-3, (build.__name__, c)
                if a.xy.length > 0.05:
                    assert abs(a.xy.angle_signed(b.xy) + math.radians(90)) < 0.01, (build.__name__, c)
        finally:
            handle.unregister()


def test_closest_on_axis():
    t = controllers.closest_on_axis(Vector((0, 0, 0)), Vector((1, 0, 0)),
                                    Vector((2, -5, 1)), Vector((0, 1, 0)))
    assert abs(t - 2) < 1e-6
    assert controllers.closest_on_axis(Vector(), Vector((0, 1, 0)), Vector((0, -5, 0)),
                                       Vector((0, 1, 0))) is None


def test_gizmo_group_polls():
    obj, m = _setup()
    try:
        assert controllers.HANDLE_GGT_controllers.poll(bpy.context)
        bpy.ops.object.mode_set(mode='OBJECT')
        assert not controllers.HANDLE_GGT_controllers.poll(bpy.context)
    finally:
        handle.unregister()
