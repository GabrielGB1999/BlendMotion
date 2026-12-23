"""Rotation rings (twist / bend / swivel): pose math, ring geometry, sessions on a rig."""
import math

import bpy
from mathutils import Vector

import handle
import rigs
from handle.rig import limits, mapper, posing, retarget, store
from handle.ui import rings


def _setup(build=rigs.build_mixamo):
    rigs.reset()
    handle.register()
    obj = build()
    m = mapper.map_armature(obj)
    store.store_mapping(obj, m)
    bpy.context.view_layer.objects.active = obj
    bpy.ops.object.mode_set(mode='POSE')
    return obj, m


def _bend_elbow(obj, m, angle=0.8):
    """Start from a bent elbow so the swivel has something to swing."""
    s = rings.RingSession(obj, m, "lower_arm_l", "x")
    s.turn(angle)
    bpy.context.view_layer.update()
    return retarget.Rig(obj, m)


def test_swivel_keeps_wrist_and_elbow_angle():
    obj, m = _setup()
    try:
        skel, pose = _bend_elbow(obj, m).read()
        f0, h0 = retarget.fk(skel, pose)
        out = posing.swivel(skel, pose, "lower_arm_l", 0.7)
        f1, h1 = retarget.fk(skel, out)
        assert (h1["hand_l"] - h0["hand_l"]).length < 1e-5
        bend = lambda f: f["upper_arm_l"].col[1].angle(f["lower_arm_l"].col[1])
        assert abs(bend(f1) - bend(f0)) < 1e-4
        assert (h1["lower_arm_l"] - h0["lower_arm_l"]).length > 0.05   # the elbow moved
        axis = (h0["hand_l"] - h0["upper_arm_l"]).normalized()
        dist = lambda p: ((p - h0["upper_arm_l"]) - axis * axis.dot(p - h0["upper_arm_l"])).length
        assert abs(dist(h1["lower_arm_l"]) - dist(h0["lower_arm_l"])) < 1e-5   # on a circle
        q = f1["hand_l"].to_quaternion().conjugated() @ f0["hand_l"].to_quaternion()
        assert 2 * math.atan2(math.sqrt(q.x ** 2 + q.y ** 2 + q.z ** 2), abs(q.w)) < 1e-4
    finally:
        handle.unregister()


def test_ring_angle_matches_bone_motion():
    """Turning the x / z ring by t moves the bone to angle t on that ring (arcs line up)."""
    obj, m = _setup()
    try:
        rig = retarget.Rig(obj, m)
        skel, pose = rig.read()
        for part, kind, t in (("upper_arm_l", "x", 0.6), ("upper_arm_l", "z", -0.5),
                              ("upper_leg_r", "x", 0.4), ("lower_arm_l", "x", 1.0)):
            c, a, u, r, zero = rings.ring_space(rig, skel, pose, part, kind)
            out = posing.set_angle(pose, part, kind, t, use_limits=False)
            f, _ = retarget.fk(skel, out)
            want = u * math.cos(zero + t) + a.cross(u) * math.sin(zero + t)
            assert (f[part].col[1] - want).length < 1e-4, (part, kind)
    finally:
        handle.unregister()


def test_twist_ring_session_and_keys():
    obj, m = _setup()
    try:
        rig = retarget.Rig(obj, m)
        before, heads = rig.frames()
        s = rings.RingSession(obj, m, "lower_arm_l", "twist")
        for k in range(1, 4):
            s.turn(0.2 * k)
        bpy.context.view_layer.update()
        after, heads2 = rig.frames()
        t, _, _ = limits.decompose(retarget.Rig(obj, m).read()[1].rotations["lower_arm_l"])
        assert abs(t - 0.6) < 1e-3, t
        assert after["lower_arm_l"].col[1].angle(before["lower_arm_l"].col[1]) < 1e-3  # spins in place
        assert (heads2["hand_l"] - heads["hand_l"]).length < 1e-4
        assert s.finish(key=True) == 1
    finally:
        handle.unregister()


def test_bend_ring_respects_limits_and_cancel():
    obj, m = _setup()
    try:
        s = rings.RingSession(obj, m, "lower_arm_l", "x", use_limits=True)
        s.turn(-1.0)     # elbow backwards: not allowed
        bpy.context.view_layer.update()
        _, x, _ = limits.decompose(retarget.Rig(obj, m).read()[1].rotations["lower_arm_l"])
        assert abs(x) < 1e-4, x
        s.turn(1.2)
        s.cancel()
        bpy.context.view_layer.update()
        _, x, _ = limits.decompose(retarget.Rig(obj, m).read()[1].rotations["lower_arm_l"])
        assert abs(x) < 1e-4
    finally:
        handle.unregister()


def test_swivel_session_on_rig():
    for build in (rigs.build_mixamo, rigs.build_ue5):
        obj, m = _setup(build)
        try:
            rig = _bend_elbow(obj, m)
            _, h0 = rig.frames()
            s = rings.RingSession(obj, m, "lower_arm_l", "swivel")
            s.turn(0.9)
            bpy.context.view_layer.update()
            _, h1 = rig.frames()
            assert (h1["hand_l"] - h0["hand_l"]).length < 1e-3, build.__name__
            assert (h1["lower_arm_l"] - h0["lower_arm_l"]).length > 0.05
        finally:
            handle.unregister()


def test_gizmo_group_polls_on_active_mapped_bone():
    obj, m = _setup()
    try:
        assert not rings.HANDLE_GGT_rings.poll(bpy.context) or bpy.context.active_pose_bone
        obj.data.bones.active = obj.data.bones[m.bone("lower_arm_l")]
        assert rings.active_part(bpy.context)[2] == "lower_arm_l"
        assert rings.HANDLE_GGT_rings.poll(bpy.context)
        arcs = rings.limit_arcs(bpy.context)
        assert len(arcs) == 3 and all(len(p) == 33 for _, p in arcs)
        obj.handle_pose.use_limits = False
        assert rings.limit_arcs(bpy.context) == []
    finally:
        handle.unregister()
