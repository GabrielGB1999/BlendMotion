"""Rigify, Blender's bundled rig generator: metarig mapping and keying the generated rig."""
import bpy
from mathutils import Vector

import handle
import rigs
from handle.rig import mapper, pose_io, retarget
from handle.solver import FullBodyIK, Targets


def test_metarig_spine_names():
    rigs.reset()
    m = mapper.map_armature(rigs.build_metarig())
    want = {"hips": "spine", "spine": "spine.001", "chest": "spine.002", "upper_chest": "spine.003",
            "neck": "spine.004", "head": "spine.006", "upper_leg_l": "thigh.L"}
    assert {k: m.bone(k) for k in want} == want, mapper.format_report(m)
    assert m.is_usable


def test_generated_rig_keys_the_visible_pose():
    rigs.reset()
    obj = rigs.build_rigify()
    handle.register()
    try:
        bpy.ops.handle.detect_rig()
        pb = obj.pose.bones
        assert bpy.ops.handle.key_pose() == {'CANCELLED'}   # Rigify limbs start in IK
        assert not (obj.animation_data and obj.animation_data.action)
        for b in pb:
            if "IK_FK" in b:
                b["IK_FK"] = 1.0

        def hand():
            bpy.context.view_layer.update()
            return [(obj.matrix_world @ pb[n].head).copy() for n in ("DEF-hand.L", "DEF-foot.L")]

        def pose(z, angle):
            pb["torso"].location = (0, 0, z)
            for n, a in (("upper_arm_fk.L", angle), ("hips", angle / 2), ("chest", -angle / 2)):
                pb[n].rotation_mode = 'XYZ'
                pb[n].rotation_euler = (a, 0, 0)

        scene = bpy.context.scene
        scene.frame_set(1)
        pose(-0.3, 0.8)
        want = hand()
        assert bpy.ops.handle.key_pose() == {'FINISHED'}
        scene.frame_set(10)
        pose(0, 0)
        assert all((h - w).length > 0.2 for h, w in zip(hand(), want))
        assert bpy.ops.handle.key_pose() == {'FINISHED'}
        scene.frame_set(1)
        assert all((h - w).length < 1e-4 for h, w in zip(hand(), want))
    finally:
        handle.unregister()


def test_generated_rig_hand_drag_keeps_feet():
    rigs.reset()
    obj = rigs.build_rigify()
    m = mapper.map_armature(obj)
    want = {"hips": "torso", "spine": "spine_fk.002", "chest": "spine_fk.003"}
    assert {k: m.bone(k) for k in want} == want, mapper.format_report(m)
    pb = obj.pose.bones
    for b in pb:
        if "IK_FK" in b:
            b["IK_FK"] = 1.0
    bpy.context.view_layer.objects.active = obj
    bpy.ops.object.mode_set(mode='POSE')

    def deform():
        bpy.context.view_layer.update()
        return {n: pb[n].head.copy() for n in ("DEF-foot.L", "DEF-foot.R", "DEF-hand.L")}

    rig = retarget.Rig(obj, m)
    skel, pose = rig.read()
    before = deform()
    goal = before["DEF-hand.L"] + Vector((-0.1, -0.25, -0.2))   # bends the spine too
    out = FullBodyIK().solve(skel, pose, Targets(positions={"hand_l": goal}))
    assert out.rotations["spine"].rotation_difference(pose.rotations["spine"]).angle > 0.01
    rot, loc = rig.write(skel, out)
    pose_io.write_pose(obj, m, rot, key=False, hips_location=loc, undo_label=None)
    after = deform()
    for n in ("DEF-foot.L", "DEF-foot.R"):
        assert (after[n] - before[n]).length < 2e-3, (n, (after[n] - before[n]).length)
    assert (after["DEF-hand.L"] - goal).length < 2e-3, (after["DEF-hand.L"] - goal).length
