"""Rigify, Blender's bundled rig generator: metarig mapping and keying the generated rig."""
import bpy

import handle
import rigs
from handle.rig import mapper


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
            return (obj.matrix_world @ pb["DEF-hand.L"].head).copy()

        def pose(z, angle):
            pb["torso"].location = (0, 0, z)
            arm = pb["upper_arm_fk.L"]
            arm.rotation_mode = 'XYZ'
            arm.rotation_euler = (angle, 0, 0)

        scene = bpy.context.scene
        scene.frame_set(1)
        pose(-0.3, 0.8)
        want = hand()
        assert bpy.ops.handle.key_pose() == {'FINISHED'}
        scene.frame_set(10)
        pose(0, 0)
        assert (hand() - want).length > 0.2
        assert bpy.ops.handle.key_pose() == {'FINISHED'}
        scene.frame_set(1)
        assert (hand() - want).length < 1e-4
    finally:
        handle.unregister()
