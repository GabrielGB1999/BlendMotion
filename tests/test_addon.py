import os
import tomllib

import bpy

import rigs

ROOT = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))


def test_manifest():
    with open(os.path.join(ROOT, "handle", "blender_manifest.toml"), "rb") as f:
        d = tomllib.load(f)
    assert d["id"] == "handle" and d["type"] == "add-on"
    assert d["blender_version_min"].startswith("5.")
    assert len(d["tagline"]) <= 64 and not d["tagline"].endswith(".")
    assert d["schema_version"] == "1.0.0"


def test_register_panel_and_operators():
    rigs.reset()
    import handle
    handle.register()
    try:
        assert hasattr(bpy.types, "HANDLE_PT_main")
        assert bpy.types.HANDLE_PT_main.bl_category == "BlendMotion"
        assert bpy.types.HANDLE_PT_main.bl_space_type == 'VIEW_3D'
        obj = rigs.build_mixamo()
        bpy.context.view_layer.objects.active = obj
        assert bpy.ops.handle.detect_rig() == {'FINISHED'}
        from handle.rig import store
        m = store.fetch_mapping(obj)
        assert m is not None and m.is_usable and m.confidence > 0.95
        assert bpy.ops.handle.key_pose() == {'FINISHED'}
        assert obj.animation_data and obj.animation_data.action
        assert bpy.ops.handle.clear_mapping() == {'FINISHED'}
        assert store.fetch_mapping(obj) is None
    finally:
        handle.unregister()
    assert not hasattr(bpy.types, "HANDLE_PT_main")


def test_key_pose_keeps_hips_location_and_reports_lost_bones():
    rigs.reset()
    import handle
    from handle.rig import store
    handle.register()
    try:
        obj = rigs.build_mixamo()
        bpy.ops.handle.detect_rig()
        hips = obj.pose.bones["mixamorig:Hips"]
        scene = bpy.context.scene
        scene.frame_set(1)
        hips.location = (0, -0.4, 0)
        assert bpy.ops.handle.key_pose() == {'FINISHED'}
        hips.location = (0, 0, 0)
        scene.frame_set(2)
        scene.frame_set(1)
        assert abs(hips.location.y + 0.4) < 1e-6
        obj.data.bones["mixamorig:LeftHand"].name = "Renamed"
        assert store.fetch_mapping(obj).missing_in(obj) == ["hand_l"]
        said = []
        op = type("Op", (), {"report": lambda self, kind, text: said.append((kind, text))})()
        from handle.ui.operators import HANDLE_OT_key_pose
        assert HANDLE_OT_key_pose.execute(op, bpy.context) == {'FINISHED'}
        assert said[0][0] == {'WARNING'} and "hand_l" in said[0][1], said
        # the panel draws the same warning
        from handle.ui.panel import HANDLE_PT_main
        from unittest.mock import MagicMock
        panel = MagicMock()
        HANDLE_PT_main.draw(panel, bpy.context)
        texts = [c.kwargs.get("text", "") for c in panel.layout.label.call_args_list]
        assert any("not found" in t for t in texts), texts
    finally:
        handle.unregister()
