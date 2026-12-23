import bpy

from ..rig import mapper, pose_io, posing, retarget, store


def _active_armature(context):
    obj = context.active_object
    if obj is not None and obj.type == 'ARMATURE':
        return obj
    for o in context.selected_objects:
        if o.type == 'ARMATURE':
            return o
    return None


class HANDLE_OT_detect_rig(bpy.types.Operator):
    bl_idname = "handle.detect_rig"
    bl_label = "Detect Rig"
    bl_description = "Map the active armature's bones to the canonical humanoid (no renaming)"
    bl_options = {'REGISTER', 'UNDO'}

    @classmethod
    def poll(cls, context):
        return _active_armature(context) is not None

    def execute(self, context):
        obj = _active_armature(context)
        old = store.fetch_mapping(obj)
        overrides = ({k: v.bone for k, v in old.bones.items() if v.method == "manual"}
                     if old else None)
        m = mapper.map_armature(obj, overrides)
        store.store_mapping(obj, m)
        self.report({'INFO'}, f"Mapped {len(m.bones)} bones, confidence {m.confidence:.2f}")
        return {'FINISHED'}


class HANDLE_OT_clear_mapping(bpy.types.Operator):
    bl_idname = "handle.clear_mapping"
    bl_label = "Clear Mapping"
    bl_options = {'REGISTER', 'UNDO'}

    @classmethod
    def poll(cls, context):
        obj = _active_armature(context)
        return obj is not None and store.fetch_mapping(obj) is not None

    def execute(self, context):
        store.clear_mapping(_active_armature(context))
        return {'FINISHED'}


class HANDLE_OT_key_pose(bpy.types.Operator):
    bl_idname = "handle.key_pose"
    bl_label = "Key Current Pose"
    bl_description = "Key the rotation of all mapped bones, and the body position, at the current frame"
    bl_options = {'REGISTER', 'UNDO'}

    @classmethod
    def poll(cls, context):
        obj = _active_armature(context)
        return obj is not None and store.fetch_mapping(obj) is not None

    def execute(self, context):
        obj = _active_armature(context)
        m = store.fetch_mapping(obj)
        limbs = pose_io.ik_limbs(obj)
        if limbs:
            self.report({'WARNING'}, "Nothing keyed. Switch these limbs to FK first: " + ", ".join(limbs))
            return {'CANCELLED'}
        snap = pose_io.read_pose(obj, m)
        n = pose_io.write_pose(obj, m, snap.rotations, hips_location=snap.hips_location,
                               undo_label=None)  # operator owns the undo step
        pbs = obj.pose.bones
        if "torso" in pbs:  # Rigify torso controls the mapping leaves out (torso: older mappings)
            for pb in (pbs.get(n) for n in ("torso", "hips", "chest")):
                if pb is None:
                    continue
                pb.keyframe_insert("location", group=pb.name)
                path = pose_io.set_rotation(pb, pose_io.get_rotation(pb))
                pb.keyframe_insert(path, group=pb.name)
        gone = m.missing_in(obj)
        if gone:
            self.report({'WARNING'}, f"Keyed {n} bones. Not found, re-detect the rig: " + ", ".join(gone))
        else:
            self.report({'INFO'}, f"Keyed {n} bones")
        return {'FINISHED'}


def _mapped_poll(context):
    obj = _active_armature(context)
    return obj is not None and store.fetch_mapping(obj) is not None


def _apply(op, context, edit):
    """Run a `posing` edit on the active rig; key it when auto-keying is on."""
    obj = _active_armature(context)
    m = store.fetch_mapping(obj)
    limbs = pose_io.ik_limbs(obj)
    if limbs:
        op.report({'WARNING'}, "Switch these limbs to FK first: " + ", ".join(limbs))
        return {'CANCELLED'}
    rot = edit(retarget.Rig(obj, m))
    key = context.scene.tool_settings.use_keyframe_insert_auto
    n = pose_io.write_pose(obj, m, rot, key=key, undo_label=None)
    op.report({'INFO'}, f"{'Keyed' if key else 'Posed'} {n} bones")
    return {'FINISHED'}


class HANDLE_OT_mirror_pose(bpy.types.Operator):
    bl_idname = "handle.mirror_pose"
    bl_label = "Mirror Pose"
    bl_description = "Copy one side of the pose onto the other, mirrored (any bone naming)"
    bl_options = {'REGISTER', 'UNDO'}

    direction: bpy.props.EnumProperty(
        name="Direction", items=(('L_TO_R', "Left to Right", ""), ('R_TO_L', "Right to Left", "")))
    arms: bpy.props.BoolProperty(name="Arms", default=True)
    hands: bpy.props.BoolProperty(name="Hands", default=True)
    legs: bpy.props.BoolProperty(name="Legs", default=True)

    @classmethod
    def poll(cls, context):
        return _mapped_poll(context)

    def execute(self, context):
        groups = [g for g in ("arms", "hands", "legs") if getattr(self, g)]
        src = "l" if self.direction == 'L_TO_R' else "r"
        return _apply(self, context, lambda rig: posing.mirror(rig, groups, src))


class HANDLE_OT_straighten(bpy.types.Operator):
    bl_idname = "handle.straighten"
    bl_label = "Straighten"
    bl_description = "Set the spine or the neck upright, keeping the rest of the pose"
    bl_options = {'REGISTER', 'UNDO'}

    part: bpy.props.EnumProperty(
        name="Part", items=(('torso', "Torso", "Spine upright, arms and head keep their direction"),
                            ('neck', "Neck", "Neck and head upright")))

    @classmethod
    def poll(cls, context):
        return _mapped_poll(context)

    def execute(self, context):
        return _apply(self, context, lambda rig: posing.straighten(rig, self.part))


classes = (HANDLE_OT_detect_rig, HANDLE_OT_clear_mapping, HANDLE_OT_key_pose,
           HANDLE_OT_mirror_pose, HANDLE_OT_straighten)


def register():
    for c in classes:
        bpy.utils.register_class(c)


def unregister():
    for c in reversed(classes):
        bpy.utils.unregister_class(c)
