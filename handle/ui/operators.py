import bpy
from bpy_extras.io_utils import ImportHelper
from mathutils import Vector

from ..rig import canonical, clip_studio, mapper, pose_io, posing, retarget, store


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


class HANDLE_OT_import_clip_pose(bpy.types.Operator, ImportHelper):
    bl_idname = "handle.import_clip_pose"
    bl_label = "Import CLIP STUDIO Pose"
    bl_description = "Pose the active rig from a CLIP STUDIO pose material (.pose / .pep)"
    bl_options = {'REGISTER', 'UNDO'}

    filename_ext = ".pose"
    filter_glob: bpy.props.StringProperty(default="*.pose;*.pep", options={'HIDDEN'})
    scope: bpy.props.EnumProperty(
        name="Apply", items=(('FULL', "Full Body", ""), ('HANDS', "Hands Only", ""),
                             ('LEFT_HAND', "Left Hand", ""), ('RIGHT_HAND', "Right Hand", "")))
    keep_root: bpy.props.BoolProperty(
        name="Keep Placement", default=False,
        description="Also take the figure's position and turn in the CLIP STUDIO scene")
    insert_keys: bpy.props.BoolProperty(name="Insert Keys", default=True,
                                        description="Key the pose at the current frame")

    @classmethod
    def poll(cls, context):
        return _mapped_poll(context)

    def execute(self, context):
        obj = _active_armature(context)
        m = store.fetch_mapping(obj)
        limbs = pose_io.ik_limbs(obj)
        if limbs:
            self.report({'WARNING'}, "Switch these limbs to FK first: " + ", ".join(limbs))
            return {'CANCELLED'}
        try:
            with open(self.filepath, "rb") as f:
                nodes = clip_studio.parse(clip_studio.unpack(f.read()))
        except (OSError, ValueError, UnicodeDecodeError) as e:
            self.report({'ERROR'}, f"Cannot read pose: {e}")
            return {'CANCELLED'}
        frames = clip_studio.world_frames(nodes, self.keep_root)
        if not frames:
            self.report({'ERROR'}, "No known bones in this pose file")
            return {'CANCELLED'}
        rot, loc, done = import_frames(obj, m, frames, self.scope)
        n = pose_io.write_pose(obj, m, rot, key=self.insert_keys, hips_location=loc, undo_label=None)
        notes = []
        unknown = clip_studio.unknown_names(nodes)
        if unknown:
            notes.append("unknown bones in file: " + ", ".join(unknown[:6]))
        missing = sorted(c for c in frames if m.bone(c) is None
                         and posing.SCOPES[self.scope](canonical.BY_NAME[c]))
        if missing:
            notes.append(f"{len(missing)} not on this rig")
        self.report({'WARNING'} if notes else {'INFO'},
                    f"Posed {n} bones" + (" (" + "; ".join(notes) + ")" if notes else ""))
        return {'FINISHED'}


def import_frames(obj, mapping, frames, scope="FULL"):
    """Retarget `clip_studio.world_frames` onto a rig: (local rotations, hips location, bones)."""
    rig = retarget.Rig(obj, mapping)
    skel, _ = rig.read()
    root = None
    hips = frames.get("hips")
    src_leg, dst_leg = clip_studio.leg_length(frames), posing.leg_length(skel)
    if scope == 'FULL' and hips is not None and src_leg and dst_leg:
        root = rig.to_arm @ (Vector(hips.pos) * (dst_leg / src_leg))   # hips height scaled
    return posing.apply_frames(rig, posing.source_frames(rig, frames), scope, root)


def _menu_import(self, context):
    self.layout.operator(HANDLE_OT_import_clip_pose.bl_idname, text="CLIP STUDIO Pose (.pose)")


classes = (HANDLE_OT_detect_rig, HANDLE_OT_clear_mapping, HANDLE_OT_key_pose,
           HANDLE_OT_mirror_pose, HANDLE_OT_straighten, HANDLE_OT_import_clip_pose)


def register():
    for c in classes:
        bpy.utils.register_class(c)
    bpy.types.TOPBAR_MT_file_import.append(_menu_import)


def unregister():
    bpy.types.TOPBAR_MT_file_import.remove(_menu_import)
    for c in reversed(classes):
        bpy.utils.unregister_class(c)
