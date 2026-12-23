"""Drag a body part and the body follows: modal tool, pins and their overlay."""
import bpy
import gpu
from bpy_extras import view3d_utils
from gpu_extras.batch import batch_for_shader
from mathutils import Vector

from ..rig import canonical as C
from ..rig import pose_io, retarget, store
from ..solver import FullBodyIK, Targets
from . import props
from .operators import _active_armature, _mapped_poll

PICK_RADIUS = 25          # pixels, scaled by the UI scale
PIN_COLOR = (0.2, 0.55, 1.0, 1.0)


class PoseEdit:
    """An interactive edit of a mapped rig: remembers the start pose, writes unkeyed
    while it runs, then cancels back or finishes (keying only what changed)."""

    def __init__(self, obj, mapping):
        self.obj, self.mapping = obj, mapping
        bpy.context.view_layer.update()   # read the pose as it is now, not a stale evaluation
        self.rig = retarget.Rig(obj, mapping)
        self.skel, self.pose = self.rig.read()
        pbs = obj.pose.bones
        self.initial = {c: pose_io.get_rotation(pbs[n]) for c, n in self.rig.bone.items()}
        hips = self.rig.bone.get("hips")
        self.initial_loc = pbs[hips].location.copy() if hips else None
        self.rot, self.loc = None, None

    def write(self, pose, names=None):
        """Show `pose`; with `names`, only those bones are written (children follow)."""
        frames, heads = retarget.fk(self.skel, pose)
        if names is None:
            self.rot = self.rig.local_rotations(frames)
            self.loc = self.rig.hips_location(heads[self.skel.order[0]])
        else:
            self.rot = self.rig.local_rotations({c: frames[c] for c in names if c in frames})
        pose_io.write_pose(self.obj, self.mapping, self.rot, key=False,
                           hips_location=self.loc, undo_label=None)

    def cancel(self):
        pose_io.write_pose(self.obj, self.mapping, self.initial, key=False,
                           hips_location=self.initial_loc, undo_label=None)
        self.rot = None

    def finish(self, key: bool) -> int:
        """Keep the pose; key the bones that changed when `key`. Returns bones keyed."""
        if not (key and self.rot):
            return 0
        changed = {c: q for c, q in self.rot.items()
                   if self.initial[c].rotation_difference(q).angle > 1e-5}
        loc = self.loc
        if loc is not None and self.initial_loc is not None and (loc - self.initial_loc).length < 1e-6:
            loc = None
        return pose_io.write_pose(self.obj, self.mapping, changed, key=True,
                                  hips_location=loc, undo_label=None)


class DragSession(PoseEdit):
    """One drag of one canonical bone's head. Every move solves from the pose at
    the start, so nothing drifts; pins hold the world pose they had at the start."""

    def __init__(self, obj, mapping, part, pins=(), use_limits=True, offset=None):
        super().__init__(obj, mapping)
        self.part = part
        self.targets = Targets(pins=set(pins) & set(self.skel.order), use_limits=use_limits)
        if offset is not None:   # drag a point fixed in the bone (e.g. middle of the head)
            self.targets.offsets = {part: offset}
        self.solver = FullBodyIK()
        frames, heads = retarget.fk(self.skel, self.pose)
        p = heads[part] + (frames[part] @ offset if offset is not None else Vector())
        self.start = obj.matrix_world @ p   # world point being dragged

    def move(self, world_point: Vector):
        self.targets.positions = {self.part: self.obj.matrix_world.inverted() @ world_point}
        self.write(self.solver.solve(self.skel, self.pose, self.targets))


def _seg_dist(p, a, b) -> float:
    ab = b - a
    t = 0.0 if ab.length_squared < 1e-12 else max(0.0, min(1.0, (p - a).dot(ab) / ab.length_squared))
    return (p - (a + ab * t)).length


def nearest_part(segments, mouse, radius):
    """segments: canonical -> (head_2d, tail_2d) or None if off screen. Nearest within radius.

    A click near a joint picks the bone that starts there (its head is what gets
    dragged or locked), not the one that ends there."""
    best, best_d = None, radius * 0.4
    for c, seg in segments.items():
        if seg is not None and seg[0] is not None and (mouse - seg[0]).length < best_d:
            best, best_d = c, (mouse - seg[0]).length
    if best is not None:
        return best
    best_d = radius
    for c, seg in segments.items():
        if seg is None or None in seg:
            continue
        d = _seg_dist(mouse, *seg)
        if d < best_d:
            best, best_d = c, d
    return best


def _window(context):
    area = context.area
    region = next((r for r in area.regions if r.type == 'WINDOW'), None)
    return region, area.spaces.active.region_3d


def pick(context, obj, mapping, event):
    region, rv3d = _window(context)
    mouse = Vector((event.mouse_x - region.x, event.mouse_y - region.y))
    mw, pbs = obj.matrix_world, obj.pose.bones
    segs = {}
    for c in C.CORE_NAMES:
        pb = pbs.get(mapping.bone(c) or "")
        if pb is not None:
            segs[c] = tuple(view3d_utils.location_3d_to_region_2d(region, rv3d, mw @ p)
                            for p in (pb.head, pb.tail))
    return nearest_part(segs, mouse, PICK_RADIUS * context.preferences.view.ui_scale)


class HANDLE_OT_drag_pose(bpy.types.Operator):
    bl_idname = "handle.drag_pose"
    bl_label = "Drag Pose"
    bl_description = ("Drag a body part and the body follows. Right-click a part to lock it, "
                      "right-click empty space to release all, Esc to exit")
    bl_options = {'REGISTER'}   # every drag pushes its own undo step

    @classmethod
    def poll(cls, context):
        return context.area is not None and context.area.type == 'VIEW_3D' and _mapped_poll(context)

    def invoke(self, context, event):
        self.obj = _active_armature(context)
        limbs = pose_io.ik_limbs(self.obj)
        if limbs:
            self.report({'WARNING'}, "Switch these limbs to FK first: " + ", ".join(limbs))
            return {'CANCELLED'}
        self.session = None
        context.window_manager.modal_handler_add(self)
        context.area.header_text_set("Drag a part: LMB  |  Lock/unlock: RMB on part  |  "
                                     "Release all: RMB on empty  |  Exit: Esc")
        return {'RUNNING_MODAL'}

    def _end(self, context):
        context.area.header_text_set(None)
        context.area.tag_redraw()

    def modal(self, context, event):
        obj, s = self.obj, self.session
        if event.type == 'MOUSEMOVE' and s is not None:
            region, rv3d = _window(context)
            mouse = (event.mouse_x - region.x, event.mouse_y - region.y)
            s.move(view3d_utils.region_2d_to_location_3d(region, rv3d, mouse, s.start))
            return {'RUNNING_MODAL'}
        if event.type == 'LEFTMOUSE':
            if event.value == 'PRESS' and s is None:
                m = store.fetch_mapping(obj)
                part = pick(context, obj, m, event)
                if part is None:
                    return {'PASS_THROUGH'}
                self.session = DragSession(obj, m, part, props.get_pins(obj),
                                           obj.handle_pose.use_limits)
                return {'RUNNING_MODAL'}
            if event.value == 'RELEASE' and s is not None:
                s.finish(context.scene.tool_settings.use_keyframe_insert_auto)
                self.session = None
                bpy.ops.ed.undo_push(message="BlendMotion: drag")
                return {'RUNNING_MODAL'}
        if event.type == 'RIGHTMOUSE' and event.value == 'PRESS':
            if s is not None:
                s.cancel()
                self.session = None
            else:
                part = pick(context, obj, store.fetch_mapping(obj), event)
                if part is None:
                    props.set_pins(obj, ())
                else:
                    props.toggle_pin(obj, part)
            context.area.tag_redraw()
            return {'RUNNING_MODAL'}
        if event.type in {'ESC', 'RET'} and event.value == 'PRESS':
            if s is not None:
                s.cancel()
                self.session = None
                return {'RUNNING_MODAL'}
            self._end(context)
            return {'FINISHED'}
        return {'PASS_THROUGH'}   # view navigation etc.


class HANDLE_OT_pin_selected(bpy.types.Operator):
    bl_idname = "handle.pin_selected"
    bl_label = "Lock Selected"
    bl_description = "Lock or release the selected bones: locked parts hold still while dragging"
    bl_options = {'REGISTER', 'UNDO'}

    lock: bpy.props.BoolProperty(name="Lock", default=True)

    @classmethod
    def poll(cls, context):
        return _mapped_poll(context) and bool(context.selected_pose_bones)

    def execute(self, context):
        obj = _active_armature(context)
        canon = {n: c for c, n in store.fetch_mapping(obj).mapped_items()}
        sel = {canon[pb.name] for pb in context.selected_pose_bones
               if pb.id_data == obj and pb.name in canon}
        pins = props.get_pins(obj)
        props.set_pins(obj, (pins | sel) if self.lock else (pins - sel))
        return {'FINISHED'}


class HANDLE_OT_release_pins(bpy.types.Operator):
    bl_idname = "handle.release_pins"
    bl_label = "Release All"
    bl_description = "Release every locked part (the hips then hold still)"
    bl_options = {'REGISTER', 'UNDO'}

    @classmethod
    def poll(cls, context):
        obj = _active_armature(context)
        return obj is not None and len(obj.handle_pose.pins) > 0

    def execute(self, context):
        props.set_pins(_active_armature(context), ())
        return {'FINISHED'}


def pin_points():
    """World positions of every pinned joint of visible mapped armatures."""
    pts = []
    for obj in bpy.context.visible_objects:
        if obj.type != 'ARMATURE' or not obj.handle_pose.pins:
            continue
        m = store.fetch_mapping(obj)
        if m is None:
            continue
        for p in obj.handle_pose.pins:
            pb = obj.pose.bones.get(m.bone(p.name) or "")
            if pb is not None:
                pts.append(obj.matrix_world @ pb.head)
    return pts


def _draw():
    pts = pin_points()
    if not pts:
        return
    shader = gpu.shader.from_builtin('UNIFORM_COLOR')
    batch = batch_for_shader(shader, 'POINTS', {"pos": pts})
    gpu.state.point_size_set(10)      # square points: the "locked" marker
    gpu.state.depth_test_set('NONE')
    shader.uniform_float("color", PIN_COLOR)
    batch.draw(shader)
    gpu.state.point_size_set(1)


classes = (HANDLE_OT_drag_pose, HANDLE_OT_pin_selected, HANDLE_OT_release_pins)
_handle = None


def register():
    global _handle
    for c in classes:
        bpy.utils.register_class(c)
    if not bpy.app.background:
        _handle = bpy.types.SpaceView3D.draw_handler_add(_draw, (), 'WINDOW', 'POST_VIEW')


def unregister():
    global _handle
    if _handle is not None:
        bpy.types.SpaceView3D.draw_handler_remove(_handle, 'WINDOW')
        _handle = None
    for c in reversed(classes):
        bpy.utils.unregister_class(c)
