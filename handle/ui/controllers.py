"""Pose controllers: grab hips, head, hands or feet and the body follows (IK),
plus a root manipulator that moves and turns the whole body.

Controllers ignore locks (CLIP STUDIO behaviour); with "Plant Feet" on, the
feet stay put unless a foot is the one being moved. Arrows on the active
effector move it along one axis; its rotation uses the rings (`rings.py`).
"""
import math

import bpy
from bpy_extras import view3d_utils
from mathutils import Matrix, Vector

from ..rig import posing, retarget, store
from .drag import DragSession, PoseEdit
from .operators import _active_armature, _mapped_poll

EFFECTORS = ("hips", "head", "hand_l", "hand_r", "foot_l", "foot_r")
FEET = ("foot_l", "foot_r")
AXIS_COLORS = {"X": (0.9, 0.25, 0.25), "Y": (0.35, 0.85, 0.3), "Z": (0.3, 0.5, 1.0)}
AXES = {"X": Vector((1, 0, 0)), "Y": Vector((0, 1, 0)), "Z": Vector((0, 0, 1))}
DOT_COLOR = (1.0, 0.65, 0.1)
ROOT_COLOR = (0.85, 0.85, 0.85)


def controller_pins(obj, part):
    """What holds still while controller `part` moves: the planted feet, never the locks."""
    return set(FEET) - {part} if obj.handle_pose.plant_feet else set()


def controller_offset(skel, part):
    """Controller point in the bone's frame: middle of the head, the joint otherwise."""
    if part == "head" and "head" in skel.tip:
        return skel.tip["head"] * 0.5
    return None


def closest_on_axis(p, a, o, d):
    """Parameter t of the point p + a t closest to the ray o + d s (a unit), or None."""
    b, c = a.dot(d), d.dot(d)
    w = p - o
    den = c - b * b
    if abs(den) < 1e-9:
        return None    # axis points along the view ray
    return (b * d.dot(w) - c * a.dot(w)) / den


class RootSession(PoseEdit):
    """Move / turn the whole body about the ground point under the hips."""

    def __init__(self, obj, mapping):
        super().__init__(obj, mapping)
        up = self.rig.up
        _, heads = retarget.fk(self.skel, self.pose)
        h = heads[self.skel.order[0]]
        self.pivot = h - up * h.dot(up)          # on the armature's ground plane
        self.up = up
        self.start = obj.matrix_world @ self.pivot
        self.center = self.start
        self.axis = (obj.matrix_world.to_3x3() @ up).normalized()

    def move(self, world_point):
        inv = self.obj.matrix_world.inverted()
        delta = inv @ world_point - inv @ self.start
        self.write(posing.move_root(self.skel, self.pose, delta=delta))

    def turn(self, angle):
        self.write(posing.move_root(self.skel, self.pose, angle=angle, up=self.up, pivot=self.pivot))


def _mouse(event):
    return Vector((event.mouse_region_x, event.mouse_region_y))


class HANDLE_OT_controller_drag(bpy.types.Operator):
    bl_idname = "handle.controller_drag"
    bl_label = "Move Controller"
    bl_description = "Move this part, the body follows (locks are ignored, feet stay planted)"
    bl_options = {'REGISTER', 'UNDO', 'INTERNAL'}

    part: bpy.props.StringProperty()
    axis: bpy.props.EnumProperty(items=[('FREE', "Free", ""), ('X', "X", ""), ('Y', "Y", ""),
                                        ('Z', "Z", "")])

    @classmethod
    def poll(cls, context):
        return _mapped_poll(context)

    def _point(self, context, event):
        region, rv3d, s = context.region, context.region_data, self.session
        m = _mouse(event)
        if self.dir is None:
            return view3d_utils.region_2d_to_location_3d(region, rv3d, m, s.start)
        o = view3d_utils.region_2d_to_origin_3d(region, rv3d, m)
        d = view3d_utils.region_2d_to_vector_3d(region, rv3d, m)
        t = closest_on_axis(s.start, self.dir, o, d)
        return None if t is None else s.start + self.dir * (t - self.t0)

    def invoke(self, context, event):
        obj = _active_armature(context)
        if context.region_data is None:
            return {'CANCELLED'}
        m = store.fetch_mapping(obj)
        rig = retarget.Rig(obj, m)
        if self.part not in rig.bone:
            return {'CANCELLED'}
        skel, _ = rig.read()
        self.session = DragSession(obj, m, self.part, controller_pins(obj, self.part),
                                   obj.handle_pose.use_limits, controller_offset(skel, self.part))
        self.dir, self.t0 = None, 0.0
        if self.axis != 'FREE':
            self.dir = (obj.matrix_world.to_3x3() @ AXES[self.axis]).normalized()
            o = view3d_utils.region_2d_to_origin_3d(context.region, context.region_data, _mouse(event))
            d = view3d_utils.region_2d_to_vector_3d(context.region, context.region_data, _mouse(event))
            t = closest_on_axis(self.session.start, self.dir, o, d)
            if t is None:
                return {'CANCELLED'}
            self.t0 = t
        context.window_manager.modal_handler_add(self)
        return {'RUNNING_MODAL'}

    def modal(self, context, event):
        if event.type == 'MOUSEMOVE':
            p = self._point(context, event)
            if p is not None:
                self.session.move(p)
            context.area.tag_redraw()
        elif event.type == 'LEFTMOUSE' and event.value == 'RELEASE':
            s = self.session
            s.finish(context.scene.tool_settings.use_keyframe_insert_auto)
            bones = s.obj.data.bones
            bones.active = bones[s.rig.bone[self.part]]   # arrows and rings now on this part
            return {'FINISHED'}
        elif event.type in {'RIGHTMOUSE', 'ESC'} and event.value == 'PRESS':
            self.session.cancel()
            context.area.tag_redraw()
            return {'CANCELLED'}
        return {'RUNNING_MODAL'}


class HANDLE_OT_root_transform(bpy.types.Operator):
    bl_idname = "handle.root_transform"
    bl_label = "Move Body"
    bl_description = "Move or turn the whole body"
    bl_options = {'REGISTER', 'UNDO', 'INTERNAL'}

    mode: bpy.props.EnumProperty(items=[('MOVE', "Move", ""), ('TURN', "Turn", "")])

    @classmethod
    def poll(cls, context):
        return _mapped_poll(context)

    def _angle(self, event):
        return math.atan2(event.mouse_region_y - self.c2d.y, event.mouse_region_x - self.c2d.x)

    def invoke(self, context, event):
        obj = _active_armature(context)
        rv3d = context.region_data
        if rv3d is None:
            return {'CANCELLED'}
        self.session = RootSession(obj, store.fetch_mapping(obj))
        self.c2d = view3d_utils.location_3d_to_region_2d(context.region, rv3d, self.session.center)
        if self.c2d is None:
            return {'CANCELLED'}
        toward_viewer = rv3d.view_rotation @ Vector((0, 0, 1))
        self.sign = 1.0 if self.session.axis.dot(toward_viewer) >= 0 else -1.0
        self.prev, self.total = self._angle(event), 0.0
        context.window_manager.modal_handler_add(self)
        return {'RUNNING_MODAL'}

    def modal(self, context, event):
        s = self.session
        if event.type == 'MOUSEMOVE':
            if self.mode == 'MOVE':
                s.move(view3d_utils.region_2d_to_location_3d(
                    context.region, context.region_data, _mouse(event), s.start))
            else:
                a = self._angle(event)
                self.total += (a - self.prev + math.pi) % (2 * math.pi) - math.pi
                self.prev = a
                s.turn(self.total * self.sign)
            context.area.tag_redraw()
        elif event.type == 'LEFTMOUSE' and event.value == 'RELEASE':
            s.finish(context.scene.tool_settings.use_keyframe_insert_auto)
            return {'FINISHED'}
        elif event.type in {'RIGHTMOUSE', 'ESC'} and event.value == 'PRESS':
            s.cancel()
            context.area.tag_redraw()
            return {'CANCELLED'}
        return {'RUNNING_MODAL'}


def _active_effector(context, obj, rig):
    pb = context.active_pose_bone
    if pb is None or pb.id_data != obj:
        return None
    canon = rig.canon.get(pb.name)
    return canon if canon in EFFECTORS else None


class HANDLE_GGT_controllers(bpy.types.GizmoGroup):
    bl_idname = "HANDLE_GGT_controllers"
    bl_label = "BlendMotion Controllers"
    bl_space_type = 'VIEW_3D'
    bl_region_type = 'WINDOW'
    bl_options = {'3D', 'PERSISTENT'}

    @classmethod
    def poll(cls, context):
        obj = _active_armature(context)
        return obj is not None and obj.mode == 'POSE' and store.fetch_mapping(obj) is not None

    @classmethod
    def setup_keymap(cls, keyconfig):
        km = keyconfig.keymaps.new(name="BlendMotion Controllers", space_type='VIEW_3D',
                                   region_type='WINDOW')
        km.keymap_items.new("gizmogroup.gizmo_tweak", 'LEFTMOUSE', 'PRESS', any=True)
        return km

    def setup(self, context):
        self.dots = {}
        for c in EFFECTORS:
            # a filled dial facing the viewer (screen-sized)
            gz = self.gizmos.new("GIZMO_GT_dial_3d")
            gz.target_set_operator("handle.controller_drag").part = c
            gz.draw_options = {'FILL'}
            gz.color, gz.alpha = DOT_COLOR, 0.6
            gz.color_highlight, gz.alpha_highlight = (1.0, 0.85, 0.4), 0.9
            gz.scale_basis = 0.12
            gz.select_bias = 1.0      # wins over the rings drawn around the same joint
            self.dots[c] = gz
        self.arrows = {}
        for k, col in AXIS_COLORS.items():
            gz = self.gizmos.new("GIZMO_GT_arrow_3d")
            op = gz.target_set_operator("handle.controller_drag")
            op.axis = k
            gz.color, gz.alpha = col, 0.8
            gz.color_highlight, gz.alpha_highlight = col, 1.0
            gz.line_width = 2
            self.arrows[k] = (gz, op)
        self.root_move = self.gizmos.new("GIZMO_GT_dial_3d")
        self.root_move.target_set_operator("handle.root_transform").mode = 'MOVE'
        self.root_move.draw_options = {'FILL'}
        self.root_move.color, self.root_move.alpha = ROOT_COLOR, 0.8
        self.root_move.scale_basis = 0.2
        self.root_turn = self.gizmos.new("GIZMO_GT_dial_3d")
        self.root_turn.target_set_operator("handle.root_transform").mode = 'TURN'
        self.root_turn.color, self.root_turn.alpha = ROOT_COLOR, 0.7
        self.root_turn.line_width = 2
        self.root_turn.use_draw_scale = False

    def draw_prepare(self, context):
        obj = _active_armature(context)
        m = store.fetch_mapping(obj) if obj else None
        if m is None:
            return
        rig = retarget.Rig(obj, m)
        skel, pose = rig.read()
        frames, heads = retarget.fk(skel, pose)
        mw = obj.matrix_world
        facing = context.region_data.view_rotation.to_matrix().to_4x4() if context.region_data \
            else Matrix.Identity(4)
        for c, gz in self.dots.items():
            gz.hide = c not in heads
            if not gz.hide:
                off = controller_offset(skel, c)
                p = heads[c] + (frames[c] @ off if off is not None else Vector())
                gz.matrix_basis = Matrix.Translation(mw @ p) @ facing
        active = _active_effector(context, obj, rig)
        rot = mw.to_3x3().normalized()
        for k, (gz, op) in self.arrows.items():
            gz.hide = active is None
            if active is None:
                continue
            op.part = active
            off = controller_offset(skel, active)
            p = heads[active] + (frames[active] @ off if off is not None else Vector())
            z = (rot @ AXES[k]).normalized()
            y = z.orthogonal().normalized()
            mat = Matrix((z.cross(y) * -1, y, z)).transposed().to_4x4()   # arrow along local Z
            mat.translation = mw @ p
            gz.matrix_basis = mat
        root = skel.order[0]
        h = heads[root]
        pivot = mw @ (h - rig.up * h.dot(rig.up))
        self.root_move.matrix_basis = Matrix.Translation(pivot) @ facing
        up = (rot @ rig.up).normalized()
        y = up.orthogonal().normalized()
        r = 0.35 * mw.to_scale()[0] * max(h.dot(rig.up), 0.3)   # about a third of hips height
        mat = (Matrix((y.cross(up), y, up)).transposed() * r).to_4x4()
        mat.translation = pivot
        self.root_turn.matrix_basis = mat


classes = (HANDLE_OT_controller_drag, HANDLE_OT_root_transform, HANDLE_GGT_controllers)


def register():
    for c in classes:
        bpy.utils.register_class(c)


def unregister():
    for c in reversed(classes):
        bpy.utils.unregister_class(c)
