"""Rotation rings on the active bone: twist / bend x / bend z, plus the elbow/knee swivel.

The rings sit on the bone's canonical frame (see `retarget`), so each ring
changes exactly one component that `limits` constrains, and the allowed range
can be drawn as an arc on the ring. Each ring runs `handle.ring_rotate`, a
small modal operator: rotating the mouse around the ring turns the bone.
"""
import math

import bpy
import gpu
from bpy_extras import view3d_utils
from gpu_extras.batch import batch_for_shader
from mathutils import Matrix, Vector

from ..rig import canonical as C
from ..rig import limits, posing, retarget, store
from ..solver import FullBodyIK, Targets
from .drag import PoseEdit
from .operators import _active_armature

KINDS = ("twist", "x", "z", "swivel")
COLORS = {"twist": (0.9, 0.25, 0.25), "x": (0.35, 0.85, 0.3), "z": (0.3, 0.5, 1.0),
          "swivel": (0.95, 0.8, 0.2)}
SWIVEL_PARTS = {"lower_arm", "lower_leg"}


def active_part(context):
    """(object, mapping, canonical name) of the active pose bone, or None."""
    obj = _active_armature(context)
    if obj is None or obj.mode != 'POSE':
        return None
    pb = context.active_pose_bone
    m = store.fetch_mapping(obj)
    if pb is None or m is None or pb.id_data != obj:
        return None
    canon = next((c for c, n in m.mapped_items() if n == pb.name), None)
    return (obj, m, canon) if canon else None


def ring_space(rig, skel, pose, part, kind):
    """(center, axis, zero direction, radius, zero angle) of a ring, armature space.

    A point at angle t on the ring is center + r (u cos t + (axis × u) sin t);
    rotating the bone by +t about axis moves it from angle 0 to t. `zero` is the
    ring angle where the joint component is 0 (the limit arc is drawn from it).
    """
    frames, heads = retarget.fk(skel, pose)
    f, head = frames[part], heads[part]
    size = max(skel.tip[part].length if part in skel.tip else 0.1, 0.08)
    if kind == "swivel":
        upper, lower, end = posing.limb(part)
        a = (heads[end] - heads[upper]).normalized()
        c = heads[upper] + a * a.dot(head - heads[upper])
        u = head - c
        r = u.length
        u = u.normalized() if r > 1e-6 else f.col[2]
        return c, a, u, max(r, 0.05), 0.0
    if kind == "twist":
        twist = limits.decompose(pose.rotations[part])[0]
        return head, f.col[1], f.col[2], 0.35 * size, -twist
    p = skel.parent[part]
    neutral = skel.link[part] if p is None else frames[p] @ skel.link[part]   # joint at zero
    axis = neutral.col[0] if kind == "x" else neutral.col[2]
    return head, axis, neutral.col[1], 0.6 * size, 0.0


class RingSession(PoseEdit):
    """Turn one ring of one bone; `turn(angle)` is the total angle since the start."""

    def __init__(self, obj, mapping, part, kind, use_limits=True, plant=()):
        """`plant`: bones held in place when the hips turn (feet), solved by IK;
        without it the hips ring swings the whole body (FK)."""
        super().__init__(obj, mapping)
        self.part, self.kind, self.use_limits = part, kind, use_limits
        root = self.skel.order[0]
        self.plant = set(plant) & set(self.skel.order) if part == root and kind != "swivel" else set()
        self.start_vals = limits.decompose(self.pose.rotations[part])
        c, a, _, _, _ = ring_space(self.rig, self.skel, self.pose, part, kind)
        mw = obj.matrix_world
        self.center = mw @ c
        self.axis = (mw.to_3x3() @ a).normalized()

    def turn(self, angle: float):
        if self.kind == "swivel":
            self.write(posing.swivel(self.skel, self.pose, self.part, angle), posing.limb(self.part))
            return
        i = posing.AXES[self.kind]
        pose = posing.set_angle(self.pose, self.part, self.kind, self.start_vals[i] + angle,
                                self.use_limits, self.start_vals)
        if self.plant:
            frames, heads = retarget.fk(self.skel, pose)
            t = Targets(positions={self.part: heads[self.part]},
                        rotations={self.part: frames[self.part]},
                        pins=self.plant, use_limits=self.use_limits)
            self.write(FullBodyIK().solve(self.skel, self.pose, t))
            return
        self.write(pose, [self.part])


class HANDLE_OT_ring_rotate(bpy.types.Operator):
    bl_idname = "handle.ring_rotate"
    bl_label = "Rotate Ring"
    bl_description = "Turn the active bone around this ring (Esc / right-click cancels)"
    bl_options = {'REGISTER', 'UNDO', 'INTERNAL'}

    kind: bpy.props.EnumProperty(items=[(k, k.title(), "") for k in KINDS])

    def _angle(self, event):
        return math.atan2(event.mouse_region_y - self.c2d.y, event.mouse_region_x - self.c2d.x)

    def invoke(self, context, event):
        found = active_part(context)
        if found is None or context.region_data is None:
            return {'CANCELLED'}
        obj, m, part = found
        s = obj.handle_pose
        self.session = RingSession(obj, m, part, self.kind, s.use_limits,
                                   plant=("foot_l", "foot_r") if s.plant_feet else ())
        rv3d = context.region_data
        self.c2d = view3d_utils.location_3d_to_region_2d(context.region, rv3d, self.session.center)
        if self.c2d is None:
            return {'CANCELLED'}
        # counter-clockwise on screen is a positive turn when the axis points at the viewer
        toward_viewer = rv3d.view_rotation @ Vector((0, 0, 1))
        self.sign = 1.0 if self.session.axis.dot(toward_viewer) >= 0 else -1.0
        if not rv3d.is_perspective and abs(self.session.axis.dot(toward_viewer)) < 1e-3:
            self.sign = 1.0
        self.prev, self.total = self._angle(event), 0.0
        context.window_manager.modal_handler_add(self)
        return {'RUNNING_MODAL'}

    def modal(self, context, event):
        if event.type == 'MOUSEMOVE':
            a = self._angle(event)
            d = (a - self.prev + math.pi) % (2 * math.pi) - math.pi
            self.prev = a
            self.total += d
            self.session.turn(self.total * self.sign)
            context.area.tag_redraw()
        elif event.type == 'LEFTMOUSE' and event.value == 'RELEASE':
            self.session.finish(context.scene.tool_settings.use_keyframe_insert_auto)
            return {'FINISHED'}
        elif event.type in {'RIGHTMOUSE', 'ESC'} and event.value == 'PRESS':
            self.session.cancel()
            context.area.tag_redraw()
            return {'CANCELLED'}
        return {'RUNNING_MODAL'}


def _matrix(mw, center, axis, u, radius):
    """Gizmo matrix: dial turns about local Z = axis, local Y = u; the radius is baked in
    because with use_draw_scale off Blender ignores scale_basis."""
    rot = mw.to_3x3().normalized()
    z = (rot @ axis).normalized()
    y = (rot @ u).normalized()
    x = y.cross(z)
    m = (Matrix((x, y, z)).transposed() * (radius * mw.to_scale()[0])).to_4x4()
    m.translation = mw @ center
    return m


class HANDLE_GGT_rings(bpy.types.GizmoGroup):
    bl_idname = "HANDLE_GGT_rings"
    bl_label = "BlendMotion Rings"
    bl_space_type = 'VIEW_3D'
    bl_region_type = 'WINDOW'
    bl_options = {'3D', 'PERSISTENT'}

    @classmethod
    def poll(cls, context):
        return active_part(context) is not None

    @classmethod
    def setup_keymap(cls, keyconfig):
        # activate on press, like Blender's own rotate gizmo
        km = keyconfig.keymaps.new(name="BlendMotion Rings", space_type='VIEW_3D', region_type='WINDOW')
        km.keymap_items.new("gizmogroup.gizmo_tweak", 'LEFTMOUSE', 'PRESS', any=True)
        return km

    def setup(self, context):
        self.rings = {}
        for k in KINDS:
            gz = self.gizmos.new("GIZMO_GT_dial_3d")
            gz.target_set_operator("handle.ring_rotate").kind = k
            gz.color = COLORS[k]
            gz.color_highlight = tuple(min(1.0, c + 0.3) for c in COLORS[k])
            gz.alpha, gz.alpha_highlight = 0.8, 1.0
            gz.line_width = 3
            gz.use_draw_scale = False     # radius in world units, so limit arcs line up
            self.rings[k] = gz

    def draw_prepare(self, context):
        found = active_part(context)
        if found is None:
            return
        obj, m, part = found
        rig = retarget.Rig(obj, m)
        skel, pose = rig.read()
        lim = limits.limit(part)
        for k, gz in self.rings.items():
            hide = False
            if k == "swivel":
                hide = C.BY_NAME[part].part not in SWIVEL_PARTS
            elif lim is not None and obj.handle_pose.use_limits:
                lo, hi = lim[posing.AXES[k]]
                hide = lo == hi     # direction not available on this joint
            gz.hide = hide
            if not hide:
                c, a, u, r, _ = ring_space(rig, skel, pose, part, k)
                gz.matrix_basis = _matrix(obj.matrix_world, c, a, u, r)


def limit_arcs(context):
    """(color, world points) of the allowed-range arcs of the active bone's rings."""
    found = active_part(context)
    if found is None:
        return []
    obj, m, part = found
    lim = limits.limit(part)
    if lim is None or not obj.handle_pose.use_limits:
        return []
    rig = retarget.Rig(obj, m)
    skel, pose = rig.read()
    mw = obj.matrix_world
    out = []
    for k in ("twist", "x", "z"):
        lo, hi = (math.radians(v) for v in lim[posing.AXES[k]])
        if lo == hi:
            continue
        c, a, u, r, zero = ring_space(rig, skel, pose, part, k)
        v = a.cross(u)
        n = 32
        pts = [mw @ (c + (u * math.cos(t) + v * math.sin(t)) * r * 1.08)
               for t in (zero + lo + (hi - lo) * i / n for i in range(n + 1))]
        out.append((COLORS[k] + (1.0,), pts))
    return out


def _draw():
    arcs = limit_arcs(bpy.context)
    if not arcs:
        return
    shader = gpu.shader.from_builtin('UNIFORM_COLOR')
    gpu.state.line_width_set(5)
    for color, pts in arcs:
        shader.uniform_float("color", color)
        batch_for_shader(shader, 'LINE_STRIP', {"pos": pts}).draw(shader)
    gpu.state.line_width_set(1)


classes = (HANDLE_OT_ring_rotate, HANDLE_GGT_rings)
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
