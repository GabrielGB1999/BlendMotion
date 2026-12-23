"""Posing state stored on the armature object (survives save/load, like the mapping)."""
import bpy


class HANDLE_PG_pin(bpy.types.PropertyGroup):
    pass   # `name` is the canonical bone name


class HANDLE_PG_pose(bpy.types.PropertyGroup):
    pins: bpy.props.CollectionProperty(type=HANDLE_PG_pin)
    use_limits: bpy.props.BoolProperty(
        name="Joint Limits", default=True,
        description="Keep joints within natural human ranges while dragging")
    plant_feet: bpy.props.BoolProperty(
        name="Plant Feet", default=True,
        description="Feet stay on the spot while hips, hands or head controllers move")


def get_pins(obj):
    return {p.name for p in obj.handle_pose.pins}


def set_pins(obj, names):
    pins = obj.handle_pose.pins
    pins.clear()
    for n in sorted(names):
        pins.add().name = n


def toggle_pin(obj, canon):
    pins = get_pins(obj)
    pins.symmetric_difference_update({canon})
    set_pins(obj, pins)


classes = (HANDLE_PG_pin, HANDLE_PG_pose)


def register():
    for c in classes:
        bpy.utils.register_class(c)
    bpy.types.Object.handle_pose = bpy.props.PointerProperty(type=HANDLE_PG_pose)


def unregister():
    del bpy.types.Object.handle_pose
    for c in reversed(classes):
        bpy.utils.unregister_class(c)
