"""BlendMotion (package name `handle`): direct-manipulation posing for humanoid rigs."""

def register():
    from . import ui
    ui.register()


def unregister():
    from . import ui
    ui.unregister()
