from . import controllers, drag, operators, panel, props, rings

_modules = (props, operators, drag, rings, controllers, panel)


def register():
    for m in _modules:
        m.register()


def unregister():
    for m in reversed(_modules):
        m.unregister()
