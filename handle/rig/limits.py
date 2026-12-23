"""Per-canonical-bone joint rotation limits.

Pure Python (no bpy), quaternions are plain ``(w, x, y, z)`` sequences, so a
``mathutils.Quaternion`` works as input too.

Limits apply to the canonical joint rotation ``Q`` from ``retarget`` (the
bone's rotation relative to its parent, measured from the canonical T-pose),
expressed in the bone's canonical frame:

* ``y``: along the bone (twist axis),
* ``z``: character forward (-Y) made perpendicular to the bone; for feet, toes
  and thumbs character up (+Z) instead,
* ``x = y × z``.

For the left side that means: arm bones (+X) bend forward with +x and up with
+z; leg bones (-Z) swing forward with +x and outward with +z; spine, neck and
head (+Z) bend forward with +x. Ranges are (min, max) degrees for twist,
bend about x and bend about z. The right side is the mirror image: twist and
z ranges are negated, x is kept (see ``retarget`` for the derivation).
"""
import math
from typing import Dict, Optional, Sequence, Tuple

from . import canonical as C

Range = Tuple[float, float]
Limit = Tuple[Range, Range, Range]   # twist (y), bend x, bend z, in degrees

# Left-side (and centre) defaults. Hips are the root and are free.
_LEFT: Dict[str, Limit] = {
    "spine": ((-30, 30), (-30, 45), (-30, 30)),
    "chest": ((-30, 30), (-25, 40), (-25, 25)),
    "upper_chest": ((-20, 20), (-20, 30), (-20, 20)),
    "neck": ((-50, 50), (-40, 50), (-35, 35)),
    "head": ((-40, 40), (-40, 40), (-30, 30)),
    "shoulder": ((-10, 10), (-20, 25), (-10, 30)),
    "upper_arm": ((-90, 90), (-60, 130), (-95, 95)),
    "lower_arm": ((-90, 90), (0, 150), (-10, 10)),
    "hand": ((-15, 15), (-30, 25), (-80, 70)),
    "upper_leg": ((-45, 45), (-30, 120), (-30, 60)),
    "lower_leg": ((-15, 15), (-150, 0), (-5, 5)),
    "foot": ((-30, 30), (-50, 30), (-30, 30)),
    "toes": ((-5, 5), (-40, 70), (-10, 10)),
}
for _f in C.FINGERS:
    if _f == "thumb":
        for _i in (1, 2, 3):
            _LEFT[f"thumb_{_i}"] = ((-60, 60), (-60, 60), (-60, 60))
    else:
        _LEFT[f"{_f}_1"] = ((-10, 10), (-20, 20), (-90, 30))
        _LEFT[f"{_f}_2"] = ((-5, 5), (-5, 5), (-110, 5))
        _LEFT[f"{_f}_3"] = ((-5, 5), (-5, 5), (-90, 5))


def _neg(r: Range) -> Range:
    return (-r[1], -r[0])


def limit(canon: str) -> Optional[Limit]:
    """(twist, x, z) degree ranges for a canonical bone, or None if unlimited."""
    b = C.BY_NAME[canon]
    lim = _LEFT.get(b.part)
    if lim is None or b.side != "r":
        return lim
    t, x, z = lim
    return (_neg(t), x, _neg(z))


def decompose(q: Sequence[float]) -> Tuple[float, float, float]:
    """Quaternion -> (twist, bend_x, bend_z) in radians (swing-twist about y)."""
    w, x, y, z = q
    if w < 0:
        w, x, y, z = -w, -x, -y, -z
    twist = 2.0 * math.atan2(y, w)
    # swing = q * twist^-1, its axis lies in the xz plane
    c, s = math.cos(twist / 2), math.sin(twist / 2)
    sw, sx, sz = w * c + y * s, x * c + z * s, z * c - x * s
    n = math.hypot(sx, sz)
    if n < 1e-12:
        return twist, 0.0, 0.0
    angle = 2.0 * math.atan2(n, sw)
    return twist, sx / n * angle, sz / n * angle


def compose(twist: float, bx: float, bz: float) -> Tuple[float, float, float, float]:
    """Inverse of `decompose`: swing(bx, bz) * twist(y)."""
    angle = math.hypot(bx, bz)
    s = math.sin(angle / 2) / angle if angle > 1e-12 else 0.5
    sw, sx, sz = math.cos(angle / 2), bx * s, bz * s
    c, t = math.cos(twist / 2), math.sin(twist / 2)
    return (sw * c, sx * c - sz * t, sw * t, sz * c + sx * t)


def clamp(q: Sequence[float], lim: Optional[Limit], keep: Optional[Sequence[float]] = None):
    """Clamp quaternion `q` into `lim` (degrees). Returns (w, x, y, z).

    `keep`: a (twist, x, z) radian triple, usually the joint's value before the
    edit; each range is widened to include it, so a rest pose that is already
    outside the table is never snapped.
    """
    if lim is None:
        return tuple(q)
    vals = decompose(q)
    out = []
    for i, (v, (lo, hi)) in enumerate(zip(vals, lim)):
        lo, hi = math.radians(lo), math.radians(hi)
        if keep is not None:
            lo, hi = min(lo, keep[i]), max(hi, keep[i])
        out.append(min(max(v, lo), hi))
    if all(abs(a - b) < 1e-12 for a, b in zip(out, vals)):
        return tuple(q)
    return compose(*out)
