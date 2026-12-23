import math
import random

from handle.rig import canonical as C
from handle.rig import limits as L


def test_compose_decompose_round_trip():
    rnd = random.Random(1)
    for _ in range(500):
        v = [rnd.uniform(-1.5, 1.5) for _ in range(3)]
        d = L.decompose(L.compose(*v))
        assert all(abs(a - b) < 1e-9 for a, b in zip(d, v)), (v, d)
    assert L.decompose((-1, 0, 0, 0)) == (0.0, 0.0, 0.0)   # -q is the same rotation


def test_right_side_is_mirrored():
    for b in C.BONES:
        if b.side != "l":
            continue
        (tl, xl, zl), (tr, xr, zr) = L.limit(b.name), L.limit(C.mirror(b.name))
        assert tr == (-tl[1], -tl[0]) and xr == xl and zr == (-zl[1], -zl[0]), b.name
    assert L.limit("hips") is None


def test_clamp():
    lim = L.limit("lower_arm_l")
    q = L.compose(0, math.radians(-40), 0)            # elbow bent backwards
    t, x, z = L.decompose(L.clamp(q, lim))
    assert abs(x) < 1e-9 and abs(t) < 1e-9 and abs(z) < 1e-9
    inside = L.compose(0.2, 1.0, 0.05)
    assert L.clamp(inside, lim) == inside
    # a start value outside the table is kept, not snapped
    keep = (0.0, math.radians(-20), 0.0)
    t, x, z = L.decompose(L.clamp(q, lim, keep))
    assert abs(x - math.radians(-20)) < 1e-9
