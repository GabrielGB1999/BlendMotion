"""FullBodyIK: reaching, default hips pin, explicit pins, joint limits, write-back."""
import math
import time

import bpy
from mathutils import Vector

import rigs
from handle.rig import limits, mapper, pose_io, retarget
from handle.solver import FullBodyIK, Targets


def _setup(build=rigs.build_mixamo):
    rigs.reset()
    obj = build()
    m = mapper.map_armature(obj)
    bpy.context.view_layer.objects.active = obj
    bpy.ops.object.mode_set(mode='POSE')
    rig = retarget.Rig(obj, m)
    skel, pose = rig.read()
    return obj, m, rig, skel, pose


def test_no_targets_changes_nothing():
    _, _, _, skel, pose = _setup()
    out = FullBodyIK().solve(skel, pose, Targets())
    assert all(out.rotations[c] == q for c, q in pose.rotations.items())


def test_drag_hand_reaches_and_hips_stay():
    _, _, _, skel, pose = _setup()
    frames, heads = retarget.fk(skel, pose)
    goal = heads["hand_l"] + Vector((-0.1, -0.25, -0.2))
    t0 = time.perf_counter()
    out = FullBodyIK().solve(skel, pose, Targets(positions={"hand_l": goal}))
    print(f"solve: {(time.perf_counter() - t0) * 1000:.1f} ms")
    f2, h2 = retarget.fk(skel, out)
    assert (h2["hand_l"] - goal).length < 1e-3, (h2["hand_l"] - goal).length
    assert (h2["hips"] - heads["hips"]).length < 1e-4
    assert f2["hips"].to_quaternion().rotation_difference(frames["hips"].to_quaternion()).angle < 1e-3
    for c in ("upper_arm_r", "lower_arm_r", "hand_r", "upper_leg_l", "lower_leg_r"):
        assert out.rotations[c].rotation_difference(pose.rotations[c]).angle < 1e-9, c
    assert (h2["foot_l"] - heads["foot_l"]).length < 1e-6


def test_pin_shoulder_drag_hips():
    _, _, _, skel, pose = _setup()
    _, heads = retarget.fk(skel, pose)
    goal = heads["hips"] + Vector((0.03, -0.08, 0.04))   # reachable with the shoulder held
    t = Targets(positions={"hips": goal}, pins={"shoulder_l"})
    out = FullBodyIK().solve(skel, pose, t)
    _, h2 = retarget.fk(skel, out)
    assert (h2["hips"] - goal).length < 1e-3, (h2["hips"] - goal).length
    assert (h2["hand_l"] - heads["hand_l"]).length < 1e-4, (h2["hand_l"] - heads["hand_l"]).length


def test_limits_keep_elbow_from_bending_backwards():
    _, _, _, skel, pose = _setup()
    _, heads = retarget.fk(skel, pose)
    behind = Vector((0.0, 0.35, 1.2))     # far behind the back
    for use in (True, False):
        out = FullBodyIK().solve(skel, pose, Targets(positions={"hand_l": behind}, use_limits=use))
        _, x, _ = limits.decompose(out.rotations["lower_arm_l"])
        if use:
            assert x > -1e-6, math.degrees(x)
            for j in ("upper_arm_l", "spine", "shoulder_l"):
                t, bx, bz = limits.decompose(out.rotations[j])
                (tl, th), (xl, xh), (zl, zh) = limits.limit(j)
                assert math.radians(xl) - 1e-6 <= bx <= math.radians(xh) + 1e-6, (j, math.degrees(bx))
        else:
            unlimited_x = x
    assert unlimited_x < -0.05, "test target should make an unlimited elbow bend backwards"


def test_solved_pose_written_to_rig_matches():
    for build in (rigs.build_ue5, rigs.build_layered):
        obj, m, rig, skel, pose = _setup(build)
        _, heads = retarget.fk(skel, pose)
        goals = {"hand_r": heads["hand_r"] + Vector((0.15, -0.3, 0.1)),
                 "hips": heads["hips"] + Vector((0, 0, -0.1))}
        out = FullBodyIK().solve(skel, pose, Targets(positions=goals, pins={"foot_l", "foot_r"}))
        rot, loc = rig.write(skel, out)
        pose_io.write_pose(obj, m, rot, key=False, hips_location=loc, undo_label=None)
        bpy.context.view_layer.update()
        _, got = rig.frames()
        for c, g in goals.items():
            assert (got[c] - g).length < 2e-3, (build.__name__, c, (got[c] - g).length)
        for c in ("foot_l", "foot_r"):
            assert (got[c] - heads[c]).length < 2e-3, (build.__name__, c)
