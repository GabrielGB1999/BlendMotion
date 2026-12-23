# Posing feature plan (from CLIP STUDIO's "Posing 3D drawing figures")

Source: https://help.clip-studio.com/en-us/manual_en/660_3d/Posing_3D_drawing_figures.htm
We reimplement behaviours, not UI or assets. Every feature works on any mapped rig through the canonical skeleton and writes plain FK keys (PROJECT.md principles 3 and 4).

## Feature map

| # | CLIP STUDIO feature | BlendMotion equivalent | Phase | Status |
|---|---|---|---|---|
| 1 | Drag a part, linked bones follow | `FullBodyIK` + modal drag operator | 1 | planned already |
| 2 | Joint angle limit toggle | per-canonical-bone limits, clamped in solver | 1 | new |
| 3 | Lock/release joints, right-click, "release all", hips locked by default | pins as fixed targets in the solver | 1 | new |
| 4 | Local manipulator: 3 rotation rings (twist / bend / bend) + movable-range arc | GizmoGroup with 3 dial gizmos on the active part | 1 | new |
| 5 | Elbow/knee swivel ring (keeps shoulder+wrist / hip+foot fixed) | analytic swivel around root-to-end axis | 1 | new |
| 6 | Pose controllers (hips, hands, head) + root manipulator, ignore locks | effector gizmos: move arrows + rings | 1 | new (replaces "handles" in PROJECT.md) |
| 7 | Mirror pose (arms / hands / legs, L→R or R→L) | operator using `canonical.mirror` | 1 | new |
| 8 | Straighten pose (torso / neck upright, rest kept) | operator, compensate children | 1 | new |
| 9 | Apply pose material; hand-only apply to one/both hands | canonical pose library on Blender assets | 3 | new |
| 10 | Register full-body / left / right hand pose; hand pose works on either hand | save to library, mirror on apply | 3 | new |
| 11 | Hand controller: 2D pad (spread / open-fist), finger locks, fist presets | hand panel + finger rig math | 3 | "finger presets" in roadmap |
| 12 | Swap figure keeping pose | copy pose between two mapped armatures | 3 | new |
| 13 | Pose sequences from BVH, pick frame N; register sequence | Blender BVH import + retarget frame/range | 3 | new |
| 13b | CLIP STUDIO `.pose` pose materials | import only, see `docs/clip-studio-pose-format.md` | 3 | new |
| 14 | Pose Scanner (image → pose, biggest person, no hands) | local ONNX pose estimator, then solver fit | 4 | "pose from reference image" in roadmap |
| 15 | Hand Scanner (webcam) | deferred, see Skipped | - | - |
| 16 | Posemaniacs import | skipped | - | - |

## Shared foundations (build first, everything above depends on them)

1. `handle/rig/retarget.py`: rest-normalised rotations. Convert local pose rotation ↔ "world delta from rest" per canonical bone, so a pose taken on rig A can be applied to rig B and mirrored across X. Pure math on `read_pose` data plus rest matrices; needed by 7, 9, 10, 12, 13, 14.
2. `handle/rig/limits.py`: table of per-canonical-bone rotation limits (twist, bend X, bend Z ranges in the bone's rest frame), with sane humanoid defaults and side mirroring. Used by the solver (2), the range arc (4) and the hand pad (11).
3. `handle/solver/` interface already planned: `Solver.solve(pose, targets) -> pose`. Extend `targets` with `pins: set[str]` (hold world position and rotation) and `use_limits: bool`. Keep it one interface so `LearnedPrior` gets pins and limits too.
4. Scene/object state in one `PropertyGroup` on the armature: `pins` (collection of canonical names), `use_limits`, active part, hand pad values, mirror options. Stored on the object so it survives save/load, like `handle_mapping`.

### Status of the foundations (order of work, step 1): done

- `handle/rig/retarget.py`: `Rig(obj, mapping)` gives canonical frames per bone (y = head to main child, z = character forward, or up for feet/toes/thumbs). The pose is exchanged as joint rotations `Q` relative to a canonical T-pose (`F_bone = F_parent · T_parent⁻¹ T_bone · Q`), so it is identical across rigs, rest poses (T or A), bone rolls and FBX Y-up objects. `Rig.read()` -> `(Skeleton, Pose)`, `fk`, `joints`, `Rig.write()` -> local rotations + hips location for `pose_io.write_pose`. Write-back corrects against the evaluated pose, so constraint-driven parents (Rigify MCH) work. Mirror rule on `Q`: `(w, x, -y, -z)`.
- `handle/rig/limits.py`: limits are on `Q` in that canonical frame, not in the rig's bone rest frame (rolls differ per rig, so a rest-frame table would not be portable). `clamp` widens each range to include the joint's starting value, so rigs whose rest pose is outside the table never snap.
- `handle/solver`: `FullBodyIK().solve(skeleton, pose, Targets(positions, rotations, pins, use_limits))`. Damped least squares, 3 DOF per core joint + hips position; pins hold world position and rotation (hips when none); straight elbows/knees on an active chain start 3° bent so they can fold. The skeleton is passed in so the solver stays bpy-free. About 2-3 ms per solve on the test rigs.
- Tests: `tests/test_limits.py`, `tests/test_retarget.py`, `tests/test_solver.py`.
- Generated Rigify torso: `hips`, `spine_fk` and `spine_fk.001` all swing the pelvis and legs about the chest pivot, so the mapper maps `hips` -> `torso` (carries the whole body, takes the hips location), `spine` -> `spine_fk.002`, `chest` -> `spine_fk.003` (upper body only). Rigify's own `hips`/`chest` controls stay unmapped; Key Current Pose keys them as they are. Test: `tests/test_rigify.py` hand drag keeps the feet within 2 mm.

### Status of mirror and straighten (order of work, step 2): done

- `handle/rig/posing.py`: `mirror(rig, groups, source)` sets each target-side joint to the mirrored joint rotation of the source side (`Q -> (w, x, -y, -z)`), centre bones untouched. `straighten(rig, part)` sets spine/chest/upper_chest (torso) or neck/head (neck) to their rest frames, turned only by the heading of the bone below, and keeps the world rotation of the bones above (neck, shoulders), so arms and head keep their direction.
- Operators `handle.mirror_pose` (direction, arms/hands/legs) and `handle.straighten` (torso/neck), buttons in the panel under "Pose". They key only when auto-keying is on, refuse while a Rigify limb is in IK, one undo step.
- Tests: `tests/test_posing.py`.

### Status of drag and pins (order of work, step 3, first part): done

- `handle/ui/drag.py`: `handle.drag_pose`, one modal tool session. LMB-drag a part (nearest bone segment on screen; a click near a joint picks the bone starting there) and its head follows the mouse in the view plane; every move solves from the pose at mouse-down (no drift) and writes unkeyed. On release: keys only the bones that changed if auto-keying is on, one undo step per drag. RMB on a part toggles its lock, RMB on empty space releases all, RMB/Esc during a drag cancels it, Esc/Enter exits. Navigation passes through.
- Locks: `obj.handle_pose.pins` (+ `use_limits`) in `handle/ui/props.py`, panel buttons Lock / Release / All, blue square overlay (POST_VIEW draw handler).
- Tests: `tests/test_drag.py` (session, picking, lock operators). The modal itself was run in a real window under Xvfb with simulated events: hand followed, locked feet stayed exactly, RMB locked the head, overlay drawn.

### Status of rings and swivel (4, 5): done

- `handle/ui/rings.py`: gizmo group on the active mapped pose bone (Pose Mode). Red ring = twist about the bone, green / blue = bend x / z on the joint's neutral frame (parent frame at zero rotation), so each ring changes exactly one `limits` component; allowed range drawn as an arc on each ring when limits are on; an axis with a zero range is hidden. Yellow ring on lower_arm / lower_leg = swivel. Each ring runs `handle.ring_rotate` (modal: mouse angle around the ring centre, Esc / RMB cancels, keys only the changed bones if auto-keying is on, one undo step).
- Math in `handle/rig/posing.py`: `set_angle(pose, bone, axis, value, use_limits)` and `swivel(skel, pose, lower, angle)` (upper bone turns about root->end, lower follows, hand/foot world rotation restored).
- Tests: `tests/test_rings.py`, including ring angle == bone motion (so the arcs line up). Checked in a real window under Xvfb: dragging the blue ring of the left upper arm 0.5 rad counter-clockwise raised the arm 0.49 rad.

### Status of pose controllers (6): done

- `handle/ui/controllers.py`: in Pose Mode on a mapped rig, orange dots on hips, head (middle of the head), hands and feet. Dragging one runs `handle.controller_drag`: IK that ignores locks; with "Plant Feet" (on by default, panel) the feet hold unless a foot is moved. On release the part becomes the active bone, which shows X/Y/Z arrows (axis-constrained drag, same operator) and its rotation rings. The hips rings turn the hips by IK with the feet planted (FK swing when Plant Feet is off). Root manipulator at the ground under the hips: grey dot moves the whole body, grey ring turns it about the up axis (`handle.root_transform`, `posing.move_root`).
- Solver: `Targets.offsets` drags a point fixed in a bone (used for the head).
- Dots are filled dials with `select_bias` so they win over the rings around the same joint.
- Tests: `tests/test_controllers.py` (offset targets, planted feet and ignored locks, head point, hips ring IK, root move/turn on Mixamo and generated Rigify). Real-window check under Xvfb: two hand-dot drags, feet held, arrows appear.

### Status of CLIP STUDIO `.pose` import (13b): done, real files untested

- `handle/rig/clip_studio.py` (pure Python): `unpack` (C2F magic, finds the page store by its SQLite header or else by walking chunks, follows overflow pages; errors on bad magic, truncation, page loops, broken XML), `parse`, `NAME_TO_CANON`, `unknown_names`, `world_frames(nodes, keep_root)` (Y-up cm -> Blender Z-up m), `leg_length`.
- `handle/rig/posing.py`: `source_frames` turns the file's bone axes (X along the bone, Y lateral) into canonical frames. The sign of the lateral axis, and for thumbs whether it is local Y or Z, is chosen per bone as the candidate with the smallest joint twist, so the import does not depend on CLIP STUDIO's exact sign conventions. `apply_frames` copies each joint's rotation relative to its parent: a missing chest or neck folds into the next mapped bone, and the hand scopes keep the rig's own arm. Hips height is scaled by the leg-length ratio.
- `HANDLE_OT_import_clip_pose` (panel button under Key Current Pose, and File > Import): scope Full Body / Hands / Left Hand / Right Hand, Keep Placement (off), Insert Keys (on). Refuses while a Rigify limb is in IK. Reports unknown names and bones the rig lacks.
- Tests (`tests/test_clip_studio.py`): synthetic `.pose` files built from a posed rig, with the right side's lateral axis mirrored and thumbs on local Z. Covers the container round trip (page edge, no overflow, bare `.pep`), the error cases, FK sanity, full-body import onto UE5, Rigify-like, dotted and A-pose rigs (directions and secondary axes within 2°, an 80° forearm twist included), Keep Placement, left-hand scope, and the operator. Set `HANDLE_CLIP_POSE=/path/to/file.pose` to also check a real file (no unknown names, symmetric limbs, every joint twist under 80°).

## Phase 1 additions (posing core)

### Drag and linked follow (1)
Already the phase 1 goal. Modal operator: raycast/nearest bone under mouse → canonical part → drag target in view plane → `solver.solve` each mouse move → `write_pose` without keying until release, one undo step on release (`pose_io.undo_step`).

### Joint angle limits (2)
Toggle in panel (`use_limits`). Solver clamps each joint to `limits.py` after every iteration. Test: drag a hand far behind the back, elbow never bends backwards.

### Lock / release joints (3)
- Right-click a part in the modal: toggle pin. Right-click empty space: release all. Panel buttons "Lock/Release Selected" and "Release All".
- Pinned parts are solver constraints: the chain from the pin outward does not move; dragging elsewhere pivots around the nearest pin (that is the "fulcrum" behaviour in the doc).
- No pins → hips act as the pin (doc default).
- Draw: blue square at each pinned joint, `gpu` POST_VIEW draw handler.
- Test: pin left shoulder, drag hips, left hand world position unchanged within 1e-4.

### Local manipulator rings (4)
- `GizmoGroup` (`bl_space_type='VIEW_3D'`, poll: mapped armature in pose mode). Three `GIZMO_GT_dial_3d` on the active canonical part, oriented on the bone's rest frame: red = twist (bone Y axis), green / blue = bends.
- Drag rotates that one bone only (FK, "partial rotation" in the doc), clamped by limits when on. Hide an axis whose limit range is zero (doc: "some directions unavailable").
- Movable range: draw the allowed arc on the ring from `limits.py`.
- Built-in R/R+axis still works; this just gives the click-and-ring workflow without picking orientation modes.

### Elbow / knee swivel (5)
Extra ring on lower_arm / lower_leg: rotate the upper + lower bone pair around the axis shoulder→wrist (hip→ankle). End position and elbow angle stay fixed. Then re-apply the hand/foot world rotation so it stays put. Closed form, no solver. Test: wrist position and elbow angle unchanged, elbow point moves on a circle.

### Pose controllers (6)
- Effector gizmos for hips, hands, feet, head: `GIZMO_GT_move_3d` (free drag) + 3 `GIZMO_GT_arrow_3d` + rings. Clicking a part switches back to the local manipulator.
- Moving a controller ignores pins (doc behaviour): pass `pins=set()` for that solve, except feet planting which phase 1 already wants.
- Root manipulator: move/rotate the armature root (hips location or the root bone), whole body follows.

### Mirror pose (7)
Operator `handle.mirror_pose` with options `arms`, `hands`, `legs` (all on) and `direction` (L→R / R→L). Uses `canonical.mirror` + `retarget` mirror across X, writes only the target side. Works on rigs with non-symmetric names, which Blender's "Paste X-Flipped" needs. Test: mirror twice = identity on a symmetric rig.

### Straighten pose (8)
Operator `handle.straighten` with `part` in {torso, neck}. Set spine/chest/upper_chest (or neck/head) to rest-upright, then restore world rotations of the first child bones (shoulders, upper legs stay since hips untouched; head for torso case) so the rest of the pose is kept. Test: spine world up = rest up, hand world rotation unchanged.

## Phase 3 additions (pose library, hands, transfer)

### Pose library: apply and register (9, 10)
- Store poses as canonical JSON (`retarget` rest-normalised rotations) inside Blender Pose assets (Action assets with a custom property), so they show in Blender's Asset Browser and still retarget across rigs. No own browser UI.
- Register: full body, left hand, right hand (`group == "hand"` bones of that side).
- Apply: full pose, or hands only. Hand pose with a hand selected → that hand; nothing/centre selected → both hands, mirrored for the other side (doc: hand pose usable on either hand).
- Ship a small starter set made by us (no third-party pose assets).

### Hand controller (11)
- Panel block when a hand (or nothing) is selected: two sliders `spread` (-1 close … +1 spread) and `curl` (-1 open … +1 fist), plus 5 finger lock toggles and a fist preset enum (4 shapes). Sliders are the 2D pad split in two; a modal 2D pad is an optional later nicety.
- Math: curl = rotation about each finger joint's bend axis scaled per joint (1: 0.8, 2: 1.0, 3: 0.7); spread = rotation of joint 1 about the palm normal, fanned around the middle finger. Locked fingers are skipped. Presets are stored as canonical hand poses (reuse 9).
- Test: curl=+1 then −1 returns to the open preset; locked finger rotations unchanged.

### Swap figure, keep pose (12)
Operator `handle.copy_pose_to`: active armature → selected armature, both mapped, via `retarget`. Includes hips height scaled by leg length. Key on the target.

### Pose sequences (13)
Use Blender's built-in BVH importer to get a temporary armature, auto-map it, retarget frame N (or a frame range as keys) onto the user's rig, delete the temp armature. "Register sequence" = save the range as a library action asset.

### CLIP STUDIO `.pose` import (13b)
Format details and the axis convention: `docs/clip-studio-pose-format.md`. Import only.

Files:
- `handle/rig/clip_studio.py` (pure Python, no bpy, so it tests outside Blender):
  - `unpack(data: bytes) -> str`: check the `\x89C2F\r\n\x1a\n` magic; find `<?xml`; take bytes up to the first NUL; then follow the 4096-byte overflow pages (4-byte big-endian next-page pointer, 0 = last) until `</celsysdocument>`. Also accept a bare `.pep` (XML already). Raise `ValueError` with a clear message on a bad magic, a missing `<?xml`, a pointer past the end of the file or a page loop.
  - `parse(xml: str) -> Dict[str, Node]`: `xml.etree`; per node: name, parent, `rotquat` (w x y z), `trans` (cm). Reject non-unit quaternions.
  - `NAME_TO_CANON`: the fixed table from the format doc (`hips_bb_` → `hips`, `spine1_bb_` → `chest`, `lefthandindex1_bb_` → `index_1_l`, ...). `*4_bb_` and `*_end_bb_` are kept as tip points only. Unknown names are returned in a list, not guessed.
  - `world_frames(nodes, keep_root=False) -> Dict[canon, (pos, quat)]`: FK down the tree; drop `root_group_`'s transform unless `keep_root`; convert Y-up cm to Blender Z-up metres (`(x, y, z) → (x, -z, y) / 100`, sign checked against the format's "left is +X").
  - `canonical_frames(frames)`: each bone's world frame expressed as (primary = local X = bone direction, secondary = local Y = lateral/hinge axis). This is what `retarget.py` consumes.
- `handle/rig/retarget.py` (shared foundation, already in the plan): `rest_frames(obj, mapping)` builds the same (primary, secondary) pair for the target rig's rest pose, and `apply_frames(obj, mapping, frames, scale_hips=True) -> Dict[canon, Quaternion]` returns the local rotations for `pose_io.write_pose`, parents before children. The hips location is scaled by the target/source leg-length ratio. The `.pose` import is the first user of this, before mirror and copy-pose.
- `handle/ui/operators.py`: `HANDLE_OT_import_clip_pose` with `ImportHelper`, filter `*.pose;*.pep`. Options: `keep_root` (off), `scope` (full body / hands only / left hand / right hand, reusing the pose-library apply path), `insert_keys` (on, current frame). Poll: armature mapped. One undo step. Reports how many bones were applied, and any unknown or unmapped names as a warning.
- `handle/ui/panel.py`: one "Import CLIP STUDIO Pose" button under "Key Current Pose". Also add the operator to File > Import.

Edge cases:
- The target rig lacks chest/upper_chest/neck/shoulder/fingers: fold the source rotation into the nearest mapped ancestor (the spine bone takes spine1 + spine2), so the world direction of the next mapped bone still matches.
- Straight elbow or knee: the hinge cannot be cross-checked from positions; trust the source's local Y (the convention), don't derive it.
- Rigify / Auto-Rig Pro: if the limb's IK/FK switch property is set to IK, warn ("set arm.L to FK") instead of keying a pose that won't show.

Tests (`tests/`, runs under `tests/run.py`):
- `test_clip_studio.py`, pure Python: a `make_pose_file(xml)` helper writes a synthetic container (magic, HEAD, dATA chunks, XML split over overflow pages with pointers), so no CLIP STUDIO asset is committed. Check `unpack` round-trips the XML, split exactly at a page edge too; that a bad magic, a pointer loop and a truncated file raise `ValueError`; that FK gives equal left/right bone lengths and hips about 1 m above the feet on a symmetric T-pose fixture; and that the axis conversion puts the left hand at +X.
- `test_retarget.py`, in Blender: import the T-pose fixture onto `rigs.build_mixamo()`, `build_layered()` (Rigify-like) and `build_game_dotted()`. Every mapped bone's world direction must match the source within 2°, and the palm normal within 5°. Then a bent fixture (elbow 90°, knee 90°, head turned 45°) must match the same way.
- Manual QA (`blender-qa`): the user's sample `.pose` (kept outside git, path in an env var like `HANDLE_REAL_RIG`) on a real Mixamo, a Rigify and an Auto-Rig Pro rig, with viewport screenshots side by side with the CLIP STUDIO thumbnail.

Done when: the sample imports onto all three real rigs with no visible mismatch, undo restores the previous pose, and the headless tests pass.

## Phase 4 addition: Pose Scanner (14)

- Local, offline: ONNX 2D/3D body keypoint model run by onnxruntime (already the phase 2 runtime). No upload to a server.
- Image file → keypoints of the largest person → 3D joint positions → `Solver.solve` with all joints as position targets (+ learned prior from phase 2 for plausibility). Hands not posed (doc parity).
- Model and licence choice goes into `docs/ml-research.md` before any code; must allow redistribution with an open-source add-on.

## Skipped

- Posemaniacs import: depends on a third-party site and its proprietary integration.
- Hand Scanner (live webcam): needs camera access and OpenCV inside Blender, poor fit for an add-on. Revisit after the Pose Scanner if a hand keypoint model is cheap to add (then image-only, not live).
- Drag-pose-onto-empty-canvas-creates-figure, figure palette, DEBUT edition limits: CLIP STUDIO product specifics with no Blender meaning.
- Own pose browser UI: Blender's Asset Browser covers it.

## Order of work

1. `retarget.py` + `limits.py` + solver `pins`/`use_limits` (headless tests in `tests/`).
1b. CLIP STUDIO `.pose` import (13b): the first real user of `retarget.py`, and something usable right away.
2. Mirror (7) and straighten (8): small, pure operators that prove `retarget`.
3. Drag + pins (1, 3), then rings (4), swivel (5), controllers (6).
4. Library (9, 10), hand controller (11), copy pose (12), BVH (13).
5. Pose Scanner (14) after the phase 2 runtime exists.

Each step: headless test via `tests/run.py`, then `blender-qa` screenshot check on Mixamo, Rigify and the real rig.
