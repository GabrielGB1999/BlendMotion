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
2. Mirror (7) and straighten (8): small, pure operators that prove `retarget`.
3. Drag + pins (1, 3), then rings (4), swivel (5), controllers (6).
4. Library (9, 10), hand controller (11), copy pose (12), BVH (13).
5. Pose Scanner (14) after the phase 2 runtime exists.

Each step: headless test via `tests/run.py`, then `blender-qa` screenshot check on Mixamo, Rigify and the real rig.
