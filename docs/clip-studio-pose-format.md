# CLIP STUDIO `.pose` files: format and compatibility

Findings from one sample (`material_0.pose`, 94 KB, written by "CLIP STUDIO SERIES 1.5.0", pose format version 1.0.0). The sample is not committed; it may be a licensed asset.

## What the file is

A CLIP STUDIO material container ("C2F" format, CELSYS):

| Offset | Content |
|---|---|
| 0 | magic `89 43 32 46 0D 0A 1A 0A` (`\x89C2F\r\n\x1a\n`, PNG-style) |
| 12 | `HEAD` chunk |
| 24 | `dATA` chunk 1, 5130 bytes, high entropy (compressed or encrypted; likely thumbnail/metadata). Not needed. |
| 5166 | `dATA` chunk 2: an SQLite-style page store (4096-byte pages, table names `ParamScheme`, `ElemScheme`, `File`, `Material`). |
| end | `TAIL` chunk |

Inside chunk 2 is an embedded file named `新規ポーズ_0.pep` ("New pose_0"): plain UTF-8 XML. It runs across overflow pages, and each page starts with a 4-byte big-endian pointer to the next page (0 = last). To get the XML: start at `<?xml`, stop at the first NUL byte (the cell's own 4-byte overflow pointer), then append each 4096-byte page minus its 4-byte pointer until `</celsysdocument>`. The result parses as valid XML.

```xml
<celsysdocument version="1.0.0">
  <info author="" comment="" tool="CLIP STUDIO SERIES 1.5.0"/>
  <pose alias_name="" search_tags="" version="1.0.0">
    <node id="-1" name="root_group_" rotquat="w x y z" trans="x y z">
      <node id="-1" name="hips_bb_" rotquat="..." trans="...">
        ...
```

## Skeleton

65 nodes, nested as the bone hierarchy. **This is the Mixamo skeleton**: same bones, same hierarchy, names lowercased and suffixed `_bb_`:

`hips, spine, spine1, spine2, neck, head, left/right{shoulder, arm, forearm, hand, upleg, leg, foot, toebase}`, fingers `left/righthand{thumb,index,middle,ring,pinky}{1..4}`, end nodes `hips_end, head_end, *toebase_end`. `root_group_` is the figure's placement in the CLIP STUDIO scene.

Mapping to our canonical skeleton is a fixed table (no detection needed):

| CLIP STUDIO | canonical |
|---|---|
| hips / spine / spine1 / spine2 | hips / spine / chest / upper_chest |
| neck / head | neck / head |
| {s}shoulder / {s}arm / {s}forearm / {s}hand | shoulder / upper_arm / lower_arm / hand `_l/_r` |
| {s}upleg / {s}leg / {s}foot / {s}toebase | upper_leg / lower_leg / foot / toes |
| {s}hand{finger}1..3 | {finger}_1..3 |
| `*4`, `*_end` | end points only (give the tip position) |

## Transform convention (checked with FK on the sample)

- `rotquat` = local rotation, order **w x y z**, unit length (all 65 checked). `trans` = local offset from the parent joint, **centimetres**, **Y up** (hips about 100 cm above the root).
- Each node holds the full local transform (rest and pose together), not a delta from rest. The rest pose is not in the file.
- Bone frames follow one convention across the whole body, which means a rest frame can be built without the figure's rest pose:
  - local **X** points along the bone to the child (left side +X, right side -X, mirrored);
  - local **Y** is the character's lateral axis: elbow and knee hinge, palm normal, spine/neck/head/hips side axis (all |dot| ≥ 0.96 on the sample);
  - local **Z** is the finger hinge and the forward/back axis.
- Left and right bone lengths are identical (arm 11.11, forearm 23.69, leg 42.94, foot 39.91).

## Can BlendMotion import these? Yes.

Import is feasible and fits the planned `retarget.py`:

1. Unpack the XML (above) and parse it with `xml.etree` (stdlib, no dependencies).
2. FK the node tree → world position and world frame per joint, in CLIP STUDIO space. Convert to Blender space: Y-up → Z-up, cm → the rig's scale. Drop `root_group_` by default (it is the figure's scene placement, not the pose), with an option to keep it.
3. Express each source frame in canonical axes (primary = bone direction = X, secondary = lateral Y). Do the same for the target rig's rest pose in `retarget.py` (primary = head→tail, secondary from rest geometry: elbow/knee plane, palm plane from finger bases, hip/shoulder line).
4. Target local rotation = rest-relative delta of the canonical frame, written through `pose_io.write_pose` as FK keys. Hips location is scaled by the leg-length ratio.

Copying quaternions straight across does **not** work, even onto Mixamo: CLIP STUDIO bones are X-along-bone, Blender bones are Y-along-bone, and the Blender FBX importer changes bone rolls. Step 3 is what makes the result rig-independent.

Export (writing `.pose`) is **not** recommended: chunk 1 is opaque and the SQLite catalog would have to be rebuilt by hand. Import only.

### Per rig

| Rig | Fit | Notes |
|---|---|---|
| Mixamo (FBX import) | best | Same skeleton. Existing mapper already maps `mixamorig:` names. Mixamo's `*4` finger bones are end bones, like CLIP STUDIO's. |
| Blender basic / metarig / any deform armature | good | Goes through the normal mapper. Spine slots follow the canonical 1/2/3+ rule. |
| Rigify (generated rig) | good, FK only | Keys go on FK controls (`upper_arm_fk.L`, `f_index.01.L`, ...), which the mapper already prefers. Limbs must be set to FK, or the IK controls override the keys. Rigify's torso/chest controls do not match spine slots one-to-one, so check the spine on a real rig. |
| Auto-Rig Pro | good, FK only | Mapper strips the `c_` prefix (`c_arm_fk.l`, `c_forearm_fk.l`, `c_hand_fk.l`). Limbs must be in FK mode. Hips location may belong on `c_root.x` instead of a hips bone: needs a check on a real ARP rig. |

## Open risks

- One sample, version 1.5.0. Other CLIP STUDIO versions or 3D character materials with a different skeleton (the docs mention Version 1.5 compatible characters) may store other node names: the importer must report unknown names, not guess.
- Hand-only pose materials probably hold only hand nodes. Untested: need a sample.
- Twist reconstruction relies on the axis convention above holding for every pose. Verify on a few more files, including a straight-arm pose (a straight elbow has no hinge plane to cross-check).
- Not run in Blender yet: no Blender in the environment where this was checked.
