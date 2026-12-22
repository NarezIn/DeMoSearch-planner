# Route file format (schema_version 5.0)

The planner gets everything it knows about a wall from one JSON file per route.
Two programs write these files:

| Writer | Repo | Input | Writes today |
|---|---|---|---|
| `extract_holds.py` | DeMoSearch-mesh-processing | a textured mesh scan of the wall | 0.1 |
| hold_detection | Diaz's service | photos: COLMAP reconstruction + YOLO detections | 5.0 (4.0 before) |

Schema 5.0 merges the two formats. It keeps every piece of information either
one has, but each quantity the planner uses gets exactly one field.
hold_detection writes 5.0, and `extract_holds.py` should switch too. Until
then the planner also reads 0.1, so the existing wallC scans keep working. It
does not read 4.0 files.

The authoritative definition is `planner/schema.py` (Pydantic models).
`schemas/route.schema.json` is generated from it with `python -m planner.schema`.
A writer can use that file to validate its output in its own tests. Every file
is validated when the planner loads it. A mismatch stops the run with a message
naming the field, because failing is better than producing a wrong beta
without notice.

## Rules

1. **One field per quantity.** Each quantity the planner uses has one field,
   in one frame and one unit. The same value in another frame, such as the
   reconstruction frame, may stay as a source field, which the planner ignores.
   Exact copies are left out (see [Not in 5.0](#not-in-50-exact-copies)).
2. **Measured or null, never a placeholder.** When a value can't be measured,
   write `null` and add a code to the hold's `flags` that says why. The planner
   reads a constant stand-in as a measurement. For example, `wall_angle_deg: 0`
   written because gravity was never estimated looks exactly like a real
   vertical wall. Fields that can't be null (position, wall normal, size) must
   be measured. If a writer can't measure them, it can't write a plannable
   route yet.
3. **Keep everything else.** Detections, masks, mesh links, review data and
   each writer's settings stay in the file as source fields. The planner
   ignores them. New source fields can be added without a version bump, and the
   planner lists fields it doesn't know in a warning.

Each field below is in one of three groups:

* **planning**: the planner computes the beta from it;
* **quality**: tells the planner how far to trust the planning fields;
* **source**: where the data came from. The planner ignores it.

## Conventions

| Item | Convention |
|---|---|
| Frame | `position`, `wall_normal` and `facing` are in the frame of the mesh named by `source_file` (a GLB file for both writers today) |
| Units | meters everywhere (`"units": "meters"` is required) |
| Up axis | +Y points up, against gravity (`"up_axis": "y"` is required) |
| Floor | `wall_bottom_height` is the Y of the wall bottom. Hold heights are measured from it. |
| Wall normal | unit vector at the hold, pointing **out of the wall toward the climber** |
| Wall angle | `wall_angle_deg = asin(wall_normal.y)` in degrees: **negative = overhang**, 0 = vertical, positive = slab |
| Facing | unit normal of the grippable surface. A force on the climber's hand points roughly along it. |
| Slope | `slope_deg` = angle between `facing` and +Y (0 = flat top, 90 = sidepull, >90 = undercling) |
| Opening direction | `opening_direction` = which way the grip surface opens, as a climber facing the wall sees it: `up`, `right`, `down` or `left`. `unknown`, `null` or a missing key mean `up`. The opening vector `d` is +Y for `up`, -Y for `down`, and `±unit(Y × wall_normal)` for `right` (+) and `left` (-), i.e. horizontal along the wall. |
| Incut | For holds that open up: `incut_angle_deg = -atan2(facing . n_h, facing . Y)`, with `n_h` the horizontal part of the wall normal: **positive = tilted into the wall (incut), negative = tilted out toward the climber (sloping)**. It is measured against gravity, not against the wall. For holds that open another way, the same angle is measured toward `d`: `incut_angle_deg = atan2(-facing . o, facing . d)`, with `o` the unit part of the wall normal across `d` (`wall_normal - (wall_normal . d) d`, normalized). For `up` the two formulas agree. |

The planner checks the conventions it can:

* `height_m` against `position[1] - wall_bottom_height`;
* `wall_angle_deg` against `wall_normal`;
* `slope_deg` and `incut_angle_deg` against `facing` (the incut toward the
  hold's opening direction);
* that all wall normals point to the same side.

If a writer changes a sign or a reference, these checks fail loudly. They
can't catch a placeholder that is consistent with itself, such as every hold
on one vertical plane. That is what rule 2 is for.

## Top level

| Field | Group | Type | Required | Meaning |
|---|---|---|---|---|
| `schema_version` | planning | string | yes | `"5.0"` |
| `units` | planning | string | yes | `"meters"` |
| `up_axis` | planning | string | yes | `"y"` |
| `wall_bottom_height` | planning | number (m) | yes | Y of the floor (the wall bottom) |
| `holds` | planning | array of Hold | yes, at least 1 | the route's holds |
| `start_hold_ids` | planning | array of string | yes, 1 or 2 | start holds. **Authoritative**: `is_start` is only informational. |
| `top_hold_id` | planning | string | yes | finish hold; the climb ends with both hands on it. **Authoritative.** |
| `height_reference` | quality | string | yes | how `wall_bottom_height` was found, e.g. `mesh_bottom_percentile` |
| `limitations` | quality | array of string | yes, may be `[]` | codes for limits that apply to the whole file. Each is printed as a warning and written to `beta.json`. |
| `source_file` | source | string | yes | mesh file the holds were measured on |
| `wall_object` | source | string | yes | mesh object or file of the wall |
| `wall_bottom_raw_min` | source | number or null | no | lowest raw mesh Y |
| `params` | source | object or null | no | the writer's settings |
| `analysis_mode` | source | string or null | no | e.g. `3d` |
| `wall` | source | object or null | no | how the writer's own frame maps to the file frame: `coordinate_frame`, `scale_m_per_unit`, `scale_reference`, `up_vector`, `up_orientation`, `reconstruction_to_glb`, `reconstruction`, and so on |
| `observations` | source | array or null | no | per-image detections (boxes, masks, colors, type proposals). Holds point to them with `observation_ids`. |
| `review` | source | object or null | no | review counts |
| `other_hold_objects` | source | array of string or null | no | holds of other routes (no geometry) |

## Hold

Every planning and quality key must be present, with `null` where the table
allows it. A missing key is an error, because it usually means a writer
changed its output.

### Planning fields

| Field | Type | Can be null | Units | Meaning |
|---|---|---|---|---|
| `id` | string | no | | unique id |
| `position` | [x, y, z] | no | m | hold center; the planner's contact point |
| `height_m` | number | no | m | `position[1] - wall_bottom_height` |
| `wall_normal` | [x, y, z] | no | unit | wall normal at this hold, toward the climber. Measured per hold, not one plane for the whole wall. |
| `wall_angle_deg` | number | no | deg | `asin(wall_normal.y)`; negative = overhang |
| `wall_kind` | `slab` / `vertical` / `overhang` / `roof` | no | | coarse wall class, checked against the angle (a mismatch is a warning) |
| `protrusion_m` | number | no | m | how far the hold sticks out of the wall (0 to 0.5) |
| `footprint_m` | [width, height] | no | m | extent on the wall (0 to 2 each) |
| `facing` | [x, y, z] | yes | unit | grip-surface normal |
| `slope_deg` | number | yes | deg | angle between `facing` and +Y |
| `incut_angle_deg` | number | yes | deg | + incut, - sloping, toward the opening direction (see the conventions) |
| `opening_direction` | `up` / `right` / `down` / `left` / `unknown` | yes | | which way the grip surface opens; `unknown`, `null` or no key = `up` (see the conventions). Optional key. Any other value is an error. |
| `edge_depth_m` | number | yes | m | usable lip depth (0 to 0.3) |
| `two_hands` | bool | yes | | whether both hands fit, which allows a match |
| `grip_area_m2` | number | yes | m^2 | grippable area (not used yet) |
| `hold_type` | string | yes | | classifier label: `crimp`, `jug`, `pinch`, `pocket`, `sloper` or `volume` from hold_detection. `null` or `unknown` means not classified. Chooses the default grip features when they are missing (see [Missing or unreliable data](#missing-or-unreliable-data)). |
| `hold_type_confidence` | number | yes | 0 to 1 | classifier score for `hold_type` |
| `mean_color` | [r, g, b] | no | 0 to 255 | for plots |
| `is_start`, `is_top` | bool | no | | informational; `start_hold_ids` and `top_hold_id` win |
| `flags` | array of string | no | | machine codes and human notes. Every `null` above needs a code here that says why. |

### Quality fields

| Field | Type | Can be null | Meaning |
|---|---|---|---|
| `geometry_reliable` | bool | no | `false`: the writer doesn't trust this hold's geometry. The planner then uses the default grip features and adds a warning. |
| `geometry_status` | string | no | how the geometry was obtained, e.g. `mesh_scan`, `multi_view`, `single_view` |
| `needs_review` | bool | no | `true`: a person should check this hold. The planner adds a warning and still uses the values. |
| `hold_type_source` | string | yes | what produced `hold_type`, e.g. the model name |

### Source fields

All are optional, and the planner ignores them.

| Field | From | Meaning |
|---|---|---|
| `n_faces`, `surface_area_m2`, `wall_like_area_frac`, `plane_inliers` | 0.1 | mesh-analysis diagnostics |
| `object_kind` | 4.0 | detected object class, e.g. `hold` |
| `observation_ids`, `observation_count`, `reference_frame_id` | 4.0 | the detections in `observations` this hold came from |
| `position_2d_normalized`, `size_2d_normalized` | 4.0 | box center and size in the reference image, 0 to 1 |
| `position_3d`, `height_3d`, `wall_normal_reconstruction` | 4.0 | position, height and wall normal in the reconstruction frame (`wall.coordinate_frame`, reconstruction units). `wall.reconstruction_to_glb` maps them to `position` and `wall_normal`. |
| `size_3d_m`, `aabb_volume_m3`, `volume_m3` | 4.0 | axis-aligned box size and volume. They are not the same as the wall-aligned `footprint_m` and `protrusion_m`. |
| `surface_normal` | 4.0 | meaning not agreed yet; hold_detection always writes `null` (see [open questions](#open-questions)) |
| `type_candidates` | 4.0 | all classifier proposals with their scores |
| `color_group_id`, `route_ids` | 4.0 | color grouping and route membership |
| `mesh_correspondence` | 4.0 | link to the nearest mesh vertex, with its distance |
| `ground_truth_match` | 4.0 | evaluation against labeled data |

### Not in 5.0 (exact copies)

| 4.0 field | Copy of |
|---|---|
| `position_glb` | `position` (same frame) |
| `position_3d_m` | `position_3d` times `wall.scale_m_per_unit` |
| `height_from_wall_bottom` | `height_m` |
| `is_finish` | `is_top` |

If a writer still writes them, the planner ignores them and lists them as
unknown fields. hold_detection still writes them; the mobile app places its
3D markers with `position_glb`. Whether 5.0 should accept these copies is
not decided yet.

`color_rgb` is listed as unknown too, but it is not a copy: hold_detection
writes the first observation's median color there, while `mean_color` is the
mean over all mask pixels.

## Flags and limitations

`flags` (per hold) and `limitations` (whole file) hold short machine codes.
`flags` may also hold human notes, which the planner doesn't parse.

| Code | Where | Meaning | What the planner does |
|---|---|---|---|
| `no_grip_surface` | flags | no grippable surface found on the mesh | uses default grip features |
| `grip_surface_metrics_unavailable` | flags | the grip features couldn't be measured | uses default grip features |
| `points_behind_wall` | flags | some hold points lie behind the fitted wall | warns, keeps the values |
| `scale_not_verified` | limitations | the metric scale wasn't checked against a known length (`wall.scale_reference` is null) | warns |
| any other code | limitations | e.g. `occluded_grip_metrics_unavailable` | warns |

Agree on a new code here before a writer uses it, so that the planner can
treat it as "use defaults" (`unreliable_flags` in `planner/config.py`) or
"warn only" (`warning_flags`).

## Missing or unreliable data

A hold's grip features fall back to defaults (`config.holds`) when:

* the value is `null`, or
* the hold has a flag listed in `unreliable_flags` (default:
  `no_grip_surface`, `grip_surface_metrics_unavailable`), or
* `geometry_reliable` is `false`, or
* `unreliable_above_height_m` is set and the hold is higher than that.

For each grip feature the planner then takes, in order:

1. the measured value, when none of the rules above applies;
2. the hold type's default, when `hold_type` is in the table below and either
   `hold_type_source` is `human` or `hold_type_confidence` is at least
   `type_min_confidence` (default 0.5, hold_detection's own `type_min_score`);
3. the generic default.

| Feature | Generic default | Effect |
|---|---|---|
| `facing` | +Y (flat top) | force cone points straight up |
| `incut_angle_deg` | 0 | neither incut nor sloping |
| `edge_depth_m` | 0.025 m | medium edge |
| `two_hands` | footprint width >= 0.12 m | match allowed on wide holds |

The type changes only the lip depth and the incut. `facing` and `two_hands`
always use the generic rule, because the type says nothing about the grip's
orientation, and the footprint is measured. The values are rough estimates
(`type_defaults` in `planner/config.py`) to tune on real routes:

| `hold_type` | `edge_depth_m` | `incut_angle_deg` | Hand capacity factor | Cone half-angle |
|---|---|---|---|---|
| `jug` | 0.050 | +20 | 1.86 | 41° |
| *(generic)* | 0.025 | 0 | 1.18 | 31° |
| `volume` | 0.030 | −20 | 1.14 | 26° |
| `pocket` | 0.020 | +10 | 1.08 | 36° |
| `pinch` | 0.020 | 0 | 1.00 | 31° |
| `sloper` | 0.020 | −30 | 0.76 | 23.5° |
| `crimp` | 0.012 | 0 | 0.68 | 31° |

The last two columns follow from the formulas in
[How the planner uses each feature](#how-the-planner-uses-each-feature) with the
default `mu_hand`, `incut_gain` and `sloper_gain`.

A measured value always wins over the type. The format checks only show that a
measurement is self-consistent, not that it is right. The wallC scans, for
example, measure every hold with grip geometry as a strong sloper (incut −30°
to −58°), even holds a person noted as jugs or footholds. They are LiDAR scans,
and the scanner can't see behind a hold's lip, so the space for the hand is
filled in. They don't come from our pipeline (SAM 3 and COLMAP). Once our own
pipeline produces 3D meshes, compare a few holds with tape measurements to see
whether its measurements can be trusted.

Flags in `warning_flags` (default `points_behind_wall`), `needs_review: true`,
and every code in `limitations` are reported, but the measured values are
still used. In 5.0 files the planner also warns when a grip feature is
`null` and the hold's `flags` is empty.

The output marks every hold that used defaults: `holds_using_defaults` in
`beta.json`, `*` in the move list, and an orange edge in the images.
`hold_default_sources` in `beta.json` says where each hold's defaults came
from: its `hold_type` (e.g. `jug`) or `generic`. Hold warnings are in
`hold_warnings`, and file warnings in `route_warnings`.

## How the planner uses each feature

* **Contact point**: `position`, spread by `match_offset_m` when two limbs share a hold.
* **Hand force cone**: axis `facing`, half-angle
  `atan(mu_hand) + incut_gain*max(incut,0) - sloper_gain*max(-incut,0)`.
* **Hand capacity**: the climber's 20 mm-edge force times
  `clip((edge_depth/0.020)^0.75, 0.25, 1.6)` times `(1 + 0.008*clip(incut,-60,30))`.
* **Feet**: toe cone around `facing` with `mu_toe`; heel hooks tilt the axis toward the wall; smears use the local wall normal.
* **Match**: needs `two_hands` (or the footprint rule when it is null).
* **Wall surface**: fitted through `position - 0.5*protrusion*wall_normal` and the
  slopes implied by `wall_normal` (quadratic in wall coordinates). It keeps the
  body in front of the wall and places smear spots.
* **Hold type**: chooses the lip depth and incut defaults when those grip
  features are missing or unreliable (see
  [Missing or unreliable data](#missing-or-unreliable-data)). It never
  overrides a measured value.

## Example

One hold from the wallC yellow scan, written as 5.0:

```json
{
  "id": "yellow_v3_holds.009",
  "position": [0.48905, 2.15579, -0.6666],
  "height_m": 2.178,
  "wall_normal": [-0.30542, -0.24959, -0.91893],
  "wall_angle_deg": -14.45,
  "wall_kind": "overhang",
  "protrusion_m": 0.0363,
  "footprint_m": [0.3902, 0.1604],
  "facing": [-0.46503, 0.57078, -0.67673],
  "slope_deg": 55.2,
  "incut_angle_deg": -54.11,
  "edge_depth_m": 0.025,
  "two_hands": true,
  "grip_area_m2": 0.001476,
  "hold_type": null,
  "hold_type_confidence": null,
  "mean_color": [222, 192, 104],
  "is_start": false,
  "is_top": false,
  "flags": [],
  "geometry_reliable": true,
  "geometry_status": "mesh_scan",
  "needs_review": false,
  "hold_type_source": null,
  "n_faces": 283,
  "surface_area_m2": 0.037908,
  "wall_like_area_frac": 0.089,
  "plane_inliers": 919
}
```

## Versions

| Version | Written by | Planner |
|---|---|---|
| 0.1 | `extract_holds.py`, today | read |
| 4.0 | hold_detection, before it moved to 5.0 | rejected: the message asks for 5.0 |
| 5.0 | hold_detection; `extract_holds.py` once updated | read |

A 0.1 file is a 5.0 file without `height_reference`, `limitations`,
`hold_type`, `hold_type_confidence`, `hold_type_source`, `geometry_reliable`,
`geometry_status` and `needs_review`. The planner reads it as unclassified
holds, with reliable geometry and nothing to review.

The version is `5.0` so that it sorts after both 0.1 and 4.0.

### Moving extract_holds.py from 0.1 to 5.0

* Write `"schema_version": "5.0"`, `"height_reference": "mesh_bottom_percentile"` and `"limitations": []`.
* Add to every hold: `"hold_type": null`, `"hold_type_confidence": null`,
  `"hold_type_source": null`, `"geometry_reliable"` (true unless the analysis
  knows the hold's geometry is wrong), `"geometry_status": "mesh_scan"` and
  `"needs_review"`.

### Moving hold_detection from 4.0 to 5.0

hold_detection now writes 5.0 with per-hold wall normals, a metric scale from
a measured reference length (`scripts/calibrate_planner_scene.py`), and `null`
plus `grip_surface_metrics_unavailable` for the grip features it can't
measure. A calibrated 3D `planner-input` scene passes the planner's checks.
Still open: the four copies below. Since 2026-12-21 (hold_detection branch
`simon`, uncommitted when written) `opening_direction` is `right`, `down` or
`left` when the mesh shows strong evidence or a person set it, and stays
`unknown` (= up) otherwise.

* Write `"schema_version": "5.0"`.
* Return unavailable numbers as `null` in every response, including
  `planner-input`, never as 0. (An API change briefly sent zeros with a
  `zero_filled_fields` list, which the planner can't tell from measurements.)
* Replace placeholders with measurements, or with `null` plus a flag (rule 2).
* Measure `wall_normal` per hold, and the scale against a known length. If the
  scale can't be checked, add `scale_not_verified` to `limitations`.
* Make `wall.up_orientation` and the limitations agree: not `calibrated` in
  one place and `gravity_not_estimated` in `wall.reconstruction.limitations`.
  Put every limitation that affects the planning fields in the top-level
  `limitations`.
* Leave out the four exact copies (not decided yet, because the mobile app
  uses `position_glb`; see [Not in 5.0](#not-in-50-exact-copies)).
* Keep `position` in the GLB frame, as now, with +Y up.
* Keep `hold_type`, and make `opening_direction` agree with `facing`.

### Changing the format

Before a writer changes field names, units, signs or meanings:

1. bump `schema_version` in the writer;
2. update `planner/schema.py` and this file;
3. regenerate the JSON Schema with `python -m planner.schema`.

The planner rejects a file with a version it doesn't know rather than guessing.

## Open questions

1. **`surface_normal`**: if it is the grip-surface normal, it is the same as
   `facing` and should be dropped. If not, what does it measure? hold_detection
   always writes `null` today, so the planner loses nothing by ignoring it.
2. **`opening_direction` values**: used since 2026-12-21, for the course
   deadline, and not yet agreed with Dias: `up`, `right`, `down`, `left`,
   `unknown`, in the climber's view of the wall (see the conventions). The incut of a hold
   that opens another way than up is measured toward that direction.
   `schema_version` stays `5.0`: files without such holds mean exactly what they
   meant before, and an older planner rejects a file with such a hold (its incut
   check fails) instead of misreading it.
3. **The four exact copies**: whether 5.0 should accept `position_glb`,
   `position_3d_m`, `height_from_wall_bottom` and `is_finish` (see
   [Not in 5.0](#not-in-50-exact-copies)).

Answered: hold_detection's `hold_type` labels are `crimp`, `jug`, `pinch`,
`pocket`, `sloper`, `volume` and `unknown`. They choose the default grip
features (see [Missing or unreliable data](#missing-or-unreliable-data)).
