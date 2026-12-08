# DeMoSearch web app: planner addendum

Status: 2026-12-07. This adds to the web app spec in hold_detection,
`docs/web-app-spec.md` (branch `simon`). For the planner parts (step 4,
step 5 and the result screen) this file replaces what the spec says. Every
other part of the spec still holds.

What changed since the spec was written:

- The plan now gives each limb's hold by its **full hold ID**, for the start
  and after every move. "Structured start contacts" is done (it was
  "Planned").
- The plan has everything needed to draw the **climber as a stick figure in
  3D** on the reconstructed wall. Recommendation: make a 3D result view
  with three.js (section 5).
- Send **no `budget`** (the default is now 500 states, the maximum). Wall C
  yellow needs about 360.
- New optional `style` field: `"dynamic"` makes the planner dyno whenever it
  can, for showing dynos in the demo. The default, `"static"`, dynos only
  where a route needs it.

## 1. The whole pipeline

```text
1. Frontal photo  ──POST /api/v1/analyses (2d)──►  hold boxes on the photo            ~26 s
2. 20-40 close-ups ─POST /api/v1/analyses (3d)──►  3D wall (wall.glb), 3D holds,      ~5 min
                                                    metric scale, up direction         (runs while the
                                                                                        climber picks)
3. Climber taps the route's holds, one or two start holds and one finish hold (2D IDs)
4. POST /api/v1/analyses/{3d id}/frontal-planner-input ──►  planner scene (3D IDs, metres, Y up)
                                                             + hold_map (2D ID ↔ 3D ID)
5. POST /planner/plans {"scene": ...} ──►  beta.json                                   ~0.5-2 min
6. App shows the plan: 3D view (wall.glb + stick figure), the move list, and the
   holds on the frontal photo
```

What the planner does in step 5, in short:

1. It fits a smooth wall surface through the selected holds (one surface per
   wall face), so the body stays in front of the wall.
2. It builds the climber's skeleton from the body profile: segment lengths,
   masses, joint limits and strength.
3. It searches move sequences with A*. Each candidate move is checked by
   optimizing the climber's pose: the joint angles and contact forces must
   balance the body within strength, friction and joint limits.
4. The cost of a move is the effort of its poses (joint torques, finger and
   foot loads, slip risk, awkward joint angles), plus penalties for stretching,
   moving the torso, and dynamic moves. Dynamic moves are tried only when no
   static move reaches the hold, and in the default `static` style each one
   costs extra, so a beta dynos only where static climbing is impossible or
   much harder.
5. It returns the cheapest sequence it found, with the optimized poses.

## 2. Step 4 · Plan (changes)

```http
POST /planner/plans
Content-Type: application/json

{"scene": <scene from step 3>}
```

or, for the demo's dyno mode:

```json
{"scene": <scene from step 3>, "style": "dynamic"}
```

- **Do not send `budget`.** The default is 500 search states (also the
  maximum). Wall C yellow needs about 360.
- `style` is optional: `"static"` (default) or `"dynamic"`. Any other value
  gives `422`.
- `body` stays optional; it defaults to the demo climber (1.70 m, 68 kg).
  Its fields are `name`, `height_m`, `arm_span_m`,
  `leg_length_m` (floor to hip joint, about 0.53 × height), `weight_kg` and
  `sex` (`male` or `female`). A profile form can come later.
- Measured on the laptop on 2026-12-08 (14 worker processes, the API's
  settings, run from the command line): wall C yellow 214 s, green 46 s,
  blue 135 s in the default style. `"style": "dynamic"` was faster on
  2026-12-07 (23-65 s) and has not been measured since.
  Plan for up to 4 minutes and show the elapsed time. The API has no
  progress counter.
- Timeout: 600 s. Then the job is `failed` with
  `error: "The planner exceeded the time limit."`
- The planner runs one job at a time and holds 4 jobs, the running one
  included. On `429`, wait for `Retry-After` seconds and try again.
- Statuses: `queued`, `running`, `succeeded`, `no_route`, `failed`.
  `succeeded` and `no_route` both come with `beta`.

## 3. beta.json: what the app reads

`format_version` is `"1.1"`. The planner bumps the major number (2.0) when
a field below changes meaning or disappears, and the minor number when fields
are added. Check the major number and ignore fields you do not know.

### Top level

| Field | Use |
|---|---|
| `format_version` | `"1.1"` |
| `betas` | the plans, cheapest first. The API asks for one, so read `betas[0]`. Empty when no plan was found |
| `best_partial` | only when `betas` is empty: the furthest the search got, same shape as a beta. Show it as "how far it got" |
| `search.message` | one line for the climber, e.g. `found 1 beta(s); best cost 28.12` or `search budget of 500 states exhausted before reaching the top` |
| `search.seconds`, `search.expanded` | timing and states searched (debug panel) |
| `stick_figure_segments` | pairs of joint names to connect with lines (the bones) |
| `smear_spots` | `{smear ID: [x, y, z]}`: positions of feet on the bare wall |
| `body` | the climber's segment lengths and strength (debug panel) |
| `holds_using_defaults`, `hold_default_sources`, `hold_warnings`, `route_warnings` | data-quality notes (debug panel). `hold_default_sources` gives where a hold's grip came from: a hold type (e.g. `jug`), `size` (from the hold's footprint) or `generic`. Today every hold uses default grip features, so do not flag holds one by one |
| `scene_scale` | the factor the planner scaled the scene by before planning (1.1115 on wall C, 1.0 elsewhere). Positions in beta.json are already back in the scene's frame, so they fit `wall_upright.glb` as they are; show it in the debug panel only |
| `config`, `route` | ignore |

### One beta

| Field | Use |
|---|---|
| `start.contacts` | where each limb starts (format below) |
| `start.pose` | the start pose (format below) |
| `moves[]` | the moves in order |
| `n_moves`, `total_cost` | summary; cost is in arbitrary units, do not show it to climbers |
| `start.state`, `moves[].state_after` | the same contacts as one text line with short IDs; for debugging only |

### Contacts

```json
"contacts": {
  "LH": {"hold_id": "hold_f5ee4d18c67a", "kind": "hand"},
  "RH": {"hold_id": "hold_0d5b0417772b", "kind": "hand"},
  "LF": {"hold_id": "smear(+0.90,-1.20)", "kind": "smear"},
  "RF": null
}
```

- The keys are always `LH`, `RH`, `LF` and `RF` (left/right hand/foot).
- `null`: the limb is free. A foot can be off (a flag), and after a `dyno`
  one hand is off until a later move grabs again.
- `hold_id` is a 3D hold ID from the scene, or a smear ID. Smear IDs start
  with `smear(` and are keys of `smear_spots`. Never parse them.
- `kind` is `hand`, `toe`, `heel` (heel hook) or `smear`.
- Two limbs can share a hold (a match, or a hand and a foot).

### One move

| Field | Use |
|---|---|
| `index` | 1, 2, 3, ... |
| `limbs` | the limbs that move: `["RH"]`, or `["LH", "RH"]` for a double dyno or both feet cutting |
| `to_hold` | target hold ID or smear ID; `null` when limbs come off (`foot_off`, `cut_feet`) |
| `contact` | `hand`, `toe`, `heel`, `smear` or `null` |
| `move_type` | see the table below |
| `labels` | technique names to show: `match`, `cut feet`, `dyno`, `deadpoint`, `heel hook`, `smear`, `flag`, `drop knee`, `high step`, `lock-off` |
| `contacts_after` | every limb's hold after the move (format above). Draw the step from this, not from `to_hold` alone |
| `mid_pose` | the pose halfway through the move, when the moving limb is in the air; `null` for some move types |
| `end_pose` | the pose after the move |
| `dynamic` | only for dynamic moves: `com_arc` (15 points of the body's center-of-mass path, [x, y, z]), `launch_speed` (m/s), `feet_cut`. For `cut_feet` it has only `swing_ratio` |
| `max_load` | the most loaded contact: `{"limb", "ratio", "pose"}`; ratio 0.79 = 79% of that contact's capacity. Optional "hardest grip" hint |
| `from_holds`, `to_hold_short`, `cost`, `label_details`, `to_hold_uses_defaults` | debug panel |

| `move_type` | Show as |
|---|---|
| `static` | reach |
| `match` | match (second hand onto the same hold) |
| `foot`, `heel`, `smear` | foot move (toe, heel hook, smear) |
| `foot_off` | foot off (flag) |
| `cut_feet` | cut feet |
| `deadpoint` | deadpoint: one hand jumps, the other limbs stay on |
| `dyno` | dyno: one hand catches, the other hand lets go, the feet stay on |
| `dyno_cut` | dyno: one hand catches, the feet cut loose |
| `full_dyno` | dyno: one hand catches alone |
| `double_dyno` | double dyno: both hands catch one hold |

### Poses

`start.pose`, `moves[].mid_pose` and `moves[].end_pose` have:

| Field | Use |
|---|---|
| `joints` | `{name: [x, y, z]}`, 40 named points in metres, in the **same frame as `scene.holds[].position` and `wall.glb`** |
| `com` | center of mass `[x, y, z]` |
| `forces_N` | contact force of each loaded limb, `[x, y, z]` newtons (optional force arrows) |
| `contact_ratios` | each loaded limb's load as a fraction of its capacity (optional colouring) |
| `pose_cost`, `terms`, `max_joint`, `max_contact`, `q` | debug panel; ignore `q` |

Joint names: `pelvis`, `lumbar`, `neck`, `head_top`, and for each side (`l_`
and `r_`) `shoulder`, `elbow`, `wrist`, `grip`, `fingertip`, `hip`, `knee`,
`ankle`, `heel`, `toe`. The `*_com` points (segment centres of mass) are not
needed for drawing. Draw the bones from `stick_figure_segments`; do not
hard-code them.

## 4. The frontal photo view

Keep it as described in the spec, with these changes:

- `hold_map` lists `{frontal_hold_id, hold_id}` pairs. Build a map from the 3D
  `hold_id` to the 2D hold to find the box of a planned hold.
- **Start:** draw `start.contacts` on the boxes, coloured by limb.
- **Moves:** number each move at its `to_hold` box, coloured by limb.
- **Smears** have no box. List them as text ("left foot smears on the wall").
- **No stick figure on the photo.** The photo's camera is known only in the
  reconstruction's frame, and the box alignment between the 2D and 3D
  analyses is not in the API response, so a projected figure would be off.
  Use the 3D view for the figure.

## 5. The 3D view (recommended)

The planner's whole output is 3D, and the app already gets the wall mesh
(`glb_url` from step 2). A 3D view shows what the photo cannot: the body,
reaches, flags, heel hooks and dyno arcs.

**Library: three.js.** It is the standard browser 3D library, loads GLB files
directly (`GLTFLoader`), and needs no extra server. The alternatives fit
less well: meshcat is driven from a Python process (the app would need a
Python server holding a websocket per viewer), and rerun is a logging and
debugging viewer that is awkward to style as a product screen.

**Coordinates.** The scene's hold positions, the pose joints, `com_arc` and
`smear_spots` are all in `wall.glb`'s frame: metres, Y up. three.js is Y up
too, so no transform is needed. Checked on wall C: the yellow and green
route holds lie within 1.4 cm of the mesh.

**Recipe:**

1. Load `glb_url` through the proxy with `GLTFLoader` (the proxy adds the
   token). The files are large (25 MB for wall C, 49 MB for wall A): show a
   loading bar.
2. Draw the route's holds as small spheres at `scene.holds[].position` (the
   scene from step 3). Mark the start and finish holds.
3. Draw a pose: a small sphere at each joint you use, and one line per pair
   in `stick_figure_segments`. WebGL draws lines 1 pixel wide; for thicker
   bones use `Line2` from `three/examples/jsm/lines` or thin cylinders.
   Colour `l_` bones and `r_` bones differently, matching the limb colours.
4. Step through the plan: start pose, then for each move its `mid_pose` (if
   not null) and its `end_pose`. Animate between them by moving each joint
   in a straight line over about 0.5 s. The bones stretch a little in
   between, which is fine for the demo.
5. For moves with `dynamic`, draw `dynamic.com_arc` as a dashed line.
6. Mark each limb's hold from the current step's `contacts` (`start.contacts`
   or `moves[i].contacts_after`): the hold's position, or `smear_spots[id]`
   for a smear.
7. Camera: aim at the centre of the route's holds, from about 3.5 m in
   front of the wall. For "in front", use the mean of the route holds'
   `wall_normal` with its Y part set to 0. Use `OrbitControls` so the
   climber can turn the view.
8. Show the move list next to the view, with "previous", "next" and "play"
   buttons. Clicking a move jumps to it.

## 6. No plan found

On `no_route`, `betas` is empty. Show `search.message`. If `best_partial` is
present, show it in the same viewer, titled for example "How far the planner
got". It has the same shape as a beta. `failed` has an `error` text and no
beta.

## 7. Decisions for the app (recommendations in bold)

1. Result screen: **3D view first, the frontal photo with numbered holds
   second (a tab)**, or 2D only as in the spec.
2. Stepping: **buttons and a move list, with a short animation between
   poses**, or a timeline slider, or both.
3. Poses per move: **in-between pose and end pose**, or end poses only.
4. Alternatives: **show only the best plan** (the API asks for one).
5. Body: **the default climber for the demo, a profile form later** (height,
   arm span, leg length, weight).
6. Data shown to climbers: **labels and move names; costs only in a debug
   panel**. Show `max_load` as "hardest grip: 79%" or not at all.
7. Waiting: **elapsed time and a spinner**. The planner has no progress
   counter yet; it can add one if needed.
8. Large GLB: **load as is for the demo**. If loading is slow on a phone,
   hold_detection could serve a simplified mesh.
9. Dyno mode: **a "Dynamic style" switch on the result screen, off by
   default**. Switching it sends a new plan request with
   `"style": "dynamic"`; keep both results so the climber can flip between
   them.

## 8. Still changing on the planner side

- Dynamic moves were reworked on 2026-12-07 (the launch check, and dynos
  where a hand lets go). Expect betas to change as the costs are tuned.
- Move elegance (smooth joint changes, hips close to the wall, body tension)
  is planned later.
- Every hold uses default grip features until hold_detection marks its mesh
  measurements as reliable (`geometry_reliable`).
- Wall C's scale: hold_detection's wall C is about 10% smaller than the real
  wall, and the planner now plans on a scene scaled up by 1.1115 (see
  `scene_scale`). Nothing changes for the app: positions in beta.json stay in
  the scene's frame.
- Grip from hold size, heel hooks near hip height and a higher dyno penalty
  (2026-12-08): wall C yellow and green are all static, blue opens with a
  double dyno to ring 2.
- Holding poses now keep the arms nearly straight, as climbers do; the
  sample betas made before 2026-12-08 show bent arms.
- Samples to build against: `beta.json` for wall C yellow, green and blue
  (current: `results/wallC_2026-12-08_final/static/`; both styles from
  2026-12-07 in `results/wallC_2026-12-07/`), the planner scene each was made from (the step 3 `scene`),
  and wall C's `wall_upright.glb`, whose frame they share. With these three
  files the 3D view can be built without running either API.
