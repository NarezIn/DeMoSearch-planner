# DeMoSearch planner

## To do

- [ ] **Check on real routes.** Get at least 3 complete real routes as 5.0 files
      and load each one in the planner, which runs every check in the spec.
      Compare a few hold heights with tape measurements; they should agree
      within a few cm. Status on 2026-12-22: seven routes on four walls load
      and pass every check (`tests/test_schema.py` validates each
      `input/route_*.json` it finds): wall C yellow V3, green V1 and blue V5,
      wall B pink V1 and white V3, wall D white V1 and wall E yellow V4, from
      hold_detection's exports of 2026-12-21. A* reaches the top of all seven
      (see "Results"). hold_detection reported wall C's heights within about
      3 cm of the Polycam scans (2026-12-07); no tape measurements yet. wallA
      black has no feasible start (its start is tape on a side wall); it is
      set aside.
- [ ] **Load routes by hold_detection's API contract.** Build route loading
      against the contract, not against the sample files, and regenerate
      `schemas/route.schema.json` to match it. The contract is
      `FrontalPlannerInput` in hold_detection's
      `src/hold_detection/api_contract.py` and `docs/openapi.json` (endpoint
      `POST /api/v1/analyses/{3d id}/frontal-planner-input`).
      * The planner reads only `scene` (schema 5.0, units meters, up axis Y).
        `observations`, `frontal_camera`, `hold_map`,
        `unmatched_frontal_hold_ids` and `calibration` are for the app and for
        debugging.
      * `hold.position` is in the upright GLB frame (meters, Y up), and
        `height_m = position[1] - wall_bottom_height`.
      * The contract allows extra fields: read what the planner needs and
        tolerate the rest.
      * Handle null grip fields (flags `grip_surface_metrics_unavailable` and
        `no_grip_surface`), wall normals that vary within a route (the curved
        wall C), holds on another wall face, 80-94 cm volumes picked as holds,
        and picked tape marks. The wallA black start is tape on the right side
        wall, with a sideways normal: decide how the planner treats holds on
        another wall face.
      * Test files: hold_detection's `runs/calibrated/api_run/*.json` (full
        responses; use `.scene`) and `runs/calibrated/<wall>/route_*.json`
        (bare scenes, copied to `input/`). The bare scenes are 2-9 MB, mostly
        `observations`; the test fixtures in `tests/data/` have it emptied.
- [ ] **Review how smears are chosen.** At each foot move the search proposes
      smear spots on the bare wall near the ideal foot position, next to the
      real footholds, and scores every option by the pose solve: joint effort,
      contact loads, slip risk and awkwardness. A smear has lower friction
      (`mu_smear` 0.8) and half a toe's capacity (`smear_capacity_frac`), so
      it wins only when staying on a hold forces a stretched or twisted pose,
      and on steep overhangs slip risk usually rules it out. Worth checking:
      whether this picks smears where a climber would, the fixed friction,
      and that smear spots lie on a wall surface fitted through the holds,
      which ignores volumes and wall features.
- [ ] **Volumes.** hold_detection marks them `object_kind: volume`, and a
      climber can select them, but the planner treats a volume as one contact
      point at its centre with sloper-like type defaults. Fine for small
      volumes, wrong for big ones, which offer many hand and foot positions.
- [ ] **Move elegance (later).** The cost already rewards low joint effort,
      low contact loads, joints away from their limits, short reaches, little
      torso travel and static over dynamic moves. Candidate terms for
      elegance: joint-angle change between consecutive poses (flow), hips
      close to the wall, share of the weight on the feet (body tension), and
      the center of mass's margin inside the support. Adding a term is a few
      lines in `statics.py`/`moves.py`; choosing weights needs betas judged by
      climbers. Output the metrics in `beta.json` first, then weigh them.
- [x] **Measured grip features (hold_detection).** Done in hold_detection:
      it marks holds measured on the mesh `geometry_reliable: true` (wall C:
      324 of 769 holds), corrects their incuts for the camera's tilt, and
      since 2026-12-21 writes each hold's opening direction
      (`opening_direction`; the incut is measured toward it) and caps the
      edge depth at the hold's protrusion. The planner uses these measured
      values (see `docs/route_format.md`); other holds still use type or size
      defaults (see "Hold rules").
- [ ] **Wall scale: tape-measure wall C's bolt spacing.** The spacing of
      0.1694 m was fitted to the Polycam scan (see "Wall scale"), and
      hold_detection now uses it too. Walls B, D and E were exported with the
      same spacing, assumed to be the same gym's grid. Replace it with a tape
      measurement, in hold_detection's `--bolt-spacing-m` and here in
      `holds.bolt_grid_spacing_m`.
- [ ] **Tune on the reference betas.** The yellow and green references touch
      every hold on purpose, which a climber does not need to do, so their
      move count (13-15 against the planner's 6) is not a target. Use them to
      check that the model accepts each move, and blue (the moves actually
      climbed) for move choices. Hand travel (`moves.w_travel`, off) would
      push the planner toward touching every hold; leave it off unless
      overlong reaches show up (see "Reference betas").
- [ ] **Crossed limbs.** Nothing in the cost or the checks keeps hands or
      feet from crossing. On 2026-12-22, 26-39% of each planner's held
      positions had crossed hands or feet, against 0-13% in the wall C
      human betas (`docs/results_discussion.md`). A crossing term is a
      candidate; not built or tested.
- [ ] **Double dyno to two holds.** A double dyno now lands both hands on one
      two-hand hold. Both hands catching two different holds is not
      generated yet.

## Settled with Diaz

- Schema 5.0 in `docs/route_format.md`: the three groups of fields, the 4.0
  copies, "measured or null, never a placeholder", and the version string.
- The open questions at the end of `docs/route_format.md`.
- The flag and limitation codes.
- hold_detection writes 5.0 and returns unavailable numbers as `null`
  (hold_detection pull request #2).
- `extract_holds.py` moved into hold_detection as
  `hold_detection.scene.extract_holds` (2026-12-06); the mesh-processing
  repository is retired.

## About

Plans personalized bouldering beta: given a route JSON (holds with 3D
positions and grip features, written by hold_detection's 3D pipeline or its
`extract_holds` module; see `docs/route_format.md`) and a
climber's body profile, it searches for the cheapest sequence of moves with
A* and a physics-based cost, and draws it as a stick figure with the
climber's proportions. Sampling solvers from stable-worldmodel can plan
instead of A*, on the same model and cost (see below).

```
pip install -r requirements.txt
python -m planner.cli tests/data/route_yellow_v3.json --body bodies/me.json --out results/
python -m planner.cli ROUTE --body bodies/climber_160.json --body bodies/climber_190.json --out results/
# settings for the scanned wallC routes (admissible heuristic, high holds use default grip features; slow):
python -m planner.cli tests/data/route_yellow_v3.json --config configs/real_routes.yaml \
    --body bodies/me.json --body bodies/climber_160.json --body bodies/climber_190.json --out results/
python -m pytest                      # all tests (the search tests take several minutes)
python -m pytest -m "not slow"        # fast tests only
```

Useful CLI options: `--budget N` (max states expanded), `--alternatives K`,
`--heuristic admissible|informed`, `--heuristic-weight W`, `--workers N`,
`--style static|dynamic` (climbing style; see "Dynamic moves"),
`--unreliable-above M` (grip features of holds above M meters fall back to defaults),
`--config my.yaml` (override any value in `planner/config.py`),
`--format gif|mp4`, `--no-images`, `--no-animation`.

Alternative planners (optional, `pip install -r requirements-solvers.txt`):
`--planner cem|icem|mppi|ps` (sampling solvers from stable-worldmodel, run as
model-predictive control on the same physics), `--planner sgd|adam|pgd|auglag`
(EXPERIMENTAL gradient solvers on a simplified surrogate of the physics),
`--seed N`, `--solver-config my_solvers.yaml`. A* stays the default. See
`docs/planner_selection.md`. `python -m planner.compare_planners` compares the
planners over routes, bodies and seeds; `python -m planner.beta_grid` then
draws their betas side by side, move by move, and `python -m planner.photo_report`
draws them on the route photos (see each module's docstring).

## Results

`docs/results_discussion.md` (a draft for the course report) states what the
2026-12-22 comparison found and why. Every planner lowers the cost it is
given, and A* reached the top of all seven routes, but most betas are not
ones a climber would choose: they take fewer, longer moves than the human
betas, and hands or feet often cross. The cost has no term for crossed limbs,
stability or elegance, and its weights and terms were set by hand: seven
routes and three human betas are too little data to learn them from.

## Data

The route files, the results and the photos are not in this repository (the
folders are git-ignored). They are on Google Drive:
[`for-report/planner-data`](https://drive.google.com/drive/folders/1bsia5KknBB14_2ZzS5ixtczGhQtCD0VG?usp=drive_link).
In that folder, the input folder is `input/` and the output folder is
`results/`, named as here, so the paths in this README, `docs/AGENT_LOG.md`
and `docs/results_discussion.md` also hold there.

Inputs:

| What | Where |
|---|---|
| Route files, schema 5.0 (`route_<route>.json`): one route's holds with 3D positions, grip features, start and top holds; written by hold_detection (`planner-input`, `frontal-planner-input`) | `input/`: wall C yellow V3, green V1 and blue V5; wall B pink V1 and white V3; wall D white V1; wall E yellow V4 |
| Route photos with the holds numbered | `input/route_<route>.png` (wall C) |
| Earlier versions of the route files | `input/<date>/` |
| hold_detection's summaries of the 2026-12-21 wall C exports (scale, reliable holds, opening directions, capped edge depths) | `input/**/hold_detection_export_report_*.json` |
| Human betas of the wall C routes, written by the climber who climbed them | `results/wallC_2026-12-07/static/route_<route>/correct_betas/` |
| Body profiles: `me.json` (measured height, arm span and weight; a typical climbing coach's strength values, not measured) and two made-up climbers | `bodies/` (in this repository) |
| Small copies of two route files for the tests (`observations` emptied) | `tests/data/` (in this repository) |

Outputs:

| What | Where |
|---|---|
| One planner run: `beta.json`, `moves.txt`, state images, animation (see "Outputs") | `results/<run>/<route>/<body>/` |
| The final comparison (2026-12-22): seven routes, A* and five solvers, three seeds | `results/planner_comparison_2026-12-22/`: `summary.md`, `results.csv`, `plots/`, `side_by_side/`, `analysis/`, `beta_grid/review.html`, report figures in `beta_grid/report/` and `beta_grid/report_photo/` |
| Earlier runs (tuning and checks) | the other `results/` folders; each is cited by its `docs/AGENT_LOG.md` entry |
| HTTP API jobs | `results/api/` |

## HTTP API for the 3D demo

Run this service on the same machine as the wall API. It uses CPU workers and
stores jobs under `results/api` by default. Start one Uvicorn process from the
repository root.

```bash
python -m pip install -r requirements-api.txt
export PLANNER_API_TOKEN="$(python -c 'import secrets; print(secrets.token_urlsafe(32))')"
python -m uvicorn planner.api:create_app --factory --host 127.0.0.1 --port 8001
```

Swagger is at `http://127.0.0.1:8001/docs` and OpenAPI JSON is at
`/openapi.json`. Use `Authorization: Bearer <PLANNER_API_TOKEN>` for both
operations. Set the token in the app configuration. For a phone on the same
network, use a reachable address and bind the service to that interface.

1. Send `POST /plans` with `{"scene": scene}`, where `scene` is the metric,
   Y-up route scene from `planner-input`. Include one or two start holds and a
   finish. Optionally supply a `body` profile, a search `budget` and a
   climbing `style`. The defaults are the demo body profile, 500 search states
   (also the maximum) and `"static"`; `"dynamic"` makes the beta dyno whenever it
   can, for a demo (see "Dynamic moves").
2. Save the `status_url` from the HTTP 202 response. Poll it about once per
   second until `succeeded`, `no_route`, or `failed`.
3. On success, `beta` contains the same data as the CLI's `beta.json`. Use
   each move's `to_hold` to highlight known holds in the paired GLB. Smear
   contacts can be looked up in `beta.smear_spots`. On `no_route`, show
   `beta.search.message` and any available `beta.best_partial`.
   On HTTP 422, check calibration and the selected hold IDs.

The worker runs one search at a time, with the CLI's settings for
`--heuristic informed --alternatives 1` and the CLI's default number of worker
processes (CPU count - 1, at most 14; set `PLANNER_WORKERS` to change it). The
default timeout is 600 seconds, configurable with `PLANNER_TIMEOUT_S`; a job
that runs out of time is stopped with all its worker processes. A full queue returns HTTP 429 with
`Retry-After`. Use `PLANNER_API_ROOT` to change job storage. Finished results
remain available after restart. The existing CLI also supports rendering images,
GIFs, and video.

## Outputs (per climber, under `OUT/<route>/<climber>/`)

* `beta.json` (`format_version` 1.2): the cheapest beta and the alternatives.
  The start and every move give each limb's hold by its full ID
  (`start.contacts`, `moves[].contacts_after`: `{"hold_id", "kind"}` or null
  for a free limb). Each move has the limb,
  from/to hold, move type, every cost term, the most loaded contact, technique
  labels with the measured values behind them, and the optimized poses (40
  named 3D joint points each; `stick_figure_segments` lists the bones). It
  also lists the holds that used default grip features and where those came
  from (`hold_default_sources`: the hold type or `generic`), the hold and file
  warnings (`hold_warnings`, `route_warnings`), the full config, and which
  planner made it (`planner`: name, seed, runtime, effort counters).
* `moves.txt`: the printed move list, e.g.
  `1. RH to 010 (static, cost 3.2, max load: LH 64%)`. `*` marks holds with
  default grip features.
* `beta_1/state_XX_*.png`: one image per state (3D view, front view, side view).
* `beta_1.gif` (or `.mp4`): animation interpolating between the optimized poses,
  with the center-of-mass arc of dynamic moves.
* With two or more climbers: `OUT/<route>/compare.png` and `compare.gif`.

## Modules

| Module | Role |
|---|---|
| `schema.py` | route format (Pydantic), validation, defaults for missing features; `python -m planner.schema` regenerates `schemas/route.schema.json` |
| `body.py` | body profile, segment lengths and masses (de Leva 1996), kinematic chain with analytic Jacobians, joint limits, strength-derived torque and force limits |
| `wall.py` | wall surface fitted through the holds (one surface per wall face), force cones and capacities of hand/toe/heel/smear contacts |
| `statics.py` | least-effort pose: joint angles and contact forces optimized together (SLSQP) under equilibrium, friction-cone, wall and joint-limit constraints |
| `moves.py` | states, neighbor generation, transition costs per move type, heuristics |
| `search.py` | lazy A* with k-best alternatives, a parallel edge evaluator and the static check after the search |
| `labels.py` | technique labels (match, cut feet, dyno/deadpoint, heel hook, flag, drop knee, high step, lock-off) |
| `viz.py` | state images, animations, two-climber comparison |
| `config.py` | every weight and threshold, with comments; YAML overrides |
| `cli.py` | command line |
| `reference.py` | reads a beta written by a person (reference beta) and replays it with the planner's model |
| `planners.py` | one interface for every planner (`--planner`): A* or a stable-worldmodel solver |
| `solvers/` | the stable-worldmodel planners as model-predictive control on the same physics (`physics_model.py`, `env.py`, `mpc.py`), the experimental surrogate for the gradient solvers (`surrogate.py`), their settings (`config.py`) |
| `compare_planners.py` | runs every planner over routes, bodies and seeds; `results.csv`, `summary.md`, plots, side-by-side pages |
| `beta_grid.py` | a comparison's betas side by side, move by move: review page and report figures |
| `photo_report.py` | the betas drawn on the route photos (each photo's camera fitted from hold_detection's data) |
| `api.py`, `api_worker.py` | HTTP API for the 3D demo and its worker |

The route format is documented in `docs/route_format.md`.

## Reference betas

A reference beta is a route's beta written by a person, to compare with the
planner's beta and, later, to tune the cost weights on. The format is the one
of `results/wallC_2026-12-07/static/route_blue_v5/correct_betas/blue_v5_correct_beta.json`
(in the output data, see "Data");
the fields the planner reads are in `planner/reference.py`'s docstring.

```bash
python -m planner.reference input/route_blue_v5.json REFERENCE.json --body bodies/me.json [--beta beta.json]
```

It replays the reference move by move with the planner's model and prints each
move's type and cost as the search would cost it, or why the model rejects it
(out of reach, a position that cannot be held, a jump that needs too much
strength). Steps that change several limbs are split into planner moves:
setup foot moves first, then the named limb, then other changes such as a foot
coming off to flag. A rejected move points at the model or its inputs (scale,
grip defaults), an accepted reference that costs less than the planner's beta
at the search. With `--beta` it also counts how many of the reference's
placements (limb to hold) the planner's beta repeats in the same order.

### What the wallC references showed (2026-12-07)

Static style, informed, 300 states, scale corrected, straight arms on:

| Route | Reference | Rejected by the model | Planner's beta | Placements repeated |
|---|---|---|---|---|
| yellow | 14 moves, cost 82.9 | 1 (reach pose at 85% shoulder torque, starting-pose dependent) | 6 moves, 37.7 | 3 of 13 |
| green | 15 moves, cost 80.7 | 0 | 6 moves, 40.3 | 3 of 14 |
| blue | 7 steps | 2 catches over grip capacity (generic 25 mm edges) | none in 300 states | - |

* The yellow and green references touch every hold on purpose (the climber
  says this is not needed), so fewer moves in the planner's beta is not
  wrong in itself. Per move the costs are alike (about 6). The references use nearly every
  hold and move the feet often; the planner skips holds. Every additive term
  (moves, mid and end pose costs, stretch, shift) is larger for the green
  reference than for the planner's beta, so no reweighting of them prefers
  the reference. Peak loads per move are alike too (about 0.8 at most in both),
  so a convex "over comfort" load term does not separate them either.
* Hand travel does: the planner moves a hand 0.6-1.5 m per move, the
  references 0.2-0.9 m. With `moves.w_travel` (cost w * distance^2), the
  references cost less than the planner's current betas from w = 19 (green)
  and 23 (yellow). At w = 20 the search no longer reaches the top in 300
  states: the heuristic does not count travel, and human-like betas are 13-15
  moves long.
* Hold types from the classifier's candidates (majority vote when
  `hold_type` is "unknown") made green open with a double dyno and rejected
  two yellow reference moves on slopers: not used.

## Hold rules

Added on 2026-12-08 after checking the wallC betas against the route photos
(`input/route_*.png`), where the planner treated a 37x24 cm flake like a 7x6
cm chip, put a hand and a heel on one 16x12 cm jug, and kept a "heel hook"
1.5 m below the hands.

* **Grip depth from hold size.** When a hold has no trustworthy measured lip
  depth and no confident type, the depth is `size_depth_frac` (0.25) times
  the smaller side of its footprint (`footprint_m` in the route file, at the
  corrected scale), kept within 10-50 mm: a 7x6 cm chip gets 15 mm (hand
  capacity 0.81x the 20 mm edge), a 13x12 cm jug 30 mm (1.36x), holds of 20
  cm or more 50 mm (1.6x, the cap). The order is: measured, hold type, size,
  generic 25 mm. `hold_default_sources` says `size` for these holds. The
  incut stays generic (0): size says nothing about slopers.
* **Two hands from size** when the grip geometry is unreliable (larger side
  at least 12 cm), not hold_detection's `two_hands`, which marks 7x6 cm chips
  as two-hand holds.
* **A hand and a foot share a hold** only if its larger side is at least
  `rules.hand_foot_share_min_m` (20 cm).
* **Heel hooks stay near hip height.** Every pose with a heel hook keeps the
  heel at most 15 cm below that leg's hip (`search.heel_min_above_hip_m`, a
  constraint of the pose solve); before, only the hold had to be that high
  when the heel went on. A heel may turn into a toe on the same hold (rock
  over onto it).
* **The top hold always takes two hands**, whatever its size: the climb ends
  with a match.

Side effect: with holds up to 1.6x the 20 mm edge, catches that failed on the
generic 25 mm edges now pass, so jumps got easy: with `dynamic_penalty` 5,
wallC yellow ended with a double dyno to the top. The penalty is now 20 (see
"Climbing style"). Jumps are not limited further: blue's jump from the start
to ring 2 is one climbers do. Replaying the blue reference still rejects the
one-hand hang on ring 1 after the climber's jump (104% of grip capacity) and
the deadpoint catch on the top (95%); the climber's 20 mm hang
(`max_hang_20mm_added_kg`) is not measured yet.

## Straight arms at rest

Climbers hang on straight arms between moves and bend them only to move:
held on bent arms the biceps tire fast. The pose cost adds
`w_bent_arm * sum (elbow bend / bent_arm_ref_deg)^2` over the hands on holds,
only in poses held between moves (no limb reaching). With it, the median
elbow bend in the wallC reference poses drops from 130 deg (yellow), 45
(green) and 8 (blue) to 2-5 deg, at almost no cost elsewhere.

## Wall scale

hold_detection scales its scene from the wall's bolt grid. It used to assume
15.24 cm (6 in) between bolts. Matched hold by hold with the Polycam LiDAR scan, wall
C (grid type `horizontal_rows`) comes out 0.900x real size (22 holds, 3 cm
mean residual), so the climber looked 11% too big. Instead of shrinking the
body (gravity, strength and the fixed thresholds in meters would not shrink
with it), the planner scales the scene: `holds.bolt_grid_spacing_m` gives the
real spacing per grid type, and every hold position (about the wall's bottom),
height, protrusion, footprint and measured edge depth is multiplied by
real / assumed spacing. Physics runs in true meters; positions in beta.json
are mapped back (`Route.to_scene`) so they still fit `wall_upright.glb`, and
`scene_scale` records the factor. The route warnings say when it applies.
Grid types not in the table (wall A's diagonal grid) are left as they are.

hold_detection now uses 0.1694 m itself (its commit f1799b0) and records it in
`scale_calibration.spacing_m`, so for its current files the factor is 1 and
nothing is scaled; the correction applies only to files exported before.

## Search heuristics

* `admissible` (default): remaining moves (from the climber's maximum reach)
  times a provable minimum move cost. A* then returns the cheapest beta.
  Pose costs cannot be bounded tightly in advance, so this estimate is weak
  and the search explores almost like Dijkstra: fine for short synthetic
  routes, too slow for real ones within a few hundred states.
* `informed`: remaining height divided by a typical rise per hand move, times a
  typical move cost calibrated on the start pose. It finds betas in tens of
  states instead of thousands, but the result is not guaranteed to be the
  cheapest.
* With `informed`, progress blends the higher hand's height with the body's
  height (center of mass of the optimized pose, `informed_com_weight` 0.5), so
  moves that bring the body up count as progress, not only hand moves.
* The `informed` estimate is multiplied by `search.informed_scale` (1.4, since
  2026-12-21). The route files exported that day made start poses cheaper, so
  the typical move cost fell (wallC green 4.74 to 3.33) and the estimate with
  it. The search then spread out like the admissible one: yellow and green
  found no beta in 500 states. With 1.4, yellow, green and blue reach a beta
  in 39, 91 and 3 states (`results/astar_hweight14_2026-12-21/`; blue's beta is
  the same as with 1.0). A larger estimate makes the search greedier, so the
  beta may cost more than the cheapest; the static check (below) covers that
  only for jumps. An estimate that calibrates itself, or an anytime search
  that lowers the scale step by step, would replace this number; neither is
  built.

## Wall faces

The route file has no wall mesh, so the planner fits a smooth surface
through the holds (their wall points and wall normals) to keep the body in
front of the wall and to place smear spots. Holds whose wall normals point
in clearly different directions (more than `wall.face_split_deg`, 30°, apart)
are split into faces, e.g. the two sides of an arete on wallC yellow, and
each face gets its own surface (curved with at least 6 holds, else a plane).
Faces that stick out are joined by a smooth maximum, inside corners by a
smooth minimum, and each face fades out beyond 0.3 m from its holds. On
wallC yellow (9 holds on the left face, 4 on the right) one surface missed
the holds' wall points by up to 6.5 cm and its normals were off by 29°
(median); two faces miss by at most 2.3 cm, with normals off by 11° (median).

## Dynamic moves

The planner takes **the least dynamic move that works, judged for each
hold**: a static move if one reaches the hold; otherwise a one-hand jump,
tried in the order of the table below (`deadpoint` to `full_dyno`, the first
that works is kept); a `double_dyno` only to a hold that no one-hand move
reaches. Between different holds the cost decides. Climbers use both kinds of
jump: on wallC blue a one-hand dyno to ring 1 and a double dyno to ring 2 are
both real betas. This order is the project's preference (the user's choice,
2026-12-21), not a rule of climbing.

| `move_type` | What happens |
|---|---|
| `deadpoint` | one hand catches the hold; every other limb stays on |
| `dyno` | one hand catches; the other hand lets go (it grabs again later); the feet stay on |
| `dyno_cut` | one hand catches; the other hand stays; the feet cut loose |
| `full_dyno` | one hand catches alone; the other hand and the feet come off |
| `double_dyno` | both hands catch one two-hand hold; the feet stay on if they can, else cut |

After a `dyno` or `full_dyno` the free hand grabs a hold before the other
hand moves again.

### Static check after the search

The order above is judged one hold at a time. It does not compare a jump with
a static sequence through other holds, and with the informed heuristic the
search returns the first betas it completes, so a beta could still jump where
static climbing costs less. On 2026-12-21 wallC blue ended with a double dyno
to the top (cost 31.1) although a static finish through hold 8 cost about 30.

So after the search (`search.static_check`, on by default) each jump of each
beta is checked. From the position before the jump, a search with static
moves only (at most `search.static_check_budget`, 150 states) looks for the
top or a later position of the same beta. What it keeps is set by `search.static_check_rule`:

* `any` (the default since 2026-12-22): the static way replaces the jump
  whenever one is found, at any cost, so a jump stays only where no static way
  was found within the budget. The planner cannot know whether the setter
  meant a jump; this rule assumes static climbing wherever it is possible.
* `cheaper` (the rule before): the static way replaces the jump only if it
  plus the rest of the beta costs less than the jump plus the rest.

Betas are then ranked by cost again. The solvers use the same check with
their own search. Every check is listed in `beta.json` under
`search.static_check`.

wallC blue, 2026-12-21 (rule `cheaper`; route files from hold_detection with the opening
direction and the depth cap, `bodies/me.json`, informed heuristic, 500 states,
1 beta, 14 workers; `results/astar_static_check_2026-12-21/`):

| | Before | With the static check |
|---|---|---|
| moves | double dyno to ring 2, left heel on ring 1, double dyno to the top | double dyno to ring 2, left heel on ring 1, left hand to hold 8, right foot smear, left hand to the top, right hand matches |
| cost | 75.27 | 74.24 |
| time | 41 s (23 states) | 41 s + 112 s for the check |

The check of the first double dyno takes most of the 112 s: no static way
exists from the start, so that search uses its whole budget of 150 states.
The climber's finish (right hand on hold 8, then a jump with the left hand to
the top) is still rejected: the catch on the top needs 105% of its capacity,
and the top hold has default grip features.

### Climbing style

`rules.style` (CLI `--style`, API `style`) sets how readily a beta dynos.
Dynamic moves are still generated only for holds no static move reaches
(usually by skipping a hold); the style sets what they cost:

* `static` (default): the cost is multiplied by `dynamic_multiplier` (2.5)
  and every dynamic move adds `dynamic_penalty` (20, about four static
  moves), so a beta dynos only where static climbing is impossible or costs
  much more.
* `dynamic`: `dynamic_style_multiplier` (1.0) and no penalty, so the beta
  dynos past holds whenever it can. Meant for showing dynos in the demo.

Costs of the two styles are not comparable. `static` on 2026-12-08 (wallC,
informed heuristic, 500 states, 1 beta, 14 workers, scale correction and hold
rules; results in `results/wallC_2026-12-08_final/`); `dynamic` on 2026-12-07,
before the hold rules (`results/wallC_2026-12-07/`):

| Route | `static` | `dynamic` (2026-12-07) |
|---|---|---|
| yellow | all static, 6 moves; 361 states, 214 s | opens with a double dyno past a hold; 23 states, 23 s |
| green | all static, 7 moves; 67 states, 46 s | opens with a double dyno; 21 states, 30 s |
| blue | double dyno from the start to ring 2, then static; 187 states, 135 s | three double dynos; 137 states, 65 s |

With `dynamic_penalty` 5, yellow ended with a double dyno to the top once the
hold rules made big holds easy to catch.

The launch check has two phases: the legs drive and the arms pull while the
center of mass travels `push_distance_m` (0.45 m) toward the landing, then it
flies the rest of the way. Every limb on the wall helps the push (the
catching hand too, until it lets go), and the push force may use 90% of
the climber's strength (`launch_limit` 0.9: a launch is a brief all-out
effort, but the strengths are estimates); the catch keeps the 0.8 safety
limit. wallC blue's two launches use 66% and 78%. Before 2026-12-07 the whole rise counted as flight after a 0.25 m
push, which asked 2-8 times the available force for wallC blue's dyno.

