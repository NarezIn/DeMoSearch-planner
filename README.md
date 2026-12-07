# DeMoSearch planner

## To do

- [ ] **Check on real routes.** Get at least 3 complete real routes as 5.0 files
      and load each one in the planner, which runs every check in the spec.
      Compare a few hold heights with tape measurements; they should agree
      within a few cm. (We have wallC yellow and wallC blue, both 0.1, so a
      third route is needed. hold_detection's 3D pipeline will supply 5.0
      scenes once its scale and up calibration is in place.)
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
- [ ] **Structured start position in `beta.json`.** Each move names its
      target by the full hold ID (`to_hold`), but the start is only the string
      `start.state`, e.g. `LH 005 RH 005 LF 002 RF 001`, made of short labels
      (the part after the last dot, else the last 6 characters). A client
      cannot map those back to holds reliably. Add the start contacts with
      full IDs, e.g. `"contacts": {"LH": "<id>", "RH": "<id>", "LF": "<id>",
      "RF": null}`, with smear spots by their smear ID. The demo web app needs
      it to draw the start.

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
climber's proportions.

```
pip install -r requirements.txt
python -m planner.cli tests/data/wallC_yellow_holds.json --body bodies/me.json --out results/
python -m planner.cli ROUTE --body bodies/climber_160.json --body bodies/climber_190.json --out results/
# settings for the scanned wallC routes (admissible heuristic, high holds use default grip features; slow):
python -m planner.cli tests/data/wallC_yellow_holds.json --config configs/real_routes.yaml \
    --body bodies/me.json --body bodies/climber_160.json --body bodies/climber_190.json --out results/
python -m pytest                      # all tests (the search tests take several minutes)
python -m pytest -m "not slow"        # fast tests only
```

Useful CLI options: `--budget N` (max states expanded), `--alternatives K`,
`--heuristic admissible|informed`, `--heuristic-weight W`, `--workers N`,
`--unreliable-above M` (grip features of holds above M meters fall back to defaults),
`--config my.yaml` (override any value in `planner/config.py`),
`--format gif|mp4`, `--no-images`, `--no-animation`.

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
   finish. Optionally supply a `body` profile and a search `budget`. The
   default is the demo body profile and 100 search states.
2. Save the `status_url` from the HTTP 202 response. Poll it about once per
   second until `succeeded`, `no_route`, or `failed`.
3. On success, `beta` contains the same data as the CLI's `beta.json`. Use
   each move's `to_hold` to highlight known holds in the paired GLB. Smear
   contacts can be looked up in `beta.smear_spots`. On `no_route`, show
   `beta.search.message` and any available `beta.best_partial`.
   On HTTP 422, check calibration and the selected hold IDs.

The worker runs one search at a time. The default timeout is 300 seconds,
configurable with `PLANNER_TIMEOUT_S`. A full queue returns HTTP 429 with
`Retry-After`. Use `PLANNER_API_ROOT` to change job storage. Finished results
remain available after restart. The existing CLI also supports rendering images,
GIFs, and video.

## Outputs (per climber, under `OUT/<route>/<climber>/`)

* `beta.json`: the cheapest beta and the alternatives. Each move has the limb,
  from/to hold, move type, every cost term, the most loaded contact, technique
  labels with the measured values behind them, and the optimized poses. It
  also lists the holds that used default grip features and where those came
  from (`hold_default_sources`: the hold type or `generic`), the hold and file
  warnings (`hold_warnings`, `route_warnings`) and the full config.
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
| `wall.py` | wall surface fitted through the holds, force cones and capacities of hand/toe/heel/smear contacts |
| `statics.py` | least-effort pose: joint angles and contact forces optimized together (SLSQP) under equilibrium, friction-cone, wall and joint-limit constraints |
| `moves.py` | states, neighbor generation, transition costs per move type, heuristics |
| `search.py` | lazy A* with k-best alternatives and a parallel edge evaluator |
| `labels.py` | technique labels (match, cut feet, dyno/deadpoint, heel hook, flag, drop knee, high step, lock-off) |
| `viz.py` | state images, animations, two-climber comparison |
| `config.py` | every weight and threshold, with comments; YAML overrides |
| `cli.py` | command line |

The route format is documented in `docs/route_format.md`.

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
