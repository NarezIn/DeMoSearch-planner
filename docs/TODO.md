# Planner: open work and settled questions

Moved from the README on 2026-12-22. Paths are relative to the repository root, and section names in
quotes refer to the README.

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
      reference betas (`docs/results_discussion.md`). A crossing term is a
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
