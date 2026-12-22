# Choosing the planner (A* or a stable-worldmodel solver)

Status: 2026-12-18, DRAFT: needs team review. For the web app (another repo)
and anyone running the CLI. A* stays the default and the baseline; nothing
changes for a client that does not send the new fields.

## What the planners are

| `planner` | What it does | Status |
|---|---|---|
| `astar` (default) | A* search over contact states. Every move is scored with the pose optimization. | baseline |
| `cem` | Cross-Entropy Method, run as model-predictive control (MPC) | sampling |
| `icem` | improved CEM (colored noise, keeps some elites between iterations) | sampling |
| `mppi` | Model Predictive Path Integral | sampling |
| `ps` | Predictive Sampling (one round of random perturbations, keep the best) | sampling |
| `sgd`, `adam` | gradient descent on a simplified surrogate of the physics | EXPERIMENTAL |
| `pgd` | projected gradient descent over (limb, hold) choices, on the surrogate | EXPERIMENTAL |
| `auglag` | augmented Lagrangian on the surrogate, with "target on a hold" and reach limits as constraints | EXPERIMENTAL |

The solvers come from the `stable-worldmodel` library, version 0.1.1 (pinned
in `requirements-solvers.txt`). They are optional: A* runs without them.

The MPC planners work like this:

1. Plan `horizon` moves ahead (default 5).
2. Execute the first move with the real physics. For CEM, iCEM and MPPI this is
   the first move of the cheapest sequence the physics scored during the
   replan. The library would return the mean of its samples; after snapping,
   that mean's first move was often never scored and often invalid. Set
   `mpc.execute: mean` to get the library's behavior.
3. Plan again from the new position.
4. Stop when both hands are on the top hold. The run is a failure if any of
   these happens first:
   - `max_moves` moves (default 40) were made;
   - 6 executed moves in a row were rejected (3 at first; the experimental
     planners learn which moves the physics rejects only by trying them);
   - the time limit was reached.

**One action** is 10 numbers: 7 choice scores (the highest wins), a target
point (2 numbers) and toe or heel (1). The choices are:

- `LH`, `RH`, `LF`, `RF`: move that limb to the target point. The target is
  relative to where the limb is. It can be at least 0.7 × the hand span away
  for a hand, and at least 0.8 × the leg reach for a foot, in each direction;
  at each position the box widens until it reaches every hold and smear spot
  A*'s move generator offers that limb there. The target snaps to the nearest
  hold that A*'s move rules allow for that limb, within 25 cm; for a foot,
  A*'s smear spots count as targets too. A hold A* reaches only with a double
  dyno counts as a target of either hand. On a hold where A* allows both, the
  toe-or-heel number picks toe or heel hook. A foot with nothing near the
  target may smear there, using A*'s smear rules. Otherwise the action is
  invalid.
- `LF_off`, `RF_off`: take that foot off the wall (A*'s `foot_off` move).
- `cut_feet`: both feet off (A*'s `cut_feet` move).

**Same options as A*** (the user's rule, 2026-12-21): give the solvers every
move A* can make, and never steer them toward a known beta. Checked with the
tests in `tests/test_solvers.py`, and on wall C: at the 41 positions of A*'s
three betas, every one of the 1019 moves A*'s generator offers can be made by
some action. Before that day the target box was fixed, a double dyno was only
offered as the fallback of a one-hand move to the same hold, a foot always took
the toe, and a foot aimed near a hold could not smear: the solvers could not
make the first two moves of A*'s blue beta (a double dyno 1.76 m up and a heel
hook 1.40 m up). A first fix for the smears, an extra action number that made a
foot smear when positive, gave every foot action a 50% smear prior: CEM's one
blue run with it made 8 smears in 16 moves. It was replaced the same evening by
making A*'s smear spots snap targets. The rules that decide which moves are legal and which dyno is
preferred are A*'s (`planner/moves.py`), the same for every planner.

**Start.** A* searches from every start position (up to 8 foot placements).
The solvers get the same choice: before the climb they plan once from each
start (a fresh solver, same seed) and start from the one whose start cost +
plan cost is lowest. On wall C yellow, A*'s beta starts from the fifth
cheapest start; before 2026-12-21 the solvers always took the cheapest. pgd
still takes the cheapest.

**Aiming.** A hand goes to the nearest hold it may move to, wherever its
action aims; a foot only to a hold or smear spot within 0.25 m of the aim
(`env.snap_radius_m`), otherwise it smears at the aim if the smear rules allow.
Until 2026-12-22 hands needed a hold within 0.25 m too. With the aiming box
widened to reach every target (up to about ±1.2 m), a precise move such as
matching the top was then rarely sampled: in a traced CEM run on the test jug
ladder no sample put the free hand on the top for three positions although a
cheap match existed, and CEM and MPPI shuffled their feet for 10+ moves.

**How a solver makes its beta.** A *move* is one limb (or both hands, or both
feet) changing what it is on. A *plan* is a sequence of 5 moves
(`mpc.horizon`) the solver tries out in the physics from the current position.
At every *replan* the solver scores many plans (CEM, iCEM and MPPI: 64 sampled
plans in each of 5 rounds, each round sampling around the best 8 of the last;
PS: 300 random plans once) and returns the best. Only its first move is made
(`mpc.receding_horizon` 1); then the solver plans again from the new position.
The *beta* is the moves actually made, from the start to the top: any number,
up to 40 (`mpc.max_moves`).

**Static check.** A*'s search may jump where a static sequence through other
holds is cheaper, so A* checks its betas after the search
(`search.static_check`). Since 2026-12-21 the solvers run the same check with
their own search (the user's choice: "give each planner its own static check"):
for each jump of the beta, the same solver (fresh, same seed) climbs again from
the position before the jump with jumps switched off, until the top or a later
position of the beta, never entering a position the beta passed earlier. Since
2026-12-22 a static way found replaces the jump at any cost
(`search.static_check_rule: any`, the user's choice); until then it had to cost
less (`cheaper`). Ideally a jump is made where it is the intended beta, but the
planner cannot know the setter's intention, so it assumes a route is meant to
be climbed statically wherever a static way exists. One setting,
`search.static_check`, switches the check on or off for every planner, and
`search.static_check_rule` applies to every planner too. A*'s check stops after 150 positions; a solver's has the climb's
limits (40 moves, 6 rejected actions in a row, and the time limit, which covers
the climb and its checks together). Before this, the sampling solvers jumped
from the start straight to the top on wall C yellow and green (comparison of
2026-12-21, stopped), where A*'s static betas are cheaper; on green A*'s own
search had jumped to the same hold, and its check replaced the jump.

The last three are valid exactly when A*'s move generator offers that move in
the current position, so every planner has A*'s move set. They were added on
2026-12-18: before that, the planners could not take a foot off without
placing it elsewhere, which A* does in its wall C yellow and green betas.
1.0 is subtracted from the three "off" scores before the highest score is
picked (`env.off_choice_offset`). Otherwise random scores pick an off choice
3 times out of 7, and the plans filled up with them.

**Scoring.** The sampling planners score every planned sequence with the same
physics and move costs as A*. The total is the sum of the move costs, plus
2 × A*'s "informed" estimate of the cost still to go after the last valid move
(`env.terminal_weight`). It was 1 at first; with the off choices, CEM on wall C
yellow then made 33 moves, mostly foot-offs. 2 was chosen on the two test
ladders (CEM and MPPI, 2 seeds each; `planner/solvers/config.py` has the
numbers). An
invalid or infeasible action ends the sequence. If it is the move that would be
executed next, the sequence also pays 100 for each planned move left, so that
move must be valid. A later invalid action only ends the plan early (penalty 0
by default). With 100 there too, every plan had to fill all 5 moves with valid
ones, and the planners executed filler moves (smears) first.

**The experimental planners** optimize a hand-made smooth stand-in for the
physics instead (`planner/solvers/surrogate.py` lists exactly what it
contains). Every move they execute is still snapped and checked with the real
physics. So **no planner ever outputs a move the physics rejected**. The cost
in `beta.json` is always the real cost. The stand-in has no contact kinds, so
the toe-or-heel number gets no gradient from it.

**What differs from A* on purpose** (declared, not hidden):

- A* multiplies its remaining-cost estimate by 1.4 (`search.informed_scale`)
  to order its search; the MPC planners multiply the same estimate by 2.0
  (`env.terminal_weight`) to value the end of a plan. Each was chosen
  separately; 3.0 did worse than 2.0 for the solvers on the test ladders.
- The static check after the climb is the same rule for every planner, but
  each runs it with its own search, under its own budget (see Static check).
  `compare_planners` reports every planner's cost before the check too
  (`cost_no_static_check`), to compare the searches alone.
- The budgets differ in kind: A* stops after 500 positions, the solvers after
  the time limit (600 s in the comparison). Both report `pose_solves` and
  `runtime_s`.

## CLI

```bash
pip install -r requirements-solvers.txt          # once; pulls torch
python -m planner.cli ROUTE --body bodies/me.json --planner cem --seed 1
python -m planner.cli ROUTE --body bodies/me.json --planner mppi --solver-config my_solvers.yaml
```

- `--planner {astar,cem,icem,mppi,ps,sgd,adam,pgd,auglag}`: default `astar`.
- `--seed N`: random seed for every planner except A*. The default is 0, and
  the same seed gives the same beta.
- `--solver-config FILE.yaml`: overrides any value in
  `planner/solvers/config.py`. Unknown keys are an error. Example:

  ```yaml
  mpc: {horizon: 5, receding_horizon: 1, max_moves: 40, time_limit_s: 900}
  cem: {num_samples: 64, n_steps: 5, topk: 8}
  ps: {num_samples: 300}
  ```

`configs/solvers_library_defaults.yaml` restores the library's own sample counts,
which are much slower. See "Speed".

`--budget`, `--alternatives` and `--heuristic` apply to A*. The MPC planners
return one beta, or `best_partial` when they fail. They do use the heuristic
setting for their end-of-horizon estimate (set by `env.terminal`).

## HTTP API

Two new optional fields on `POST /plans`:

```json
{"scene": <scene>, "planner": "cem", "seed": 0}
```

- `planner`: one of the names above. The default is `"astar"`. An unknown name
  returns `422`. If the server does not have `requirements-solvers.txt`
  installed, any name other than `astar` also returns `422`, with a message
  saying so.
- `seed`: an integer of 0 or more, or leave it out (0 is used). A* ignores it.
- `budget` applies to `astar` only.
- An MPC planner stops a minute before the server's time limit
  (`PLANNER_TIMEOUT_S`, default 600 s). It then returns `no_route` with its
  `best_partial`, instead of being killed with nothing.
- **Recommendation for the app:** keep sending no `planner` (A*). If you add a
  choice for demos, offer `astar`, `cem`, `mppi` and `ps`. Label `sgd`, `adam`,
  `pgd` and `auglag` "experimental", or leave them out.

## beta.json: the `planner` block (format_version 1.2)

`format_version` goes from 1.1 to 1.2. Only fields were added, so a 1.1 reader
keeps working.

```text
"planner": {
  "planner": "cem", "experimental": false, "description": "Cross-Entropy Method (MPC, sampling)",
  "success": bool, "total_cost": number | null, "n_moves": int | null, "runtime_s": number,
  "pose_solves": int, "edges_evaluated": int,
  "replans": int | null, "infeasible_steps": int | null, "seed": int | null,
  "message": "found 1 beta; cost ...",
  "stop": "goal", "snap_failures": int, "physics_failures": int,
  "get_cost_calls": int, "get_cost_mean_s": number, "sequences_scored": int,
  "solver_params": {...}, "mpc": {...}, "env": {...}
}
```

**Fields for every planner:**

- `planner`, `experimental`, `success`.
- `total_cost`, `n_moves`: `null` when no beta was found.
- `runtime_s`.
- `pose_solves`: pose optimizations, counting both standing and in-between
  poses.
- `edges_evaluated`: moves scored with the physics.
- `seed`, `message`.

**`null` for A*** (not 0):

- `replans`: one per solver call.
- `infeasible_steps`: executed actions the snapping or the physics rejected.
- `seed`.

**Only for the MPC planners:**

- `stop`: `goal`, `max_moves`, `dead_end` or `time_limit`.
- `start_choice`: one record per start position tried (start number, state,
  start cost, plan cost, total); the climb starts from the lowest total.
- In `search` (as for A*): `static_check`, one record per jump checked (move,
  move type, target hold, how the static climb stopped, cost with the jump,
  static moves and cost, replaced, seconds, replans), and
  `static_check_seconds`.
- `snap_failures`, `physics_failures`.
- `get_cost_*`, for the sampling planners.
- The settings used: `solver_params`, `mpc`, `env`, and `surrogate` for the
  experimental ones.

Everything else in `beta.json` (betas, moves, poses, contacts, stick-figure
joints, `best_partial`) has the same format for every planner.

## Speed (measured 2026-12-18, laptop, 14 worker processes)

The first two numbers were measured on an earlier version of the planner. Its
hand targets reached at most 0.9 m, and every invalid planned move was
penalized. They show the order of magnitude, not the current speed.

- **One `get_cost` call** scores 64 sequences of 5 moves on wall C yellow. It
  took 26 s the first time, which includes starting the process pool. Later
  calls took 5-7 s. Repeated moves come from a cache, so the cost per call
  falls as the run goes on.
- **With the library's defaults**, one CEM replan scores 9000 sequences
  (300 samples x 30 iterations). On wall C yellow that took 228 s for a
  single move. That is why the defaults here are smaller: CEM, iCEM and MPPI
  use 64 samples x 5 iterations, about the same number of scored sequences
  per replan as Predictive Sampling's default (300).
- **Current version, one real route.** CEM with the default settings on wall C
  yellow (`bodies/me.json`, seed 0) reached the top. It made 13 moves at a cost
  of 60.1 and took 82 s. That is 14 replans; its 70 `get_cost` calls averaged
  1.1 s. A* with the API's settings took 147 s and found 6 moves at 29.3. A*
  takes a foot off in that beta, which the action could not express then (the
  off choices came later the same day).
- **The experimental planners** took 1-3 s per replan on the jug ladder.
  That includes the real-physics check of each executed move.

## Comparing the planners

`python -m planner.compare_planners` runs planners × routes × bodies × seeds,
each run in its own process with a time limit, and writes `results.csv`,
`summary.md`, plots, side-by-side A*/CEM/MPPI figures and the agreement with
the human betas. The module's docstring has the command and the details. It
can be stopped and started again: runs already in `results.csv` are skipped.
