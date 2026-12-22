"""
Tests of the stable-worldmodel planners (planner/solvers) and the common plan() interface.

The quick tests check settings, snapping and the API option. The tests marked
"slow" run whole MPC climbs with pose optimizations (minutes); skip them with
pytest -m "not slow". All of them are skipped when the optional solver
packages (requirements-solvers.txt) are not installed.
"""

from __future__ import annotations

import json
import math
import os

import numpy as np
import pytest

pytest.importorskip("stable_worldmodel")

import torch  # noqa: E402

from planner.body import BodyProfile
from planner.config import PlannerConfig
from planner.moves import MoveModel
from planner.planners import EXPERIMENTAL, PLANNERS, plan
from planner.search import search
from planner.solvers.config import EnvParams, SolverConfig, load_solver_config
from planner.solvers.env import ACTION_DIM, CHOICES, HEEL, N_CHOICES, ClimbCore
from tests.synthetic import ladder, make_hold, route_dict, to_route

ME = BodyProfile(name="me", height_m=1.70, arm_span_m=1.72, leg_length_m=0.90, weight_kg=65)
SHORT = BodyProfile(name="short", height_m=1.60, arm_span_m=1.61, leg_length_m=0.85, weight_kg=55, sex="female")
WORKERS = max(1, min(8, (os.cpu_count() or 2) - 1))
DYNAMIC = {"deadpoint", "dyno", "dyno_cut", "full_dyno", "double_dyno"}
SOLVERS = [p for p in PLANNERS if p != "astar"]


def _config() -> PlannerConfig:
    """
    Planner config used by these tests: informed heuristic (the MPC terminal cost), one beta.

    Returns:
        PlannerConfig: config.
    """
    cfg = PlannerConfig()
    cfg.search.n_alternatives = 1
    cfg.search.heuristic = "informed"
    return cfg


def _small(horizon: int = 3) -> SolverConfig:
    """
    Solver settings small enough for a quick test (a few seconds per replan on a ladder).
    Too weak to judge beta quality: on 2026-12-18 they climbed the ladder at 3.4-8x the
    cost of A* (CEM 107, PS 79, MPPI 46 against 13.4), where the default settings
    matched or beat A* (see test_every_planner_climbs_the_jug_ladder).

    Args:
        horizon (int): planned moves per replan.

    Returns:
        SolverConfig: settings.
    """
    small = {"num_samples": 32, "n_steps": 3, "topk": 6}
    return load_solver_config(overrides={"mpc": {"horizon": horizon, "max_moves": 20},
                                         "cem": small, "icem": small, "mppi": small, "ps": {"num_samples": 96}})


def _defaults() -> SolverConfig:
    """
    The default solver settings, with fewer allowed moves (a ladder needs 2-6).

    Returns:
        SolverConfig: settings.
    """
    return load_solver_config(overrides={"mpc": {"max_moves": 20}})


def _sig(moves: list) -> list[tuple]:
    """
    What identifies each move of a beta (for comparing two betas).

    Args:
        moves (list[Move]): moves.

    Returns:
        list[tuple]: (limbs, target hold, contact, move type, state after) per move.
    """
    return [(m.limbs, m.to_hold, m.contact, m.move_type, m.state_to) for m in moves]


def _check_moves(model: MoveModel, start_state, moves: list) -> None:
    """
    Every move is one the physics accepted: it starts where the last one ended, has a finite
    cost and an end pose that is feasible.

    Args:
        model (MoveModel): model.
        start_state (State): start position.
        moves (list[Move]): moves in order.

    Returns:
        None
    """
    state = start_state
    for mv in moves:
        assert mv.state_from == state
        assert math.isfinite(mv.cost) and mv.cost > 0
        assert mv.pose_end is not None and mv.pose_end.feasible
        state = mv.state_to


# -- quick tests ----------------------------------------------------------------


def test_solver_config_rejects_unknown_settings() -> None:
    """
    Misspelled solver settings are errors, not silently ignored.

    Returns:
        None
    """
    assert load_solver_config(overrides={"cem": {"num_samples": 10}}).cem["num_samples"] == 10
    with pytest.raises(KeyError, match="num_samples"):
        load_solver_config(overrides={"cem": {"num_sample": 10}})
    with pytest.raises(KeyError):
        load_solver_config(overrides={"mpc": {"horizn": 3}})


def test_plan_rejects_unknown_planner() -> None:
    """
    plan() names the valid planners when given an unknown one.

    Returns:
        None
    """
    with pytest.raises(ValueError, match="astar"):
        plan(to_route(ladder()), ME, "dijkstra", _config())


def test_snapping_follows_the_move_rules() -> None:
    """
    An action aimed at a hold snaps to it; a hand aimed at empty wall goes to the allowed
    hold nearest the aim (since 2026-12-22; before, it was invalid beyond the snap radius);
    a foot aimed at wall without holds may smear.

    Returns:
        None
    """
    model = MoveModel(to_route(ladder(top_s=2.45)), ME, _config())
    core = ClimbCore(model, EnvParams())
    snap = core.start()
    box = core.target_box(snap, "LH")
    assert np.all(box >= core.target_scale("LH"))
    offsets = {c.target: (core.hold_uv(c.target) - core.anchor_uv(snap, "LH")) / box
               for c in core.allowed_holds(snap, "LH")}
    assert offsets and all(np.all(np.abs(off) <= 1.0 + 1e-9) for off in offsets.values()), "the box reaches every hold"
    goal = next(iter(offsets))
    offset = offsets[goal]
    scores = np.array([1.0, 0, 0, 0, 0, 0, 0])
    limb, cands, why = core.snap_action(snap, np.array([*scores, *offset]))
    assert limb == "LH" and cands and cands[0].target == goal and why == ""
    far = np.array([*scores, 1.0, -1.0])  # far right and down: no hand hold there
    limb, cands, why = core.snap_action(snap, far)
    aim = core.anchor_uv(snap, "LH") + box * np.array([1.0, -1.0])
    nearest = min(offsets, key=lambda h: float(np.linalg.norm(core.hold_uv(h) - aim)))
    assert limb == "LH" and cands and cands[0].target == nearest and why == ""
    # The "off" choices give exactly A*'s foot_off / cut_feet candidates, or nothing.
    astar = {(c.kind, c.limbs) for c in core.candidates(snap) if c.kind in ("foot_off", "cut_feet")}
    for k, (kind, limbs) in ((4, ("foot_off", ("LF",))), (5, ("foot_off", ("RF",))), (6, ("cut_feet", None))):
        a = np.zeros(ACTION_DIM)
        a[k] = 2.0  # above the limb scores even after env.off_choice_offset (1.0) is subtracted
        _, cands, why = core.snap_action(snap, a)
        found = {(c.kind, c.limbs) for c in cands}
        expected = {x for x in astar if x[0] == kind and (limbs is None or x[1] == limbs)}
        assert found == expected, (k, found, expected, why)


def _action_for(core: ClimbCore, snap, cand) -> list[np.ndarray]:
    """
    Actions that aim exactly at a candidate move: the limb's (or each hand's, for a double
    dyno) choice score high, the target offset onto the hold (or smear spot), and the
    toe-or-heel value set for the contact.

    Args:
        core (ClimbCore): the solvers' core.
        snap (Snapshot): position.
        cand (Candidate): one of A*'s candidates there.

    Returns:
        list[np.ndarray]: one action per limb that could make the move.
    """
    if cand.kind in ("foot_off", "cut_feet"):
        a = np.zeros(ACTION_DIM)
        a[CHOICES.index("cut_feet" if cand.kind == "cut_feet" else f"{cand.limbs[0]}_off")] = 5.0
        return [a]
    out = []
    for limb in (("LH", "RH") if cand.kind == "double_dyno" else cand.limbs):
        a = np.zeros(ACTION_DIM)
        a[CHOICES.index(limb)] = 5.0
        a[N_CHOICES:N_CHOICES + 2] = (core.hold_uv(cand.target) - core.anchor_uv(snap, limb)) / core.target_box(snap, limb)
        a[HEEL] = 1.0 if cand.contact == "heel" else -1.0
        out.append(a)
    return out


@pytest.mark.parametrize("gap", [False, True])
def test_every_move_astar_offers_has_an_action(gap: bool) -> None:
    """
    The solvers can make every move A*'s move generator offers from a position (the user's
    rule, 2026-12-21: same options as A*, no steering toward a known beta), including double
    dynos to a hold no single hand is offered, heel hooks on a hold that also takes a toe,
    and smears next to a foothold. Checked at every start position of a jug ladder and of a
    ladder with a 1.25 m gap to the top (160 cm climber: only jumps reach it).

    Args:
        gap (bool): use the gap route and the short climber.

    Returns:
        None
    """
    if gap:
        holds = [make_hold(f"r{i:02d}", 0.0, s, 0.0, "jug") for i, s in enumerate((0.3, 0.65, 1.0, 1.35))]
        holds.append(make_hold("top", 0.0, 2.6, 0.0, "jug"))
        model = MoveModel(to_route(route_dict(holds, ["r03"], "top")), SHORT, _config())
    else:
        model = MoveModel(to_route(ladder(top_s=2.45)), ME, _config())
    core = ClimbCore(model, EnvParams())
    missing, n = [], 0
    for snap in core.starts():
        for cand in core.candidates(snap):
            n += 1
            if not any(any(c.key == cand.key for c in core.snap_action(snap, a)[1])
                       for a in _action_for(core, snap, cand)):
                missing.append(cand)
    assert n > 0 and not missing, missing


def test_the_solver_chooses_its_start(monkeypatch) -> None:
    """
    choose_start plans once from every start A* searches from and keeps the one with the
    lowest start cost + plan cost (here the plan costs are made up so the third start wins).

    Args:
        monkeypatch: pytest fixture.

    Returns:
        None
    """
    from stable_worldmodel.policy import PlanConfig

    from planner.solvers.env import ClimbEnv
    from planner.solvers.mpc import choose_start

    model = MoveModel(to_route(ladder(top_s=2.45)), ME, _config())
    core = ClimbCore(model, EnvParams())
    starts = core.starts()
    if len(starts) < 3:
        pytest.skip("the ladder has fewer than 3 start positions")
    plan_cost = {s.state: (0.0 if i == 2 else 50.0) for i, s in enumerate(starts)}
    monkeypatch.setattr(core, "rollout_costs", lambda snaps, acts: np.array([plan_cost[snaps[0].state]]))

    class FakeSolver:
        """A solver that always plans the same zero actions."""

        def configure(self, **kwargs) -> None:
            """
            Accept the library's configure call.

            Args:
                **kwargs: action_space, n_envs, config.

            Returns:
                None
            """

        def __call__(self, info: dict, init_action=None) -> dict:
            """
            Plan 3 zero actions.

            Args:
                info (dict): solver info.
                init_action: ignored.

            Returns:
                dict: {"actions": (1, 3, ACTION_DIM) zeros}.
            """
            return {"actions": torch.zeros(1, 3, ACTION_DIM)}

    env = ClimbEnv(core)
    chosen, records = choose_start(env, None, FakeSolver, PlanConfig(horizon=3, receding_horizon=1), "cem")
    assert chosen.state == starts[2].state
    assert [r["start"] for r in records] == list(range(1, len(starts) + 1))
    assert min(records, key=lambda r: r["total"])["start"] == 3


def test_static_mode_offers_no_jumps() -> None:
    """
    In static mode (the static check after a climb) the hands are offered no double dynos,
    a move the physics makes only as a jump is not made, the target boxes shrink to the
    static targets, and extra_goals end a climb. On the ladder with a 1.25 m gap to the top
    (160 cm climber), the top is a double-dyno target from the start only outside static mode.

    Returns:
        None
    """
    from types import SimpleNamespace

    holds = [make_hold(f"r{i:02d}", 0.0, s, 0.0, "jug") for i, s in enumerate((0.3, 0.65, 1.0, 1.35))]
    holds.append(make_hold("top", 0.0, 2.6, 0.0, "jug"))
    model = MoveModel(to_route(route_dict(holds, ["r03"], "top")), SHORT, _config())
    core = ClimbCore(model, EnvParams())
    snap = core.starts()[0]
    jumps_to = {hid for hid, cands in core.target_options(snap, "LH").items()
                if any(c.kind == "double_dyno" for c in cands)}
    assert jumps_to, "the gap route offers a double dyno from the start"
    box = core.target_box(snap, "LH")
    core.static_only = True
    static = core.target_options(snap, "LH")
    assert not any(c.kind == "double_dyno" for cands in static.values() for c in cands)
    assert not (jumps_to - set(static)), "a hold reached only by a double dyno is no target"
    assert np.all(core.target_box(snap, "LH") <= box)
    hand = SimpleNamespace(key=("fake", "hand"))
    core.edge_cache[(snap.state, hand.key)] = [SimpleNamespace(move_type="dyno", cost=1.0),
                                               SimpleNamespace(move_type="static", cost=5.0)]
    assert core.best_move(snap, [hand]).move_type == "static"
    core.edge_cache[(snap.state, hand.key)] = [SimpleNamespace(move_type="deadpoint", cost=1.0)]
    assert core.best_move(snap, [hand]) is None
    core.static_only = False
    assert core.best_move(snap, [hand]).move_type == "deadpoint"
    assert not core.is_goal(snap)
    core.extra_goals = frozenset({snap.state})
    assert core.is_goal(snap)


def _fake_move(a: str, b: str, kind: str, cost: float):
    """
    A stand-in for a Move with what the static check reads.

    Args:
        a (str): position before.
        b (str): position after.
        kind (str): move type.
        cost (float): cost.

    Returns:
        SimpleNamespace: the move.
    """
    from types import SimpleNamespace

    return SimpleNamespace(state_from=a, state_to=b, move_type=kind, cost=cost, to_hold=f"hold_{b}",
                           pose_end=f"pose_{b}")


def test_prefer_static_keeps_the_cheaper_way() -> None:
    """
    The solvers' static check (mpc.prefer_static) follows A*'s rule: for each jump it climbs
    from the position before it, avoiding the positions passed earlier, until the top or a
    later position of the beta. With search.static_check_rule "any" (the default) a static
    way found replaces the jump at any cost; with "cheaper" only if it costs less. A failed
    static climb keeps the jump.

    Returns:
        None
    """
    from planner.search import Beta
    from planner.solvers.mpc import prefer_static

    beta = Beta(rank=1, cost=1.0 + 2 + 10 + 2, start_state="A", start_pose="pose_A", start_cost=1.0,
                moves=[_fake_move("A", "B", "static", 2), _fake_move("B", "C", "double_dyno", 10),
                       _fake_move("C", "T", "static", 2)])
    calls = []

    def cheaper(snap, later):
        """
        A static climb from B that rejoins the beta at C for 5.

        Args:
            snap (Snapshot): start of the static climb.
            later (frozenset): the beta's later positions.

        Returns:
            tuple[list, str, dict]: moves, stop reason, details.
        """
        calls.append((snap.state, snap.pose, set(snap.visited), set(later)))
        return [_fake_move("B", "D", "static", 2), _fake_move("D", "C", "static", 3)], "goal", {"replans": 4}

    out, checks = prefer_static(beta, cheaper)
    assert calls == [("B", "pose_B", {"A", "B"}, {"C", "T"})]
    assert [m.state_to for m in out.moves] == ["B", "D", "C", "T"]
    assert out.cost == 1.0 + 2 + 2 + 3 + 2
    assert checks[0]["replaced"] and checks[0]["cost_with_jump"] == 12 and checks[0]["cost_static"] == 7
    assert checks[0]["static_moves"] == 2 and checks[0]["replans"] == 4 and checks[0]["stop"] == "goal"

    def dearer(snap, later):
        """
        A static climb from B to the top that costs more than the jump.

        Args:
            snap (Snapshot): start of the static climb.
            later (frozenset): the beta's later positions.

        Returns:
            tuple[list, str, dict]: moves, stop reason, details.
        """
        return [_fake_move("B", "E", "static", 9), _fake_move("E", "T", "static", 9)], "goal", {}

    out, checks = prefer_static(beta, dearer, rule="cheaper")
    assert out.moves == beta.moves and not checks[0]["replaced"] and checks[0]["cost_static"] == 18
    out, checks = prefer_static(beta, dearer)
    assert [m.state_to for m in out.moves] == ["B", "E", "T"] and checks[0]["replaced"]
    assert out.cost == 1.0 + 2 + 9 + 9

    def stuck(snap, later):
        """
        A static climb that ends in a dead end.

        Args:
            snap (Snapshot): start of the static climb.
            later (frozenset): the beta's later positions.

        Returns:
            tuple[list, str, dict]: moves, stop reason, details.
        """
        return [_fake_move("B", "E", "static", 1)], "dead_end", {}

    out, checks = prefer_static(beta, stuck)
    assert out.moves == beta.moves and checks[0]["cost_static"] is None and checks[0]["stop"] == "dead_end"


def test_api_passes_planner_and_seed_to_the_job(tmp_path, monkeypatch) -> None:
    """
    POST /plans stores the planner and seed for the worker, rejects unknown planners, and
    rejects non-A* planners when the solver packages are missing.

    Args:
        tmp_path (Path): job storage.
        monkeypatch (MonkeyPatch): replaces the worker.

    Returns:
        None
    """
    from fastapi.testclient import TestClient

    from planner import api

    monkeypatch.setenv("PLANNER_API_ROOT", str(tmp_path))
    monkeypatch.setenv("PLANNER_API_TOKEN", "test-token")
    seen = []

    def worker(job, budget, timeout, style) -> None:
        """
        Fake worker: records the options and writes an empty result.

        Args:
            job (Path): job folder.
            budget (int): search budget.
            timeout (int): timeout.
            style (str): climbing style.

        Returns:
            None
        """
        seen.append(json.loads((job / "options.json").read_text(encoding="utf-8")))
        (job / "beta.json").write_text(json.dumps({"betas": [], "search": {"message": "x"}}), encoding="utf-8")

    monkeypatch.setattr(api, "run_worker", worker)
    scene = ladder(top_s=1.75)
    with TestClient(api.create_app(), headers={"Authorization": "Bearer test-token"}) as client:
        assert client.post("/plans", json={"scene": scene, "planner": "dijkstra"}).status_code == 422
        assert client.post("/plans", json={"scene": scene, "planner": "cem", "seed": 3}).status_code == 202
        assert client.post("/plans", json={"scene": scene}).status_code == 202
        monkeypatch.setattr(api, "solvers_available", lambda: False)
        assert client.post("/plans", json={"scene": scene, "planner": "mppi"}).status_code == 422
        assert client.post("/plans", json={"scene": scene, "planner": "astar"}).status_code == 202
    assert {"planner": "cem", "seed": 3} in seen
    assert {"planner": "astar", "seed": None} in seen


# -- slow tests: whole climbs -----------------------------------------------------


@pytest.mark.slow
def test_astar_through_plan_is_unchanged() -> None:
    """
    plan(..., "astar") returns exactly what search() returns.

    Returns:
        None
    """
    route = to_route(ladder(top_s=2.45))
    direct = search(MoveModel(route, ME, _config()), workers=WORKERS)
    out = plan(route, ME, "astar", _config(), workers=WORKERS)
    assert out.meta["planner"] == "astar" and out.meta["success"]
    assert out.meta["replans"] is None and out.meta["seed"] is None
    a, b = direct.betas[0], out.result.betas[0]
    assert a.cost == pytest.approx(b.cost, abs=1e-9) and a.start_state == b.start_state
    assert _sig(a.moves) == _sig(b.moves)


@pytest.mark.slow
@pytest.mark.parametrize("planner", SOLVERS)
def test_every_planner_climbs_the_jug_ladder(planner: str) -> None:
    """
    Every planner reaches the top of a vertical jug ladder with moves the physics accepts.
    CEM, iCEM and MPPI stay within 1.5x the cost of A* (informed heuristic). On 2026-12-18
    (default settings, seed 0, bodies/me.json) CEM cost 11.1 and MPPI 12.1 against A*'s
    13.1; Predictive Sampling cost 50.8 (it samples one round per replan and took a double
    dyno), so it only has to succeed, like the experimental gradient planners.

    Args:
        planner (str): planner name.

    Returns:
        None
    """
    route = to_route(ladder(top_s=2.45))
    ref = plan(route, ME, "astar", _config(), workers=WORKERS).meta["total_cost"]
    out = plan(route, ME, planner, _config(), seed=0, solver_cfg=_defaults(), workers=WORKERS)
    m = out.meta
    assert m["success"], m["message"]
    assert m["experimental"] == (planner in EXPERIMENTAL)
    assert m["replans"] >= m["n_moves"] and m["seed"] == 0
    beta = out.result.betas[0]
    _check_moves(out.model, beta.start_state, beta.moves)
    assert out.model.is_goal(beta.moves[-1].state_to)
    if planner in ("cem", "icem", "mppi"):
        assert m["total_cost"] <= 1.5 * ref, (m["total_cost"], ref)


@pytest.mark.slow
@pytest.mark.parametrize("planner", ["cem", "mppi", "ps"])
def test_gap_is_crossed_dynamically_or_fails_clearly(planner: str) -> None:
    """
    The 160 cm climber cannot reach across the 1.25 m gap statically. A planner either
    finds a way (a dynamic move or a foot move first) or reports a clear failure; it never
    outputs a move the physics rejected.

    Args:
        planner (str): planner name.

    Returns:
        None
    """
    holds = [make_hold(f"r{i:02d}", 0.0, s, 0.0, "jug") for i, s in enumerate((0.3, 0.65, 1.0, 1.35))]
    holds.append(make_hold("top", 0.0, 2.6, 0.0, "jug"))
    route = to_route(route_dict(holds, ["r03"], "top"))
    out = plan(route, SHORT, planner, _config(), seed=0, solver_cfg=_defaults(), workers=WORKERS)
    res = out.result
    beta = res.betas[0] if res.betas else res.best_partial
    assert beta is not None
    _check_moves(out.model, beta.start_state, beta.moves)
    if res.betas:
        assert out.model.is_goal(beta.moves[-1].state_to)
        types = [mv.move_type for mv in beta.moves]
        assert DYNAMIC & set(types) or {"foot", "smear", "foot_off", "cut_feet"} & set(types), types
    else:
        assert not out.meta["success"] and out.meta["message"].startswith("no beta")


@pytest.mark.slow
def test_same_seed_same_beta() -> None:
    """
    Two runs with the same seed give the same beta (parallel evaluation is deterministic);
    another seed is allowed to differ.

    Returns:
        None
    """
    route = to_route(ladder(top_s=2.45))
    runs = [plan(route, ME, "cem", _config(), seed=s, solver_cfg=_small(), workers=WORKERS) for s in (5, 5)]
    a, b = (r.result.betas[0] if r.result.betas else r.result.best_partial for r in runs)
    assert _sig(a.moves) == _sig(b.moves)
    assert a.cost == pytest.approx(b.cost, abs=1e-9)
    assert runs[0].meta["replans"] == runs[1].meta["replans"]
