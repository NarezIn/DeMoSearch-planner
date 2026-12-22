"""
Command-line entry point.

    python -m planner.cli tests/data/route_yellow_v3.json --body bodies/me.json --out results/
    python -m planner.cli ROUTE --body bodies/climber_160.json --body bodies/climber_190.json --out results/
    python -m planner.cli ROUTE --body bodies/me.json --heuristic informed --unreliable-above 3.0
    python -m planner.cli ROUTE --body bodies/me.json --planner cem --seed 1 --solver-config configs/solvers.yaml

For every body it writes, under OUT/<route>/<body>/:
    beta.json        cheapest beta + alternatives, every cost term, labels, loads
    moves.txt        the printed move list
    beta_1/*.png     one image per state of the best beta
    beta_1.gif       animation of the best beta (or .mp4)
With two or more bodies it also writes OUT/<route>/compare.png and compare.gif.
"""

from __future__ import annotations

import argparse
import json
import os
import sys
import warnings
from pathlib import Path

import numpy as np

from planner.body import LIMBS, STICK_SEGMENTS, BodyProfile, load_body
from planner.config import PlannerConfig, load_config
from planner.labels import label_move
from planner.moves import Move, MoveModel, State, state_str
from planner.schema import RouteFormatError, load_route
from planner.planners import DESCRIPTIONS, EXPERIMENTAL, PLANNERS, plan
from planner.search import Beta, SearchResult


# Version of the beta.json layout. Bump the major number when a field the web app
# reads changes meaning or disappears; bump the minor number when fields are added.
# 1.2: "planner" block (which planner made the betas, seed, runtime, effort counters).
BETA_FORMAT_VERSION = "1.2"


def contacts_dict(state: State) -> dict[str, dict | None]:
    """
    What each limb is on, with full hold ids, for clients such as the web app.

    Args:
        state (State): a climbing state.

    Returns:
        dict[str, dict | None]: limb ("LH", "RH", "LF", "RF") -> {"hold_id": full hold id or smear
            spot id, "kind": "hand", "toe", "heel" or "smear"}, or None when the limb is free.
    """
    out: dict[str, dict | None] = {}
    for limb in LIMBS:
        entry = state.get(limb)
        out[limb] = None if entry is None else {"hold_id": entry[0], "kind": entry[1]}
    return out


def _r(x: float, n: int = 3) -> float:
    """
    Round a float for JSON output.

    Args:
        x (float): value.
        n (int): digits.

    Returns:
        float: rounded value.
    """
    return round(float(x), n)


def move_line(model: MoveModel, mv: Move, i: int, labels: list[str]) -> str:
    """
    Printed form of one move, e.g. "1. RH to 007 (static, cost 3.2, max load: LH 64%)".

    Args:
        model (MoveModel): model.
        mv (Move): move.
        i (int): 1-based index.
        labels (list[str]): technique labels.

    Returns:
        str: the line.
    """
    if mv.to_hold is None:
        tgt = "off"
    else:
        h = model.holds[mv.to_hold]
        tgt = h.short + ("*" if h.defaults_used else "")
        if mv.contact in ("heel",):
            tgt += " (heel)"
    ml = mv.max_load
    load = f", max load: {ml['limb']} {ml['ratio'] * 100:.0f}%" if ml.get("limb") else ""
    lab = f" [{', '.join(labels)}]" if labels else ""
    return f"{i}. {'+'.join(mv.limbs)} to {tgt} ({mv.move_type}, cost {mv.cost:.1f}{load}){lab}"


def _pose_dict(model: MoveModel, pose) -> dict | None:
    """
    JSON summary of a pose.

    Args:
        model (MoveModel): model.
        pose (PoseResult | None): pose.

    Returns:
        dict | None: cost terms, loads, forces and joint positions (in the route file's
            frame: route.to_scene; q stays in the planner's frame).
    """
    if pose is None:
        return None
    scene = model.route.to_scene
    jp = model.sk.joint_positions(pose.q)
    return dict(
        pose_cost=_r(pose.cost), terms={k: _r(v, 4) for k, v in pose.terms.items()},
        max_joint=dict(dof=pose.max_joint[0], ratio=_r(pose.max_joint[1])),
        max_contact=dict(limb=pose.max_contact[0], ratio=_r(pose.max_contact[1])),
        contact_ratios={k: _r(v) for k, v in pose.contact_ratios.items()},
        forces_N={k: [_r(x, 1) for x in v] for k, v in pose.forces.items()},
        com=[_r(x) for x in scene(pose.com)], q=[_r(x, 4) for x in pose.q],
        joints={k: [_r(x) for x in scene(v)] for k, v in jp.items()},
    )


def beta_dict(model: MoveModel, beta: Beta, labels: list[tuple[list[str], dict]]) -> dict:
    """
    JSON form of a beta.

    Args:
        model (MoveModel): model.
        beta (Beta): solution.
        labels (list[tuple[list[str], dict]]): labels and label details per move.

    Returns:
        dict: serializable beta.
    """
    moves = []
    for i, (mv, (lab, info)) in enumerate(zip(beta.moves, labels), 1):
        to = model.holds[mv.to_hold] if mv.to_hold else None
        d = dict(
            index=i, limbs=list(mv.limbs), from_holds=list(mv.from_holds), to_hold=mv.to_hold,
            to_hold_short=to.short if to else None, contact=mv.contact, move_type=mv.move_type,
            to_hold_uses_defaults=list(to.defaults_used) if to else [],
            cost=dict(**{k: _r(v, 4) for k, v in mv.terms.items()}, total=_r(mv.cost, 4)),
            max_load=mv.max_load, labels=lab, label_details=info,
            state_after=state_str(mv.state_to, model.holds),
            contacts_after=contacts_dict(mv.state_to),
            end_pose=_pose_dict(model, mv.pose_end),
            mid_pose=_pose_dict(model, mv.pose_mid) if mv.pose_mid is not None else None,
        )
        if mv.dynamic:
            d["dynamic"] = {k: (_r(v) if isinstance(v, float) else v) for k, v in mv.dynamic.items() if k != "arc"}
            if "arc" in mv.dynamic:
                d["dynamic"]["com_arc"] = [[_r(x) for x in model.route.to_scene(p)] for p in mv.dynamic["arc"]]
        moves.append(d)
    return dict(rank=beta.rank, total_cost=_r(beta.cost, 4), n_moves=len(beta.moves),
                start=dict(state=state_str(beta.start_state, model.holds),
                           contacts=contacts_dict(beta.start_state), cost=_r(beta.start_cost, 4),
                           pose=_pose_dict(model, beta.start_pose)),
                moves=moves)


def write_outputs(model: MoveModel, res: SearchResult, outdir: Path, images: bool, anim: bool, fmt: str,
                  planner_meta: dict | None = None) -> dict:
    """
    Write beta.json, moves.txt, state images and the animation for one climber.

    Args:
        model (MoveModel): model.
        res (SearchResult): search result.
        outdir (Path): output directory for this climber.
        images (bool): write per-state images.
        anim (bool): write the animation.
        fmt (str): "gif" or "mp4".
        planner_meta (dict | None): planner metadata from planner.planners.plan (written as "planner").

    Returns:
        dict: the JSON written to beta.json.
    """
    from planner import viz  # imported late so the planner works without a display backend

    outdir.mkdir(parents=True, exist_ok=True)
    all_labels = []
    for beta in res.betas:
        prev = beta.start_pose
        labs = []
        for mv in beta.moves:
            labs.append(label_move(mv, model, prev))
            prev = mv.pose_end
        all_labels.append(labs)
    defaults = {h.id: h.defaults_used for h in model.route.holds.values() if h.defaults_used}
    out = dict(
        format_version=BETA_FORMAT_VERSION,
        route=model.route.name, body=model.sk.summary(), search=dict(message=res.message, **res.stats),
        planner=planner_meta,
        # Pairs of pose "joints" names to connect with lines to draw the stick figure.
        stick_figure_segments=[list(seg) for seg in STICK_SEGMENTS],
        route_warnings=list(model.route.warnings),
        holds_using_defaults=defaults,
        hold_default_sources={h.id: h.default_source for h in model.route.holds.values() if h.defaults_used},
        hold_warnings={h.id: h.warnings for h in model.route.holds.values() if h.warnings},
        smear_spots={hid: [_r(x) for x in model.route.to_scene(h.position)]
                     for hid, h in model.holds.items() if h.is_smear},
        # Factor the planner scaled the route file's positions by (holds.bolt_grid_spacing_m);
        # every position above is mapped back to the file's frame.
        scene_scale=_r(model.route.scale, 4),
        betas=[beta_dict(model, b, labs) for b, labs in zip(res.betas, all_labels)],
        config=model.cfg.to_dict(),
    )
    if not res.betas and res.best_partial is not None:
        prev = res.best_partial.start_pose
        labs = []
        for mv in res.best_partial.moves:
            labs.append(label_move(mv, model, prev))
            prev = mv.pose_end
        out["best_partial"] = beta_dict(model, res.best_partial, labs)
    (outdir / "beta.json").write_text(json.dumps(out, indent=1), encoding="utf-8")
    who = ""
    if planner_meta is not None:
        who = f" [{planner_meta['planner']}" + (", EXPERIMENTAL" if planner_meta.get("experimental") else "") + "]"
    lines = [f"{model.sk.profile.name} on {model.route.name}{who}: {res.message}"]
    for b, labs in zip(res.betas, all_labels):
        lines.append(f"\nBeta {b.rank}: total cost {b.cost:.1f}, {len(b.moves)} moves")
        lines.append(f"0. start {state_str(b.start_state, model.holds)} (cost {b.start_cost:.1f}, "
                     f"max load: {b.start_pose.max_contact[0]} {b.start_pose.max_contact[1] * 100:.0f}%)")
        lines += [move_line(model, mv, i, lab) for i, (mv, (lab, _)) in enumerate(zip(b.moves, labs), 1)]
    if defaults:
        lines.append("\n* = hold uses default grip features: " + ", ".join(model.holds[h].short for h in defaults))
    text = "\n".join(lines)
    (outdir / "moves.txt").write_text(text + "\n", encoding="utf-8")
    print(text)
    if res.betas:
        best = res.betas[0]
        if images:
            viz.render_states(model, best, outdir / "beta_1", [l for l, _ in all_labels[0]])
        if anim:
            viz.animate(model, best, outdir / f"beta_1.{fmt}")
    return out


def default_workers() -> int:
    """
    Number of worker processes for the search when none is given: CPU count - 1, at most 14.

    Returns:
        int: worker processes (at least 1).
    """
    return max(1, min(14, (os.cpu_count() or 2) - 1))


def main(argv: list[str] | None = None) -> int:
    """
    Run the planner from the command line.

    Args:
        argv (list[str] | None): arguments (sys.argv[1:] if None).

    Returns:
        int: exit code (0 ok, 2 bad input, 1 no beta found).
    """
    ap = argparse.ArgumentParser(prog="python -m planner.cli", description="Plan personalized bouldering beta.")
    ap.add_argument("route", help="route JSON (schema 0.1 or 5.0) written by hold_detection")
    ap.add_argument("--body", action="append", required=True, help="body profile JSON (repeat for several climbers)")
    ap.add_argument("--out", default="results", help="output directory")
    ap.add_argument("--config", help="YAML file overriding planner/config.py defaults")
    ap.add_argument("--budget", type=int, help="max states expanded by the search")
    ap.add_argument("--alternatives", type=int, help="number of betas to return (best + alternatives)")
    ap.add_argument("--workers", type=int, help="worker processes (default: CPU count - 1)")
    ap.add_argument("--heuristic", choices=["admissible", "informed"],
                    help="A* heuristic: admissible (cheapest beta, slow) or informed (fast, may miss the cheapest)")
    ap.add_argument("--heuristic-weight", type=float, help="multiplies the heuristic (>1 = faster, less optimal)")
    ap.add_argument("--style", choices=["static", "dynamic"],
                    help="climbing style: static (default; dynos only where needed) or dynamic (dynos whenever possible)")
    ap.add_argument("--planner", choices=PLANNERS, default="astar",
                    help="planner: " + "; ".join(f"{k} = {v}" for k, v in DESCRIPTIONS.items())
                    + f". {', '.join(EXPERIMENTAL)} are EXPERIMENTAL (they optimize a simplified surrogate "
                      "of the physics; every executed move is still checked with the real physics)")
    ap.add_argument("--seed", type=int, help="random seed of the sampling and gradient planners (default 0)")
    ap.add_argument("--solver-config", metavar="YAML",
                    help="YAML overriding planner/solvers/config.py (MPC horizon, sample counts, ...)")
    ap.add_argument("--unreliable-above", type=float, metavar="M",
                    help="treat grip features of holds higher than M meters as unreliable (use defaults)")
    ap.add_argument("--format", choices=["gif", "mp4"], help="animation format")
    ap.add_argument("--no-images", action="store_true", help="skip per-state images")
    ap.add_argument("--no-animation", action="store_true", help="skip animations")
    args = ap.parse_args(argv)
    if hasattr(sys.stdout, "reconfigure"):
        sys.stdout.reconfigure(line_buffering=True)  # progress lines appear immediately in logs

    cfg = load_config(args.config)
    if args.budget:
        cfg.search.max_states = args.budget
    if args.alternatives:
        cfg.search.n_alternatives = args.alternatives
    if args.heuristic:
        cfg.search.heuristic = args.heuristic
    if args.heuristic_weight:
        cfg.search.heuristic_weight = args.heuristic_weight
    if args.style:
        cfg.rules.style = args.style
    if args.format:
        cfg.viz.animation_format = args.format
    if args.unreliable_above is not None:
        cfg.holds.unreliable_above_height_m = args.unreliable_above
    workers = args.workers if args.workers is not None else default_workers()
    solver_cfg = None
    if args.planner != "astar":
        from planner.solvers.config import load_solver_config

        solver_cfg = load_solver_config(args.solver_config)
    try:
        with warnings.catch_warnings(record=True) as caught:
            warnings.simplefilter("always")
            route = load_route(args.route, cfg)
    except RouteFormatError as exc:
        print(f"error: {exc}", file=sys.stderr)
        return 2
    for w in caught:
        print(f"warning: {w.message}")
    n_def = sum(1 for h in route.holds.values() if h.defaults_used)
    print(f"route {route.name}: {len(route.holds)} holds, start {route.start_hold_ids}, top {route.top_hold_id}; "
          f"{n_def} holds use default grip features")
    out_root = Path(args.out) / route.name
    models, bests = [], []
    for bp in args.body:
        profile = load_body(bp)
        model = MoveModel(route, profile, cfg)
        effort = (f"search budget {cfg.search.max_states} states" if args.planner == "astar" else
                  f"planner {args.planner}{' (EXPERIMENTAL)' if args.planner in EXPERIMENTAL else ''}, "
                  f"seed {0 if args.seed is None else args.seed}")
        print(f"\n== {profile.name}: {profile.height_m:.2f} m, span {profile.arm_span_m:.2f} m, "
              f"{profile.weight_kg:.0f} kg ({effort}, {workers} workers, {cfg.rules.style} style)")
        fin = model.finish_check()
        if not fin["ok"]:
            top = model.holds[model.top]
            feats = "default" if top.defaults_used else "measured"
            print(f"warning: both hands could not hold the top hold {top.short} in {fin['tried']} finish positions "
                  f"({', '.join(fin['reasons'][:3])}). Its grip features are {feats}: incut {top.incut_deg:.0f} deg, "
                  f"edge {top.edge_depth_m * 1000:.0f} mm, facing {np.round(top.facing, 2).tolist()}. "
                  f"The search will likely not reach the goal.")
        out = plan(route, profile, args.planner, cfg, seed=args.seed, solver_cfg=solver_cfg, workers=workers,
                   log=print, model=model)
        res = out.result
        res.stats["finish_check"] = fin
        write_outputs(model, res, out_root / profile.name, not args.no_images, not args.no_animation,
                      cfg.viz.animation_format, planner_meta=out.meta)
        models.append(model)
        bests.append(res.betas[0] if res.betas else None)
    if len(models) >= 2:
        from planner import viz

        viz.compare(models, bests, out_root / "compare.png")
        if not args.no_animation and all(bests):
            viz.compare_animation(models, bests, out_root / f"compare.{cfg.viz.animation_format}")
        print(f"\ncomparison written to {out_root / 'compare.png'}")
    return 0 if all(bests) else 1


if __name__ == "__main__":
    sys.exit(main())
