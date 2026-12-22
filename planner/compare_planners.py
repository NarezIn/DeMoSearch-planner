"""
Compare the planners on real routes: A* (the baseline) against the stable-worldmodel
planners, over routes x bodies x seeds, with a time limit per run.

    python -m planner.compare_planners --out results/planner_comparison \\
        --routes input/route_yellow_v3.json input/route_green_v1.json input/route_blue_v5.json \\
        --bodies bodies/me.json bodies/climber_160.json bodies/climber_190.json \\
        --planners astar cem icem mppi ps auglag --seeds 0 1 2 3 4 --time-limit 600 \\
        --parallel 3 --workers 5

How it runs:
  * every run is its own child process with a hard timeout, so a crash or a hang loses
    one run, not the whole experiment;
  * results.csv gets one row after each run, and runs already in it are skipped, so the
    same command continues a stopped experiment;
  * A* is deterministic: it runs once per route and body (seed left empty);
  * the other runs go seed by seed (every planner, route and body with seed 0, then
    seed 1, ...), so an experiment stopped early still covers every planner;
  * --parallel N runs N runs at once, each with --workers processes for the physics. One
    run with 14 workers kept only about a quarter of a 16-thread CPU busy (2026-12-19), so
    3 runs with 5 workers each finish more runs per hour. Every run, A* included, runs
    under the same setting, so their runtimes are comparable with each other, but not
    with a run made alone; pose_solves and edges_evaluated do not depend on it;
  * on Windows the computer is kept from sleeping while it runs;
  * nothing asks for input.

A* uses the web app's settings: informed heuristic (search.informed_scale), 1 beta, state
budget 500, and its static check after the search (search.static_check). The other planners
use planner/solvers/config.py defaults (or --solver-config) with mpc.time_limit_s =
--time-limit, and the same static check with their own search (planner/solvers/mpc.py
prefer_static, since 2026-12-21). results.csv also has every planner's cost before its
check, cost_no_static_check.

Outputs in --out:
  results.csv        one row per run (empty cell = not available)
  runs/<route>/<body>/<planner>_s<seed>/   beta.json, moves.txt, beta.pkl, log.txt
  summary.md         tables per planner and per route and body
  plots/*.png        success, cost against A*, runtime, agreement with the human betas
  side_by_side/*.png A*, CEM and MPPI betas of one route and body next to each other
  run.log            progress

Agreement with the human betas: the reference beta of a route (from --references, the
betas the team climbed) is compared with the planner's beta by planner.reference.agreement:
the number of (limb, hold) placements both make in the same order. The references were
climbed by the person bodies/me.json describes.

    python -m planner.compare_planners --out DIR --report-only   rewrites only the report
"""

from __future__ import annotations

import argparse
import concurrent.futures
import csv
import json
import math
import os
import pickle
import statistics
import subprocess
import sys
import threading
import time
import traceback
from pathlib import Path

# cost_no_static_check: a planner's cost before its static check replaced jumps (A*:
# planner/search.py _prefer_static; the solvers, since 2026-12-21: planner/solvers/mpc.py
# prefer_static, the same rule with their own search; before that they had no check), and
# astar_cost_no_check / cost_ratio_no_check compare against that A* cost: the like-for-like
# comparison of the searches alone. static_check_replaced: jumps the check replaced.
FIELDS = [
    "planner", "experimental", "route", "body", "seed", "success", "total_cost", "astar_cost", "cost_ratio",
    "cost_no_static_check", "astar_cost_no_check", "cost_ratio_no_check", "static_check_replaced", "start_chosen",
    "n_moves", "runtime_s", "stop", "replans", "infeasible_steps", "pose_solves", "edges_evaluated",
    "n_foot_off", "n_cut_feet", "n_dynamic", "ref_placements", "planner_placements", "common_placements",
    "ref_hand_placements", "planner_hand_placements", "common_hand_placements", "message", "error", "run_dir",
]
DYNAMIC = {"deadpoint", "dyno", "dyno_cut", "full_dyno", "double_dyno"}
ASTAR_TIMEOUT_S = 3600


# ---------------------------------------------------------------------------
# one run (child process)
# ---------------------------------------------------------------------------

def find_reference(route_path: Path, references: Path | None) -> Path | None:
    """
    Find the human reference beta of a route.

    Args:
        route_path (Path): route JSON, e.g. input/route_yellow_v3.json.
        references (Path | None): folder with <route name>/correct_betas/*_correct_beta.json.

    Returns:
        Path | None: the reference beta file, or None if there is none.
    """
    if references is None:
        return None
    found = sorted((references / route_path.stem / "correct_betas").glob("*_correct_beta.json"))
    return found[0] if found else None


def run_one(spec: dict) -> dict:
    """
    Plan one route for one body with one planner and seed, write its outputs and return its row.

    Args:
        spec (dict): route, body, planner, seed, time_limit_s, workers, solver_config,
            references, run_dir.

    Returns:
        dict: the results.csv row (values None when not available).
    """
    import warnings

    warnings.simplefilter("ignore")
    from planner.body import load_body
    from planner.cli import write_outputs
    from planner.config import load_config
    from planner.planners import plan
    from planner.reference import agreement, parse_reference
    from planner.schema import load_route

    run_dir = Path(spec["run_dir"])
    run_dir.mkdir(parents=True, exist_ok=True)
    cfg = load_config()
    cfg.search.heuristic = "informed"
    cfg.search.n_alternatives = 1
    cfg.search.max_states = 500
    route = load_route(spec["route"], cfg)
    body = load_body(spec["body"])
    solver_cfg = None
    if spec["planner"] != "astar":
        from planner.solvers.config import load_solver_config
        solver_cfg = load_solver_config(spec.get("solver_config"), overrides={"mpc": {"time_limit_s": spec["time_limit_s"]}})
    out = plan(route, body, spec["planner"], cfg, seed=spec["seed"], solver_cfg=solver_cfg, workers=spec["workers"],
               log=print)
    meta = out.meta
    written = write_outputs(out.model, out.result, run_dir, images=False, anim=False, fmt="gif",
                            planner_meta=meta)
    best = out.result.betas[0] if out.result.betas else None
    with open(run_dir / "beta.pkl", "wb") as f:
        pickle.dump(best, f)
    row = {k: None for k in FIELDS}
    row.update(planner=spec["planner"], experimental=meta.get("experimental"), route=Path(spec["route"]).stem,
               body=Path(spec["body"]).stem, seed=spec["seed"], success=meta.get("success"),
               total_cost=meta.get("total_cost"), n_moves=meta.get("n_moves"), runtime_s=meta.get("runtime_s"),
               stop=meta.get("stop"), replans=meta.get("replans"), infeasible_steps=meta.get("infeasible_steps"),
               pose_solves=meta.get("pose_solves"), edges_evaluated=meta.get("edges_evaluated"),
               message=meta.get("message"), run_dir=str(run_dir))
    if spec["planner"] != "astar" and meta.get("start_choice"):
        chosen = min(meta["start_choice"], key=lambda r: r["total"])
        row["start_chosen"] = chosen["start"]
    if best is not None:
        replaced = [r for r in out.result.stats.get("static_check", []) if r["replaced"] and r["beta"] == 1]
        row.update(cost_no_static_check=round(best.cost + sum(r["cost_with_jump"] - r["cost_static"] for r in replaced), 4),
                   static_check_replaced=len(replaced))
        if spec["planner"] == "astar":
            row["start_chosen"] = next((i + 1 for i, (s, _) in enumerate(out.model.start_states())
                                        if s == best.start_state), None)
        types = [mv.move_type for mv in best.moves]
        row.update(n_foot_off=types.count("foot_off"), n_cut_feet=types.count("cut_feet"),
                   n_dynamic=sum(t in DYNAMIC for t in types))
        ref_path = find_reference(Path(spec["route"]), Path(spec["references"]) if spec.get("references") else None)
        if ref_path is not None:
            ref = parse_reference(json.loads(ref_path.read_text(encoding="utf-8")), set(route.holds))
            if not ref.errors:
                a = agreement(ref, written["betas"][0])
                row.update(ref_placements=a["reference"], planner_placements=a["planner"],
                           common_placements=a["common"], ref_hand_placements=a["reference_hands"],
                           planner_hand_placements=a["planner_hands"], common_hand_placements=a["common_hands"])
    return row


def child_main(spec_path: str) -> int:
    """
    Child process entry: run one spec and write row.json next to its outputs.

    Args:
        spec_path (str): JSON file with the run spec.

    Returns:
        int: 0 when the run finished (succeeded or not), 1 on an error.
    """
    spec = json.loads(Path(spec_path).read_text(encoding="utf-8"))
    run_dir = Path(spec["run_dir"])
    try:
        row = run_one(spec)
        code = 0
    except Exception:  # noqa: BLE001 (one failed run must not stop the experiment)
        row = {k: None for k in FIELDS}
        row.update(planner=spec["planner"], route=Path(spec["route"]).stem, body=Path(spec["body"]).stem,
                   seed=spec["seed"], success=False, error=traceback.format_exc()[-1500:], run_dir=str(run_dir))
        traceback.print_exc()
        code = 1
    run_dir.mkdir(parents=True, exist_ok=True)
    (run_dir / "row.json").write_text(json.dumps(row, indent=1, default=str), encoding="utf-8")
    return code


# ---------------------------------------------------------------------------
# the experiment (parent process)
# ---------------------------------------------------------------------------

def keep_awake(on: bool) -> None:
    """
    Keep Windows from sleeping while the experiment runs (no effect elsewhere).

    Args:
        on (bool): True to ask the system to stay awake, False to release it.

    Returns:
        None
    """
    if os.name != "nt":
        return
    import ctypes

    es_continuous, es_system_required = 0x80000000, 0x00000001
    ctypes.windll.kernel32.SetThreadExecutionState(es_continuous | (es_system_required if on else 0))


def read_rows(path: Path) -> list[dict]:
    """
    Read results.csv; empty cells become None and numbers become numbers.

    Args:
        path (Path): results.csv.

    Returns:
        list[dict]: rows.
    """
    if not path.exists():
        return []
    rows = []
    with open(path, newline="", encoding="utf-8") as f:
        for r in csv.DictReader(f):
            row = {}
            for k, v in r.items():
                if v is None or v == "":
                    row[k] = None
                elif v in ("True", "False"):
                    row[k] = v == "True"
                else:
                    try:
                        row[k] = int(v)
                    except ValueError:
                        try:
                            row[k] = float(v)
                        except ValueError:
                            row[k] = v
            rows.append(row)
    return rows


def append_row(path: Path, row: dict) -> None:
    """
    Append one row to results.csv (writing the header first if the file is new).

    Args:
        path (Path): results.csv.
        row (dict): the row; None is written as an empty cell.

    Returns:
        None
    """
    new = not path.exists()
    with open(path, "a", newline="", encoding="utf-8") as f:
        w = csv.DictWriter(f, fieldnames=FIELDS, extrasaction="ignore")
        if new:
            w.writeheader()
        w.writerow({k: ("" if row.get(k) is None else row.get(k)) for k in FIELDS})


def kill_tree(proc: subprocess.Popen) -> None:
    """
    Stop a child process and every process it started (its worker pool).

    Args:
        proc (subprocess.Popen): the child.

    Returns:
        None
    """
    if os.name == "nt":
        subprocess.run(["taskkill", "/T", "/F", "/PID", str(proc.pid)], capture_output=True)
    else:
        proc.kill()
    proc.wait()


def run_child(spec: dict, out: Path, timeout_s: float) -> dict:
    """
    Run one spec in a child process with a hard timeout.

    Args:
        spec (dict): the run spec (see run_one).
        out (Path): experiment folder.
        timeout_s (float): seconds before the child is stopped.

    Returns:
        dict: the row the child wrote, or an error row.
    """
    run_dir = Path(spec["run_dir"])
    run_dir.mkdir(parents=True, exist_ok=True)
    spec_path = run_dir / "spec.json"
    spec_path.write_text(json.dumps(spec, indent=1), encoding="utf-8")
    (run_dir / "row.json").unlink(missing_ok=True)
    t0 = time.time()
    env = dict(os.environ, PYTHONIOENCODING="utf-8", MPLBACKEND="Agg")
    with open(run_dir / "log.txt", "w", encoding="utf-8") as log:
        proc = subprocess.Popen([sys.executable, "-u", "-m", "planner.compare_planners", "--one", str(spec_path)],
                                stdout=log, stderr=subprocess.STDOUT, stdin=subprocess.DEVNULL, env=env,
                                cwd=str(Path(__file__).resolve().parent.parent))
        try:
            proc.wait(timeout=timeout_s)
        except subprocess.TimeoutExpired:
            kill_tree(proc)
    row_path = run_dir / "row.json"
    if row_path.exists():
        return json.loads(row_path.read_text(encoding="utf-8"))
    row = {k: None for k in FIELDS}
    row.update(planner=spec["planner"], route=Path(spec["route"]).stem, body=Path(spec["body"]).stem,
               seed=spec["seed"], success=False, runtime_s=round(time.time() - t0, 1), run_dir=str(run_dir),
               error=f"child stopped after {time.time() - t0:.0f} s without a result (timeout {timeout_s:.0f} s "
                     f"or crash, exit code {proc.returncode}); see log.txt")
    return row


def plan_runs(args: argparse.Namespace) -> list[dict]:
    """
    Every run of the experiment, in the order they run: A* first, then seed by seed.

    Args:
        args (argparse.Namespace): command-line arguments.

    Returns:
        list[dict]: run specs.
    """
    out = Path(args.out)
    specs = []

    def spec(route: str, body: str, planner: str, seed: int | None) -> dict:
        """
        One run spec.

        Args:
            route (str): route file.
            body (str): body file.
            planner (str): planner name.
            seed (int | None): seed (None for A*).

        Returns:
            dict: the spec.
        """
        name = planner if seed is None else f"{planner}_s{seed}"
        return dict(route=str(Path(route).resolve()), body=str(Path(body).resolve()), planner=planner, seed=seed,
                    time_limit_s=args.time_limit, workers=args.workers,
                    solver_config=str(Path(args.solver_config).resolve()) if args.solver_config else None,
                    references=str(Path(args.references).resolve()) if args.references else None,
                    run_dir=str((out / "runs" / Path(route).stem / Path(body).stem / name).resolve()))

    if "astar" in args.planners:
        specs += [spec(r, b, "astar", None) for r in args.routes for b in args.bodies]
    others = [p for p in args.planners if p != "astar"]
    for seed in args.seeds:
        specs += [spec(r, b, p, seed) for r in args.routes for b in args.bodies for p in others]
    return specs


def run_experiment(args: argparse.Namespace) -> None:
    """
    Run every spec not yet in results.csv, then write the report.

    Args:
        args (argparse.Namespace): command-line arguments.

    Returns:
        None
    """
    out = Path(args.out)
    out.mkdir(parents=True, exist_ok=True)
    csv_path = out / "results.csv"
    done = {(r["planner"], r["route"], r["body"], r["seed"]) for r in read_rows(csv_path)}
    specs = [s for s in plan_runs(args)
             if (s["planner"], Path(s["route"]).stem, Path(s["body"]).stem, s["seed"]) not in done]
    from planner.solvers.config import load_solver_config

    settings = dict(vars(args), solver_settings=load_solver_config(args.solver_config).to_dict(),
                    python=sys.executable, started=time.strftime("%Y-%m-%d %H:%M:%S"))
    (out / "experiment.json").write_text(json.dumps(settings, indent=1, default=str), encoding="utf-8")
    log = open(out / "run.log", "a", encoding="utf-8")

    def say(text: str) -> None:
        """
        Print a progress line and add it to run.log.

        Args:
            text (str): the line.

        Returns:
            None
        """
        line = f"{time.strftime('%Y-%m-%d %H:%M:%S')} {text}"
        print(line, flush=True)
        log.write(line + "\n")
        log.flush()

    say(f"start: {len(specs)} runs to do, {len(done)} already in results.csv; {args.parallel} at a time, "
        f"{args.workers} workers each")
    lock = threading.Lock()

    def one(i: int, s: dict) -> None:
        """
        Run one spec and record its row.

        Args:
            i (int): position in the run order (from 1).
            s (dict): the run spec.

        Returns:
            None
        """
        name = f"{s['planner']} seed {s['seed']} on {Path(s['route']).stem} for {Path(s['body']).stem}"
        with lock:
            say(f"[{i}/{len(specs)}] start {name}")
        timeout = ASTAR_TIMEOUT_S if s["planner"] == "astar" else args.time_limit + 300
        row = run_child(s, out, timeout)
        with lock:
            append_row(csv_path, row)
            say(f"[{i}/{len(specs)}] done  {name}: success {row.get('success')} cost {row.get('total_cost')} "
                f"moves {row.get('n_moves')} runtime {row.get('runtime_s')} s"
                + (f" ERROR {str(row['error']).splitlines()[-1]}" if row.get("error") else ""))

    keep_awake(True)
    try:
        with concurrent.futures.ThreadPoolExecutor(max_workers=max(1, args.parallel)) as pool:
            for future in [pool.submit(one, i, s) for i, s in enumerate(specs, 1)]:
                future.result()
    finally:
        keep_awake(False)
    say("runs finished; writing the report")
    try:
        report(out)
        say("report written")
    except Exception:  # noqa: BLE001 (keep the runs even if the report fails)
        say("report failed:\n" + traceback.format_exc())
    log.close()


# ---------------------------------------------------------------------------
# report
# ---------------------------------------------------------------------------

def _median(xs: list) -> float | None:
    """
    Median of the values that are not None.

    Args:
        xs (list): values.

    Returns:
        float | None: the median, or None if there are none.
    """
    xs = [x for x in xs if x is not None]
    return statistics.median(xs) if xs else None


def _fmt(x: float | None, nd: int = 1) -> str:
    """
    A number for a table, "-" when not available.

    Args:
        x (float | None): value.
        nd (int): decimals.

    Returns:
        str: text.
    """
    return "-" if x is None or (isinstance(x, float) and math.isnan(x)) else f"{x:.{nd}f}"


def add_astar(rows: list[dict]) -> list[dict]:
    """
    Fill astar_cost and cost_ratio (planner cost / A* cost on the same route and body), and
    astar_cost_no_check and cost_ratio_no_check (the same against A*'s cost before its static
    check).

    Args:
        rows (list[dict]): results rows.

    Returns:
        list[dict]: the same rows, updated.
    """
    ok = [r for r in rows if r["planner"] == "astar" and r["success"]]
    astar = {(r["route"], r["body"]): r["total_cost"] for r in ok}
    astar_nc = {(r["route"], r["body"]): r.get("cost_no_static_check") for r in ok}
    for r in rows:
        a = astar.get((r["route"], r["body"]))
        r["astar_cost"] = a
        r["cost_ratio"] = r["total_cost"] / a if (a and r["success"] and r["total_cost"] is not None) else None
        a_nc = astar_nc.get((r["route"], r["body"]))
        mine = r.get("cost_no_static_check")
        r["astar_cost_no_check"] = a_nc
        r["cost_ratio_no_check"] = mine / a_nc if (a_nc and r["success"] and mine is not None) else None
    return rows


def summary_tables(rows: list[dict], planners: list[str]) -> str:
    """
    The summary.md text: per planner overall, then per route and body.

    Args:
        rows (list[dict]): results rows with cost_ratio filled.
        planners (list[str]): planner order.

    Returns:
        str: markdown.
    """
    lines = ["# Planner comparison", "",
             f"{len(rows)} runs. Cost ratio = planner cost / A* cost on the same route and body (A* = 1.0; lower "
             "is cheaper). Medians are over successful runs. Agreement = placements the planner's beta shares "
             "with the human beta in the same order, divided by the human beta's placements (the human betas "
             "were climbed by the person in bodies/me.json, so this column uses that body only). "
             "'No static check' compares the searches alone: A*'s cost before its static check "
             "replaced jumps, and each solver's cost before its own static check (since 2026-12-22; before that the solvers had no check).", "",
             "| planner | runs | success | median cost ratio | median cost ratio, no static check | median moves "
             "| median runtime (s) | runs using foot-off / cut-feet | median agreement (me) | errors |",
             "|---|---|---|---|---|---|---|---|---|---|"]
    for p in planners:
        rs = [r for r in rows if r["planner"] == p]
        if not rs:
            continue
        ok = [r for r in rs if r["success"]]
        off = sum(1 for r in ok if (r["n_foot_off"] or 0) + (r["n_cut_feet"] or 0) > 0)
        agree = [r["common_placements"] / r["ref_placements"] for r in ok
                 if r["body"] == "me" and r["ref_placements"]]
        errors = sum(1 for r in rs if r["error"])
        exp = " (EXPERIMENTAL)" if any(r["experimental"] for r in rs) else ""
        lines.append(f"| {p}{exp} | {len(rs)} | {len(ok)}/{len(rs)} | {_fmt(_median([r['cost_ratio'] for r in ok]), 2)} "
                     f"| {_fmt(_median([r.get('cost_ratio_no_check') for r in ok]), 2)} "
                     f"| {_fmt(_median([r['n_moves'] for r in ok]), 0)} | {_fmt(_median([r['runtime_s'] for r in rs]), 0)} "
                     f"| {off}/{len(ok)} | {_fmt(_median(agree), 2)} | {errors} |")
    lines += ["", "## Per route and body", "",
              "Median cost of the successful runs (successes / runs); A* runs once.", ""]
    routes = sorted({r["route"] for r in rows})
    bodies = sorted({r["body"] for r in rows})
    lines.append("| route | body | " + " | ".join(planners) + " |")
    lines.append("|---|---|" + "---|" * len(planners))
    for rt in routes:
        for b in bodies:
            cells = []
            for p in planners:
                rs = [r for r in rows if r["planner"] == p and r["route"] == rt and r["body"] == b]
                ok = [r for r in rs if r["success"]]
                cells.append("-" if not rs else f"{_fmt(_median([r['total_cost'] for r in ok]))} ({len(ok)}/{len(rs)})")
            lines.append(f"| {rt} | {b} | " + " | ".join(cells) + " |")
    lines += ["", "## Human-beta agreement (body me)", "",
              "Shared placements / human placements, all limbs and hands only, median over successful runs.", "",
              "| route | " + " | ".join(planners) + " |", "|---|" + "---|" * len(planners)]
    for rt in routes:
        cells = []
        for p in planners:
            ok = [r for r in rows if r["planner"] == p and r["route"] == rt and r["body"] == "me" and r["success"]
                  and r["ref_placements"]]
            if not ok:
                cells.append("-")
                continue
            a = _median([r["common_placements"] / r["ref_placements"] for r in ok])
            h = _median([r["common_hand_placements"] / r["ref_hand_placements"] for r in ok
                         if r["ref_hand_placements"]])
            cells.append(f"{_fmt(a, 2)} / {_fmt(h, 2)}")
        lines.append(f"| {rt} | " + " | ".join(cells) + " |")
    stops = {}
    for r in rows:
        if r["planner"] != "astar" and not r["success"]:
            key = r["stop"] or ("error" if r["error"] else "unknown")
            stops.setdefault(r["planner"], {}).setdefault(key, 0)
            stops[r["planner"]][key] += 1
    if stops:
        lines += ["", "## Why runs failed", ""]
        for p in planners:
            if p in stops:
                lines.append(f"* {p}: " + ", ".join(f"{k} {v}" for k, v in sorted(stops[p].items())))
    return "\n".join(lines) + "\n"


PLANNER_COLORS = ["#257de0", "#f47230", "#00b894", "#f2a600", "#ee7fac", "#008a17", "#6a4ce2", "#ec4647"]


def plots(rows: list[dict], planners: list[str], folder: Path) -> list[Path]:
    """
    Static plots: success rate, cost ratio, runtime and human-beta agreement per planner.

    Args:
        rows (list[dict]): results rows with cost_ratio filled.
        planners (list[str]): planner order (fixed colors follow it).
        folder (Path): output folder.

    Returns:
        list[Path]: written files.
    """
    import matplotlib

    matplotlib.use("Agg")
    import matplotlib.pyplot as plt
    from matplotlib.ticker import FixedLocator, FuncFormatter, NullFormatter

    folder.mkdir(parents=True, exist_ok=True)
    routes = sorted({r["route"] for r in rows})
    planners = [p for p in planners if any(r["planner"] == p for r in rows)]
    color = {p: PLANNER_COLORS[i % len(PLANNER_COLORS)] for i, p in enumerate(planners)}
    ink, ink2, grid = "#191919", "#666666", "#e5e5e5"
    written = []

    def style(ax) -> None:
        """
        Recessive axes and grid.

        Args:
            ax: matplotlib axes.

        Returns:
            None
        """
        for side in ("top", "right"):
            ax.spines[side].set_visible(False)
        for side in ("left", "bottom"):
            ax.spines[side].set_color(grid)
        ax.tick_params(colors=ink2, labelsize=8)
        ax.grid(axis="x", color=grid, linewidth=0.8)
        ax.set_axisbelow(True)

    # success rate per planner and route
    fig, axes = plt.subplots(1, len(routes), figsize=(4.2 * len(routes), 3.2), sharey=True, squeeze=False)
    for ax, rt in zip(axes[0], routes):
        ys = list(range(len(planners)))[::-1]
        for y, p in zip(ys, planners):
            rs = [r for r in rows if r["planner"] == p and r["route"] == rt]
            rate = sum(1 for r in rs if r["success"]) / len(rs) if rs else 0.0
            ax.barh(y, rate * 100, height=0.6, color=color[p])
            ax.text(rate * 100 + 2, y, f"{sum(1 for r in rs if r['success'])}/{len(rs)}", va="center", fontsize=7,
                    color=ink)
        ax.set_yticks(ys, planners)
        ax.set_xlim(0, 115)
        ax.set_title(rt, fontsize=9, color=ink)
        ax.set_xlabel("successful runs (%)", fontsize=8, color=ink2)
        style(ax)
    fig.suptitle("Success rate, all bodies and seeds", fontsize=10, color=ink)
    fig.tight_layout()
    written.append(folder / "success_rate.png")
    fig.savefig(written[-1], dpi=150)
    plt.close(fig)

    def dots(key: str, label: str, name: str, title: str, log: list[float] | None, ref_line: float | None,
             only_me: bool = False) -> None:
        """
        One dot per successful run, per planner and route, with the median as a bar.

        Args:
            key (str): row value to plot (or "agreement").
            label (str): x axis label.
            name (str): file name.
            title (str): figure title.
            log (list[float] | None): tick values of a log x axis (None: linear axis).
            ref_line (float | None): vertical reference line.
            only_me (bool): only the body "me".

        Returns:
            None
        """
        fig, axes = plt.subplots(1, len(routes), figsize=(4.2 * len(routes), 3.2), sharey=True, squeeze=False)
        for ax, rt in zip(axes[0], routes):
            ys = list(range(len(planners)))[::-1]
            for y, p in zip(ys, planners):
                rs = [r for r in rows if r["planner"] == p and r["route"] == rt and r["success"]
                      and (not only_me or r["body"] == "me")]
                if key == "agreement":
                    vals = [r["common_placements"] / r["ref_placements"] for r in rs if r["ref_placements"]]
                elif key == "runtime_s":
                    vals = [r[key] for r in rows if r["planner"] == p and r["route"] == rt and r[key] is not None]
                else:
                    vals = [r[key] for r in rs if r[key] is not None]
                if not vals:
                    ax.text(0.02, y, "no successful run", transform=ax.get_yaxis_transform(), va="center",
                            fontsize=7, color=ink2)
                    continue
                jitter = [((i * 0.37) % 1 - 0.5) * 0.35 for i in range(len(vals))]
                med = statistics.median(vals)
                ax.plot([med, med], [y - 0.32, y + 0.32], color=ink, linewidth=1.5, zorder=2)
                ax.scatter(vals, [y + j for j in jitter], s=24, color=color[p], edgecolors="white", linewidths=0.8,
                           zorder=3)
            if ref_line is not None:
                ax.axvline(ref_line, color=ink2, linewidth=1, linestyle="--", zorder=2)
            if log:
                ax.set_xscale("log")
                ax.xaxis.set_major_locator(FixedLocator(log))
                ax.xaxis.set_major_formatter(FuncFormatter(lambda x, _: f"{x:g}"))
                ax.xaxis.set_minor_formatter(NullFormatter())
            ax.set_yticks(ys, planners)
            ax.set_title(rt, fontsize=9, color=ink)
            ax.set_xlabel(label, fontsize=8, color=ink2)
            style(ax)
        fig.suptitle(title, fontsize=10, color=ink)
        fig.tight_layout()
        written.append(folder / name)
        fig.savefig(written[-1], dpi=150)
        plt.close(fig)

    dots("cost_ratio", "cost / A* cost, same route and body (log; dashed = A*)", "cost_vs_astar.png",
         "Beta cost relative to A* (dot = successful run, bar = median)", [0.5, 1, 2, 3, 5, 10, 20], 1.0)
    dots("runtime_s", "runtime (s, log)", "runtime.png", "Runtime of every run (bar = median)",
         [10, 30, 100, 300, 1000, 3000], None)
    dots("agreement", "shared placements / human placements", "human_agreement.png",
         "Agreement with the human beta, body me (dot = successful run, bar = median)", None, None, only_me=True)
    return written


def restore_smears(model, beta) -> None:
    """
    Add to a fresh model the smear spots a beta stands on. The MPC planners may smear at any
    grid point that passes A*'s smear rules, so their spots are created during the run and are
    not in a new model.

    Args:
        model (MoveModel): the model to draw with.
        beta (Beta): the beta.

    Returns:
        None
    """
    from planner.body import LIMBS

    states = [beta.start_state] + [mv.state_to for mv in beta.moves]
    for state in states:
        for limb in LIMBS:
            hid = state.hold(limb)
            if hid is not None and hid not in model.holds and hid.startswith("smear("):
                u, v = (float(x) for x in hid[len("smear("):-1].split(","))
                made = model.smear_spot(u, v)
                if made != hid:
                    raise ValueError(f"smear spot {hid} came back as {made}")


def side_by_side(out: Path, rows: list[dict], planners: tuple[str, ...] = ("astar", "cem", "mppi")) -> list[Path]:
    """
    For each route and body: the betas of A*, CEM and MPPI next to each other. For CEM and MPPI
    the successful seed with the median cost is shown (the lower one of the two middle seeds
    for an even count).

    Args:
        out (Path): experiment folder.
        rows (list[dict]): results rows.
        planners (tuple[str, ...]): planners to show.

    Returns:
        list[Path]: written files.
    """
    from planner import viz
    from planner.body import load_body
    from planner.config import load_config
    from planner.moves import MoveModel
    from planner.schema import load_route

    spec_rows = {}
    for r in rows:
        spec_rows.setdefault((r["route"], r["body"]), []).append(r)
    written = []
    for (rt, b), rs in sorted(spec_rows.items()):
        chosen = []
        for p in planners:
            ok = sorted([r for r in rs if r["planner"] == p and r["success"]], key=lambda r: r["total_cost"])
            chosen.append((p, ok[(len(ok) - 1) // 2] if ok else None))
        if all(c is None for _, c in chosen):
            continue
        any_row = next(c for _, c in chosen if c is not None)
        spec = json.loads((Path(any_row["run_dir"]) / "spec.json").read_text(encoding="utf-8"))
        cfg = load_config()
        cfg.search.heuristic = "informed"
        model = MoveModel(load_route(spec["route"], cfg), load_body(spec["body"]), cfg)
        betas, titles = [], []
        for p, r in chosen:
            beta = None
            if r is not None:
                with open(Path(r["run_dir"]) / "beta.pkl", "rb") as f:
                    beta = pickle.load(f)
                if beta is not None:
                    restore_smears(model, beta)
            betas.append(beta)
            seed = "" if r is None or r["seed"] is None else f", seed {r['seed']} (median cost)"
            titles.append(f"{p}{seed}")
        path = out / "side_by_side" / f"{rt}_{b}.png"
        viz.compare([model] * len(betas), betas, path, titles=titles)
        written.append(path)
    return written


def report(out: Path, planners: list[str] | None = None) -> None:
    """
    Write summary.md, the plots and the side-by-side figures from results.csv.

    Args:
        out (Path): experiment folder.
        planners (list[str] | None): planner order (default: the order in results.csv).

    Returns:
        None
    """
    rows = add_astar(read_rows(out / "results.csv"))
    if not rows:
        return
    if planners is None:
        planners = list(dict.fromkeys(r["planner"] for r in rows))
    with open(out / "results.csv", "w", newline="", encoding="utf-8") as f:
        w = csv.DictWriter(f, fieldnames=FIELDS, extrasaction="ignore")
        w.writeheader()
        for r in rows:
            w.writerow({k: ("" if r.get(k) is None else r.get(k)) for k in FIELDS})
    (out / "summary.md").write_text(summary_tables(rows, planners), encoding="utf-8")
    plots(rows, planners, out / "plots")
    side_by_side(out, rows)


def main(argv: list[str] | None = None) -> int:
    """
    Command line: run the comparison, one run (--one), or only the report (--report-only).

    Args:
        argv (list[str] | None): arguments (sys.argv[1:] if None).

    Returns:
        int: exit code.
    """
    ap = argparse.ArgumentParser(prog="python -m planner.compare_planners", description=__doc__.split("\n\n")[0])
    ap.add_argument("--out", help="experiment folder")
    ap.add_argument("--routes", nargs="+", default=[], help="route JSON files")
    ap.add_argument("--bodies", nargs="+", default=[], help="body profile JSON files")
    ap.add_argument("--planners", nargs="+", default=["astar", "cem", "icem", "mppi", "ps", "auglag"])
    ap.add_argument("--seeds", nargs="+", type=int, default=[0, 1, 2, 3, 4])
    ap.add_argument("--time-limit", type=float, default=600.0, help="seconds per run (not A*: it has a state budget)")
    ap.add_argument("--workers", type=int, default=max(1, (os.cpu_count() or 2) - 1),
                    help="physics worker processes per run")
    ap.add_argument("--parallel", type=int, default=1, help="runs at the same time")
    ap.add_argument("--solver-config", help="YAML overriding planner/solvers/config.py defaults")
    ap.add_argument("--references", default="results/wallC_2026-12-07/static",
                    help="folder with <route name>/correct_betas/*_correct_beta.json human betas")
    ap.add_argument("--report-only", action="store_true", help="only rewrite the report from results.csv")
    ap.add_argument("--one", help=argparse.SUPPRESS)
    args = ap.parse_args(argv)
    os.environ.setdefault("MPLBACKEND", "Agg")  # no display needed (the experiment may run unattended)
    if args.one:
        return child_main(args.one)
    if not args.out:
        ap.error("--out is required")
    if args.report_only:
        report(Path(args.out))
        return 0
    if not args.routes or not args.bodies:
        ap.error("--routes and --bodies are required")
    from planner.planners import PLANNERS

    unknown = [p for p in args.planners if p not in PLANNERS]
    if unknown:
        ap.error(f"unknown planners {unknown}; choose from {list(PLANNERS)}")
    run_experiment(args)
    return 0


if __name__ == "__main__":
    sys.exit(main())
