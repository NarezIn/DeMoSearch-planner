"""Run one HTTP planning job using the planner's existing search and output writer."""

import json
import os
from pathlib import Path
import sys

from planner.body import load_body
from planner.cli import default_workers, write_outputs
from planner.config import load_config
from planner.moves import MoveModel
from planner.planners import plan
from planner.schema import load_route


def job_workers() -> int:
    """
    Worker processes for one job: PLANNER_WORKERS if set, else the CLI default (CPU count - 1, at most 14).

    The API runs one job at a time, so the job may use every core but one.

    Returns:
        int: worker processes (at least 1).
    """
    value = os.environ.get("PLANNER_WORKERS")
    return max(1, int(value)) if value else default_workers()


def main(job: Path, budget: int, style: str = "static") -> None:
    """
    Plan the job's scene for the job's body and write beta.json into the job folder.

    Uses the same settings as a local CLI run with --heuristic informed --alternatives 1,
    with the given state budget, climbing style and job_workers() processes. The planner
    and seed come from the job's options.json (planner "astar", seed None if missing);
    the other planners use their default settings (planner/solvers/config.py) and stop
    a minute before the API's time limit (PLANNER_TIMEOUT_S).

    Args:
        job (Path): job folder holding scene.json and body.json.
        budget (int): maximum number of search states to expand.
        style (str): climbing style, "static" or "dynamic" (config rules.style).

    Returns:
        None
    """
    config = load_config()
    config.search.heuristic = "informed"
    config.rules.style = style
    config.search.max_states = budget
    config.search.n_alternatives = 1
    options_file = job / "options.json"
    options = json.loads(options_file.read_text(encoding="utf-8")) if options_file.exists() else {}
    route = load_route(job / "scene.json", config)
    body = load_body(job / "body.json")
    model = MoveModel(route, body, config)
    finish = model.finish_check()
    planner = options.get("planner", "astar")
    solver_cfg = None
    if planner != "astar":
        from planner.solvers.config import SolverConfig

        # Stop a minute before the API kills the job, so the best partial beta is still written.
        solver_cfg = SolverConfig()
        solver_cfg.mpc.time_limit_s = max(30, int(os.environ.get("PLANNER_TIMEOUT_S", "600")) - 60)
    out = plan(route, body, planner, config, seed=options.get("seed"), solver_cfg=solver_cfg,
               workers=job_workers(), log=print, model=model)
    out.result.stats["finish_check"] = finish
    write_outputs(model, out.result, job, images=False, anim=False, fmt=config.viz.animation_format,
                  planner_meta=out.meta)


if __name__ == "__main__":
    main(Path(sys.argv[1]), int(sys.argv[2]), *sys.argv[3:4])
