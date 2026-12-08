"""Run one HTTP planning job using the planner's existing search and output writer."""

import os
from pathlib import Path
import sys

from planner.body import load_body
from planner.cli import default_workers, write_outputs
from planner.config import load_config
from planner.moves import MoveModel
from planner.schema import load_route
from planner.search import search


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
    with the given state budget, climbing style and job_workers() processes.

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
    model = MoveModel(load_route(job / "scene.json", config), load_body(job / "body.json"), config)
    finish = model.finish_check()
    result = search(model, log=print, workers=job_workers())
    result.stats["finish_check"] = finish
    write_outputs(model, result, job, images=False, anim=False, fmt=config.viz.animation_format)


if __name__ == "__main__":
    main(Path(sys.argv[1]), int(sys.argv[2]), *sys.argv[3:4])
