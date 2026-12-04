"""Run one HTTP planning job using the planner's existing search and output writer."""

from pathlib import Path
import sys

from planner.body import load_body
from planner.cli import write_outputs
from planner.config import load_config
from planner.moves import MoveModel
from planner.schema import load_route
from planner.search import search


def main(job: Path, budget: int):
    config = load_config()
    config.search.heuristic = "informed"
    config.search.max_states = budget
    config.search.n_alternatives = 1
    model = MoveModel(load_route(job / "scene.json", config), load_body(job / "body.json"), config)
    finish = model.finish_check()
    result = search(model, log=print, workers=1)
    result.stats["finish_check"] = finish
    write_outputs(model, result, job, images=False, anim=False, fmt=config.viz.animation_format)


if __name__ == "__main__":
    main(Path(sys.argv[1]), int(sys.argv[2]))
