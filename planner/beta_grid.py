"""
Side-by-side views of a planner comparison's betas, move by move.

For every route of a comparison folder (planner.compare_planners) this draws each state of
each beta as a small front view (holds numbered by height, the moving limb's path as a
dashed arrow, contact rings colored by load) and builds:

  * beta_grid/review.html: one route at a time; one column per planner, one row per move,
    so move i of every planner sits on the same row. For a planner with several seeds a
    seed selector switches the column between them (the seed with the median cost is
    shown first). Click a picture for a larger front + side view.
  * beta_grid/report/<route>_part<k>.png: for the report, one row per planner (A* and the
    median-cost seed of each solver) and one column per move, so the moves run left to
    right in parallel; long betas are split into parts.
  * beta_grid/report/<route>_moves.md: the same betas as a table of moves (one row per
    move, one column per planner).

Hold numbers: holds sorted by height with the top hold last, as on the route photos in
input/. Pass --photos to show a numbered photo per route (route_<name>.png in that folder
or in input/).

Usage:
    python -m planner.beta_grid results/planner_comparison_2026-12-22
"""

from __future__ import annotations

import argparse
import html
import json
import pickle
from pathlib import Path

import matplotlib

matplotlib.use("Agg")
import matplotlib.pyplot as plt  # noqa: E402
import numpy as np  # noqa: E402

from planner import viz  # noqa: E402
from planner.body import FEET, load_body  # noqa: E402
from planner.compare_planners import read_rows, restore_smears  # noqa: E402
from planner.config import load_config  # noqa: E402
from planner.moves import MoveModel  # noqa: E402
from planner.schema import load_route  # noqa: E402
from planner.statics import contact_point  # noqa: E402

PLANNER_ORDER = ("astar", "cem", "icem", "mppi", "ps", "auglag", "sgd", "adam", "pgd")
NAMES = {"astar": "A star", "cem": "CEM", "icem": "iCEM", "mppi": "MPPI", "ps": "PS", "auglag": "auglag",
         "sgd": "SGD", "adam": "Adam", "pgd": "PGD"}
# The wall C photos in input/ number the holds by an older export's heights; for green_v1
# that export orders holds 4 and 5 (1.6 cm apart) the other way. Keys: last 6 characters of the id.
PHOTO_NUMBER_FIXES = {"route_green_v1": {"4890a2": 4, "8d3e4c": 5}}


def hold_numbers(route_path: Path) -> dict[str, int]:
    """
    Number a route's holds by height, top hold last, as on the route photos.

    Args:
        route_path (Path): planner route JSON.

    Returns:
        dict[str, int]: hold id -> number (1 = lowest).
    """
    route = json.loads(Path(route_path).read_text(encoding="utf-8"))
    top = route.get("top_hold_id")
    holds = sorted(route["holds"], key=lambda h: (h["id"] == top, h["height_m"]))
    out = {h["id"]: i for i, h in enumerate(holds, 1)}
    fixes = PHOTO_NUMBER_FIXES.get(Path(route_path).stem, {})
    for hid in out:
        if hid[-6:] in fixes:
            out[hid] = fixes[hid[-6:]]
    return out


def median_run(rows: list[dict]) -> dict | None:
    """
    The successful run with the median cost (the lower middle one for an even count), the
    same choice as compare_planners.side_by_side.

    Args:
        rows (list[dict]): result rows of one planner on one route and body.

    Returns:
        dict | None: the chosen row, or None if no run succeeded.
    """
    ok = sorted([r for r in rows if r.get("success")], key=lambda r: r["total_cost"])
    return ok[(len(ok) - 1) // 2] if ok else None


def target_text(hold_id: str | None, numbers: dict[str, int], short: str | None = None) -> str:
    """
    Readable name of a move's target: "#n" for a route hold, "smear" or "off".

    Args:
        hold_id (str | None): target hold id (None = off the wall).
        numbers (dict[str, int]): hold numbers.
        short (str | None): the hold's short name from beta.json (used for smear spots).

    Returns:
        str: text.
    """
    if hold_id is None:
        return "off"
    if hold_id in numbers:
        return f"#{numbers[hold_id]}"
    if hold_id.startswith("smear("):
        return f"smear {short[1:] if short else ''}".strip()
    return short or hold_id


def captions(beta_json: dict, numbers: dict[str, int]) -> list[str]:
    """
    One caption per state of a beta: the start position, then each move.

    Args:
        beta_json (dict): the run's beta.json.
        numbers (dict[str, int]): hold numbers.

    Returns:
        list[str]: captions, index 0 = start.
    """
    b = beta_json["betas"][0]
    parts = []
    for limb in ("LH", "RH", "LF", "RF"):
        c = b["start"]["contacts"].get(limb)
        parts.append(f"{limb} {target_text(c['hold_id'], numbers, 's') if c else '-'}")
    out = ["start: " + ", ".join(parts)]
    for i, m in enumerate(b["moves"], 1):
        tgt = target_text(m["to_hold"], numbers, m.get("to_hold_short"))
        heel = " heel" if m.get("contact") == "heel" and m["move_type"] != "heel" else ""
        text = f"{i}. {'+'.join(m['limbs'])} \u2192 {tgt}{heel} ({m['move_type']}, {m['cost']['total']:.1f})"
        if m.get("labels"):
            text += " [" + ", ".join(m["labels"]) + "]"
        if m.get("max_load", {}).get("limb"):
            text += f" max {m['max_load']['limb']} {m['max_load']['ratio'] * 100:.0f}%"
        out.append(text)
    return out


def short_caption(beta_json: dict, numbers: dict[str, int], i: int) -> str:
    """
    Short caption for the report figure: "3. LH -> #9 static".

    Args:
        beta_json (dict): the run's beta.json.
        numbers (dict[str, int]): hold numbers.
        i (int): state index (0 = start).

    Returns:
        str: caption.
    """
    if i == 0:
        return "start"
    m = beta_json["betas"][0]["moves"][i - 1]
    return f"{i}. {'+'.join(m['limbs'])}\u2192{target_text(m['to_hold'], numbers, m.get('to_hold_short'))} {m['move_type']}"


def limb_point(model: MoveModel, pose, limb: str) -> np.ndarray:
    """
    Plot position of a limb's contact point (toe for a free foot, hand for a free hand).

    Args:
        model (MoveModel): model.
        pose (PoseResult): pose.
        limb (str): limb name.

    Returns:
        np.ndarray: (3,) plot coordinates.
    """
    kind = next((c.kind for c in pose.contacts if c.limb == limb), "toe" if limb in FEET else "hand")
    X = viz._to_plot(model, model.sk.fk(pose.q).P)
    return X[contact_point(model.sk, limb, kind)]


def draw_front(ax, scene: viz.Scene, model: MoveModel, pose, prev_pose, limbs: list[str],
               numbers: dict[str, int], fontsize: float = 6.0) -> None:
    """
    Front view of one state: holds with their numbers, the stick figure, load rings, and a
    dashed arrow along the path of each limb that moved.

    Args:
        ax (matplotlib.axes.Axes): 2D axis.
        scene (viz.Scene): scene with the route's axis limits.
        model (MoveModel): model.
        pose (PoseResult): pose after the move.
        prev_pose (PoseResult | None): pose before the move (None for the start).
        limbs (list[str]): limbs that moved.
        numbers (dict[str, int]): hold numbers.
        fontsize (float): hold-number font size.

    Returns:
        None
    """
    scene.draw_2d(ax, model, pose, "front")
    for t in list(ax.texts):
        t.remove()
    ax.set_title("")
    ax.set_xlabel("")
    ax.tick_params(labelsize=5)
    for hid, h in model.route.holds.items():
        p = viz._to_plot(model, h.position)
        ax.text(p[0] + 0.05, p[2] + 0.01, str(numbers.get(hid, "?")), fontsize=fontsize, zorder=6,
                color="#111", fontweight="bold")
    if prev_pose is not None:
        for limb in limbs:
            a, b = limb_point(model, prev_pose, limb), limb_point(model, pose, limb)
            ax.annotate("", xy=(b[0], b[2]), xytext=(a[0], a[2]), zorder=7,
                        arrowprops=dict(arrowstyle="->", color="#8e24aa", lw=1.4, ls="--"))


def route_runs(rows: list[dict], route: str, body: str, planners: list[str]) -> dict[str, list[dict]]:
    """
    The runs of each planner on one route and body, A* first, seeds in run order.

    Args:
        rows (list[dict]): all result rows.
        route (str): route name.
        body (str): body name.
        planners (list[str]): planners to show, in order.

    Returns:
        dict[str, list[dict]]: planner -> rows.
    """
    out = {}
    for p in planners:
        rs = [r for r in rows if r["route"] == route and r["body"] == body and r["planner"] == p]
        if rs:
            out[p] = rs
    return out


def load_run(row: dict, model: MoveModel) -> tuple:
    """
    Load a run's beta (with its smear spots added to the model) and beta.json.

    Args:
        row (dict): result row.
        model (MoveModel): the route's model.

    Returns:
        tuple: (Beta | None, dict | None).
    """
    run = Path(row["run_dir"])
    if not (run / "beta.pkl").exists() or not (run / "beta.json").exists():
        return None, None
    with open(run / "beta.pkl", "rb") as f:
        beta = pickle.load(f)
    bj = json.loads((run / "beta.json").read_text(encoding="utf-8"))
    if beta is None or not bj.get("betas"):
        return None, bj
    restore_smears(model, beta)
    return beta, bj


def run_label(row: dict) -> str:
    """
    Short name of a run: "astar" or "cem_s42".

    Args:
        row (dict): result row.

    Returns:
        str: label.
    """
    return row["planner"] if row["seed"] is None else f"{row['planner']}_s{row['seed']}"


def render_route(out: Path, route: str, body: str, runs: dict[str, list[dict]], dpi: int) -> dict:
    """
    Draw every state of every beta on one route, small (front view) and large (front + side).

    Args:
        out (Path): beta_grid folder.
        route (str): route name.
        body (str): body name.
        runs (dict[str, list[dict]]): planner -> rows.
        dpi (int): resolution of the small pictures.

    Returns:
        dict: {"numbers", "route_path", "runs": {label: {"row", "beta_json", "small", "large", "captions"}}}.
    """
    any_row = next(r for rs in runs.values() for r in rs)
    spec = json.loads((Path(any_row["run_dir"]) / "spec.json").read_text(encoding="utf-8"))
    cfg = load_config()
    model = MoveModel(load_route(spec["route"], cfg), load_body(spec["body"]), cfg)
    numbers = hold_numbers(Path(spec["route"]))
    loaded = {}
    for rs in runs.values():
        for r in rs:
            loaded[run_label(r)] = (r, *load_run(r, model))
    poses = [p for _, beta, _ in loaded.values() if beta for p in [beta.start_pose] + [m.pose_end for m in beta.moves]]
    scene = viz.Scene(model, poses) if poses else None
    result = {"numbers": numbers, "route_path": spec["route"], "runs": {}}
    for label, (row, beta, bj) in loaded.items():
        entry = {"row": row, "beta_json": bj, "small": [], "large": [], "captions": []}
        result["runs"][label] = entry
        if beta is None:
            continue
        entry["captions"] = captions(bj, numbers)
        folder = out / "pics" / route / label
        folder.mkdir(parents=True, exist_ok=True)
        states = [(beta.start_pose, None, [])] + [
            (m.pose_end, (beta.start_pose if i == 0 else beta.moves[i - 1].pose_end), list(m.limbs))
            for i, m in enumerate(beta.moves)]
        for i, (pose, prev, limbs) in enumerate(states):
            fig, ax = plt.subplots(figsize=(2.4, 3.3), dpi=dpi)
            draw_front(ax, scene, model, pose, prev, limbs, numbers)
            small = folder / f"s{i:02d}.png"
            fig.savefig(small, bbox_inches="tight")
            plt.close(fig)
            fig = plt.figure(figsize=(8.5, 6.2), dpi=120)
            gs = fig.add_gridspec(1, 2, width_ratios=[1.0, 0.8], wspace=0.15)
            draw_front(fig.add_subplot(gs[0, 0]), scene, model, pose, prev, limbs, numbers, fontsize=8)
            scene.draw_2d(fig.add_subplot(gs[0, 1]), model, pose, "side")
            fig.suptitle(f"{route}, {label}\n{entry['captions'][i]}", fontsize=9)
            large = folder / f"l{i:02d}.png"
            fig.savefig(large, bbox_inches="tight")
            plt.close(fig)
            entry["small"].append(small)
            entry["large"].append(large)
    result["model"], result["scene"] = model, scene
    result["betas"] = {label: beta for label, (_, beta, _) in loaded.items()}
    return result


def run_summary(row: dict, astar_cost: float | None) -> str:
    """
    One-line summary of a run for a column header.

    Args:
        row (dict): result row.
        astar_cost (float | None): A*'s cost on the same route and body.

    Returns:
        str: text.
    """
    if not row.get("success"):
        why = row.get("stop") or ("error" if row.get("error") else "no beta")
        return f"no beta ({why}), {row.get('runtime_s') or 0:.0f} s"
    ratio = f", {row['total_cost'] / astar_cost:.2f} x A star" if astar_cost else ""
    return f"cost {row['total_cost']:.1f}{ratio}, {row['n_moves']} moves, {row['runtime_s']:.0f} s"


def page_section(route: str, data: dict, runs: dict[str, list[dict]], out: Path, photo: Path | None) -> str:
    """
    HTML of one route: photo, summary and the planner columns.

    Args:
        route (str): route name.
        data (dict): render_route's result.
        runs (dict[str, list[dict]]): planner -> rows.
        out (Path): beta_grid folder (links are relative to it).
        photo (Path | None): numbered route photo.

    Returns:
        str: HTML.
    """
    astar = runs.get("astar", [{}])[0]
    astar_cost = astar.get("total_cost") if astar.get("success") else None
    h = [f"<section class='route' id='{route}'><h2>{html.escape(route)}</h2>"]
    if photo is not None:
        h.append(f"<details><summary>route photo (hold numbers)</summary><img class='photo' "
                 f"src='{Path(_rel(photo, out)).as_posix()}'></details>")
    h.append("<div class='grid'>")
    for p, rs in runs.items():
        chosen = median_run(rs) or rs[0]
        h.append(f"<div class='col' data-planner='{p}'><div class='head'><b>{NAMES.get(p, p)}</b>")
        if len(rs) > 1:
            h.append("<div class='seeds'>")
            for r in rs:
                lab = run_label(r)
                mark = " checked" if r is chosen else ""
                h.append(f"<label><input type='radio' name='{route}_{p}' value='{lab}'{mark} "
                         f"onchange=\"pick('{route}','{p}','{lab}')\"> seed {r['seed']}</label>")
            h.append("</div>")
        for r in rs:
            lab = run_label(r)
            hidden = "" if r is chosen else " hidden"
            h.append(f"<div class='sum{hidden}' data-run='{lab}'>{html.escape(run_summary(r, astar_cost))}</div>")
        h.append("</div>")
        for r in rs:
            lab = run_label(r)
            e = data["runs"][lab]
            hidden = "" if r is chosen else " hidden"
            h.append(f"<div class='lane{hidden}' data-run='{lab}'>")
            if not e["small"]:
                h.append("<div class='card empty'>no beta</div>")
            for i, (s, lg) in enumerate(zip(e["small"], e["large"])):
                h.append(f"<div class='card'><a href='{_rel(lg, out)}' target='_blank'>"
                         f"<img loading='lazy' src='{_rel(s, out)}'></a>"
                         f"<p>{html.escape(e['captions'][i])}</p></div>")
            h.append("</div>")
        h.append("</div>")
    h.append("</div></section>")
    return "\n".join(h)


def _rel(path: Path, base: Path) -> str:
    """
    Path relative to a folder, with forward slashes, for links in the page.

    Args:
        path (Path): file.
        base (Path): folder the page is in.

    Returns:
        str: relative path.
    """
    import os
    return Path(os.path.relpath(Path(path).resolve(), Path(base).resolve())).as_posix()


PAGE_HEAD = """<!DOCTYPE html><html><head><meta charset='utf-8'><title>Betas side by side</title>
<style>
body{font-family:system-ui,sans-serif;margin:16px;color:#222}
nav{position:sticky;top:0;background:#fff;padding:6px 0;border-bottom:1px solid #ccc;z-index:5}
nav button{margin:2px;padding:4px 10px;cursor:pointer}nav button.on{background:#333;color:#fff}
.route{display:none}.route.on{display:block}
.grid{display:flex;gap:8px;align-items:flex-start;overflow-x:auto}
.col{flex:0 0 250px}.head{height:118px;font-size:12px;border-bottom:2px solid #999;margin-bottom:6px}
.seeds label{margin-right:6px;font-size:12px}.sum{color:#444;margin-top:4px}
.card{height:450px;border-bottom:1px solid #eee;margin-bottom:4px;overflow:hidden}
.card img{width:240px}.card p{font-size:11.5px;margin:2px 0}.empty{color:#a00;padding:20px 0}
.hidden{display:none}.photo{max-height:900px;margin:8px 0}
.legend{font-size:12px;color:#555}
</style><script>
function pick(route, planner, run){
  document.querySelectorAll(`#${route} .col[data-planner='${planner}'] [data-run]`).forEach(
    e => e.classList.toggle('hidden', e.dataset.run !== run));
}
function show(route){
  document.querySelectorAll('.route').forEach(e => e.classList.toggle('on', e.id === route));
  document.querySelectorAll('nav button').forEach(b => b.classList.toggle('on', b.dataset.r === route));
}
</script></head><body>
<h1>Betas side by side</h1>
<p class='legend'>One column per planner, one row per move: move i of every planner is on the same row.
For a solver the seed with the median cost is shown first; the buttons switch seeds. Holds are numbered by
height (top hold last), as on the route photos. Dashed purple arrow: the path of the limb that moved. Contact
rings: green = light load, red = near the limit. Click a picture for a larger front and side view.</p>
"""


def report_figure(out: Path, route: str, data: dict, runs: dict[str, list[dict]], per_part: int) -> list[Path]:
    """
    Report figures: one row per planner (A* and each solver's median-cost seed), one column
    per state, split into parts of per_part states.

    Args:
        out (Path): beta_grid folder.
        route (str): route name.
        data (dict): render_route's result.
        runs (dict[str, list[dict]]): planner -> rows.
        per_part (int): states per figure.

    Returns:
        list[Path]: written files.
    """
    lanes = []
    for p, rs in runs.items():
        r = median_run(rs)
        if r is None:
            lanes.append((p, None, None, None))
            continue
        lab = run_label(r)
        lanes.append((p, r, data["betas"][lab], data["runs"][lab]["beta_json"]))
    n_states = max([len(b.moves) + 1 for _, _, b, _ in lanes if b] or [1])
    model, scene, numbers = data["model"], data["scene"], data["numbers"]
    files = []
    for part, start in enumerate(range(0, n_states, per_part), 1):
        cols = list(range(start, min(n_states, start + per_part)))
        fig, axes = plt.subplots(len(lanes), len(cols), figsize=(1.9 * len(cols) + 0.6, 2.9 * len(lanes)),
                                 squeeze=False, dpi=150)
        for li, (p, r, beta, bj) in enumerate(lanes):
            for ci, i in enumerate(cols):
                ax = axes[li][ci]
                if beta is None or i > len(beta.moves):
                    ax.axis("off")
                    if beta is None and ci == 0:
                        ax.text(0.5, 0.5, "no beta", ha="center", va="center", fontsize=9, color="#a00",
                                transform=ax.transAxes)
                    continue
                prev = None if i == 0 else (beta.start_pose if i == 1 else beta.moves[i - 2].pose_end)
                pose = beta.start_pose if i == 0 else beta.moves[i - 1].pose_end
                limbs = [] if i == 0 else list(beta.moves[i - 1].limbs)
                draw_front(ax, scene, model, pose, prev, limbs, numbers, fontsize=5)
                ax.set_xticks([])
                ax.set_yticks([])
                ax.set_title(short_caption(bj, numbers, i), fontsize=6.5)
            seed = "" if r is None or r["seed"] is None else f"\nseed {r['seed']} (median)"
            cost = "" if r is None else f"\ncost {r['total_cost']:.1f}, {r['n_moves']} moves"
            axes[li][0].set_ylabel(f"{NAMES.get(p, p)}{seed}{cost}", fontsize=8, rotation=0, ha="right", va="center")
        fig.suptitle(f"{route}: betas side by side (part {part})", fontsize=10)
        fig.tight_layout()
        path = out / "report" / f"{route}_part{part}.png"
        path.parent.mkdir(parents=True, exist_ok=True)
        fig.savefig(path, bbox_inches="tight")
        plt.close(fig)
        files.append(path)
    rows_md = [f"# {route}: moves side by side", "",
               "Median-cost seed of each solver; holds numbered by height (top hold last).", "",
               "| move | " + " | ".join(NAMES.get(p, p) + ("" if r is None or r["seed"] is None else f" (seed {r['seed']})")
                                      for p, r, _, _ in lanes) + " |",
               "|---|" + "---|" * len(lanes)]
    for i in range(n_states):
        cells = []
        for p, r, beta, bj in lanes:
            if beta is None or i > len(beta.moves):
                cells.append("")
            else:
                text = captions(bj, numbers)[i]
                text = text[len("start: "):] if i == 0 else text.split(". ", 1)[-1]
                cells.append(text.replace("|", "/"))
        rows_md.append(f"| {i if i else 'start'} | " + " | ".join(cells) + " |")
    totals = [("" if r is None else f"{r['total_cost']:.1f}") for _, r, _, _ in lanes]
    rows_md.append("| **cost** | " + " | ".join(totals) + " |")
    md = out / "report" / f"{route}_moves.md"
    md.write_text("\n".join(rows_md) + "\n", encoding="utf-8")
    files.append(md)
    return files


def main() -> None:
    """
    Command line: draw the states and write the review page and report figures.

    Returns:
        None
    """
    ap = argparse.ArgumentParser(description=__doc__.split("\n\n")[0])
    ap.add_argument("experiment", help="comparison folder (with results.csv)")
    ap.add_argument("--body", default="me")
    ap.add_argument("--routes", nargs="*", default=None, help="route names (default: all)")
    ap.add_argument("--planners", nargs="*", default=None, help="planners in column order (default: all)")
    ap.add_argument("--photos", default=None, help="folder with numbered route photos route_<name>.png "
                    "(input/ is also searched)")
    ap.add_argument("--per-part", type=int, default=10, help="states per report figure")
    ap.add_argument("--dpi", type=int, default=130, help="resolution of the small pictures")
    args = ap.parse_args()
    exp = Path(args.experiment)
    rows = read_rows(exp / "results.csv")
    out = exp / "beta_grid"
    present = {r["planner"] for r in rows}
    planners = args.planners or [p for p in PLANNER_ORDER if p in present] + sorted(present - set(PLANNER_ORDER))
    routes = args.routes or sorted({r["route"] for r in rows if r["body"] == args.body},
                                   key=lambda n: (not n.startswith("route_") or "wall" in n, n))
    sections, buttons = [], []
    for route in routes:
        runs = route_runs(rows, route, args.body, planners)
        if not runs:
            continue
        print(f"{route}: drawing {sum(len(v) for v in runs.values())} runs", flush=True)
        data = render_route(out, route, args.body, runs, args.dpi)
        photo = None
        for folder in [Path(args.photos)] if args.photos else []:
            if (folder / f"{route}.png").exists():
                photo = folder / f"{route}.png"
        if photo is None and Path(f"input/{route}.png").exists():
            photo = Path(f"input/{route}.png")
        sections.append(page_section(route, data, runs, out, photo))
        buttons.append(f"<button data-r='{route}' onclick=\"show('{route}')\">{html.escape(route)}</button>")
        for f in report_figure(out, route, data, runs, args.per_part):
            print("  ", f, flush=True)
    page = PAGE_HEAD + "<nav>" + "".join(buttons) + "</nav>\n" + "\n".join(sections)
    page += f"<script>show('{routes[0]}')</script></body></html>"
    (out / "review.html").write_text(page, encoding="utf-8")
    print(out / "review.html")


if __name__ == "__main__":
    main()
