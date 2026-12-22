"""
Report figures with the real frontal route photo behind every move.

Two steps:

1. cameras: fit, for each route, a pinhole camera (a 3x4 projection matrix) that maps the
   route file's 3D frame onto the frontal photo of the wall. The fit uses holds seen in both:
   their 3D centers and the centers of their 2D boxes in the photo.
   * Wall C (route-picker pages with 3D data): the page holds the photo, a 2D box for every
     detected hold and every hold's 3D record, so the camera is fitted on all of them
     (about 100 holds per wall).
   * Walls B, D, E (frontal pickers): the route file has hold_detection's frontal_camera.
     It gives a first projection; the wall's 3D holds are then matched to the frontal 2D
     holds (mutual nearest within a few pixels) and the camera is refitted on the matches.
   The holds' 3D centers are fitted in hold_detection's reconstruction frame (position_3d)
   and the camera is then moved to the route file's frame (position, which is the frame the
   beta's joint positions are written in) by a similarity transform fitted on the route's
   holds. The camera JSON records the fit error in pixels.

2. figures: for each route of a comparison folder, one row per planner (A star and the
   median-cost seed of each solver) and one column per state, with the climber drawn on the
   photo: left limbs blue, right limbs red, trunk dark, all with a white outline; a dashed
   purple arrow for the limb that moved; holds numbered as on the route photos
   (planner.beta_grid.hold_numbers). Written to <comparison>/beta_grid/report_photo/.

Usage:
    python -m planner.photo_report cameras --out DIR --route input/route_yellow_v3.json --picker PICK.html
    python -m planner.photo_report cameras --out DIR --route input/route_wallB_white_v3.json \\
        --frontal FRONTAL_SCENE.json --scene3d WALL_SCENE.json --hold-map ROUTE.log --photo-from PICK.html
    python -m planner.photo_report figures results/planner_comparison_2026-12-22 --cameras DIR
"""

from __future__ import annotations

import argparse
import base64
import io
import json
import re
from pathlib import Path

import matplotlib

matplotlib.use("Agg")
import matplotlib.patheffects as pe  # noqa: E402
import matplotlib.pyplot as plt  # noqa: E402
import numpy as np  # noqa: E402
from PIL import Image  # noqa: E402

from planner.beta_grid import NAMES, PLANNER_ORDER, hold_numbers, median_run, route_runs, short_caption  # noqa: E402
from planner.compare_planners import read_rows  # noqa: E402
from planner.viz import LEFT, RIGHT, TRUNK  # noqa: E402

STICK = [("pelvis", "lumbar"), ("lumbar", "neck"), ("neck", "head_top"), ("neck", "r_shoulder"),
         ("neck", "l_shoulder"), ("r_shoulder", "r_elbow"), ("r_elbow", "r_wrist"), ("r_wrist", "r_fingertip"),
         ("l_shoulder", "l_elbow"), ("l_elbow", "l_wrist"), ("l_wrist", "l_fingertip"), ("pelvis", "r_hip"),
         ("pelvis", "l_hip"), ("r_hip", "r_knee"), ("r_knee", "r_ankle"), ("r_ankle", "r_toe"),
         ("r_ankle", "r_heel"), ("r_heel", "r_toe"), ("l_hip", "l_knee"), ("l_knee", "l_ankle"),
         ("l_ankle", "l_toe"), ("l_ankle", "l_heel"), ("l_heel", "l_toe")]
MOVE_COLOR = "#8e24aa"


# ----------------------------------------------------------------------------- camera fitting

def fit_dlt(X: np.ndarray, x: np.ndarray) -> np.ndarray:
    """
    Fit a 3x4 projection matrix by the normalized direct linear transform.

    Args:
        X (np.ndarray): (n, 3) 3D points, n >= 6.
        x (np.ndarray): (n, 2) their pixels.

    Returns:
        np.ndarray: (3, 4) projection P with x ~ P [X, 1].
    """
    X, x = np.asarray(X, float), np.asarray(x, float)
    mX = X.mean(0)
    sX = np.sqrt(3) / np.mean(np.linalg.norm(X - mX, axis=1))
    mx = x.mean(0)
    sx = np.sqrt(2) / np.mean(np.linalg.norm(x - mx, axis=1))
    T3 = np.diag([sX, sX, sX, 1.0])
    T3[:3, 3] = -sX * mX
    T2 = np.diag([sx, sx, 1.0])
    T2[:2, 2] = -sx * mx
    Xn = (T3 @ np.c_[X, np.ones(len(X))].T).T
    xn = (T2 @ np.c_[x, np.ones(len(x))].T).T
    rows = []
    for Xi, (u, v, _) in zip(Xn, xn):
        rows.append(np.r_[np.zeros(4), -Xi, v * Xi])
        rows.append(np.r_[Xi, np.zeros(4), -u * Xi])
    P = np.linalg.svd(np.array(rows))[2][-1].reshape(3, 4)
    return np.linalg.inv(T2) @ P @ T3


def project(P: np.ndarray, X: np.ndarray) -> np.ndarray:
    """
    Project 3D points with a 3x4 matrix.

    Args:
        P (np.ndarray): (3, 4) projection.
        X (np.ndarray): (n, 3) or (3,) points.

    Returns:
        np.ndarray: (n, 2) or (2,) pixels.
    """
    X = np.asarray(X, float)
    one = X.ndim == 1
    X = np.atleast_2d(X)
    h = (P @ np.c_[X, np.ones(len(X))].T).T
    px = h[:, :2] / h[:, 2:3]
    return px[0] if one else px


def robust_fit(X: np.ndarray, x: np.ndarray, rounds: int = 3) -> tuple[np.ndarray, np.ndarray]:
    """
    Fit the camera, drop points more than three median errors away (never below 15 px), refit.

    Args:
        X (np.ndarray): (n, 3) 3D points.
        x (np.ndarray): (n, 2) pixels.
        rounds (int): how many times to drop outliers and refit.

    Returns:
        tuple[np.ndarray, np.ndarray]: projection matrix, boolean mask of the points kept.
    """
    keep = np.ones(len(X), bool)
    for _ in range(rounds):
        P = fit_dlt(X[keep], x[keep])
        err = np.linalg.norm(project(P, X) - x, axis=1)
        keep = err <= max(15.0, 3 * float(np.median(err[keep])))
    return fit_dlt(X[keep], x[keep]), keep


def similarity(A: np.ndarray, B: np.ndarray) -> tuple[np.ndarray, float]:
    """
    Similarity transform (scale, rotation, translation) taking points A onto points B (Umeyama).

    Args:
        A (np.ndarray): (n, 3) points in the first frame.
        B (np.ndarray): (n, 3) the same points in the second frame.

    Returns:
        tuple[np.ndarray, float]: (4, 4) matrix T with B ~ T [A, 1], and the largest residual (m of B).
    """
    A, B = np.asarray(A, float), np.asarray(B, float)
    ma, mb = A.mean(0), B.mean(0)
    A0, B0 = A - ma, B - mb
    U, S, Vt = np.linalg.svd(B0.T @ A0)
    D = np.diag([1.0, 1.0, np.sign(np.linalg.det(U @ Vt))])
    R = U @ D @ Vt
    s = float(np.trace(np.diag(S) @ D) / np.sum(A0 ** 2))
    T = np.eye(4)
    T[:3, :3] = s * R
    T[:3, 3] = mb - s * R @ ma
    res = np.linalg.norm((T[:3, :3] @ A.T).T + T[:3, 3] - B, axis=1)
    return T, float(res.max())


def read_picker(path: Path) -> tuple[Image.Image, list[dict], dict | None]:
    """
    Read the photo, the 2D hold boxes and (wall C pages only) the 3D hold records of a route-picker page.

    Args:
        path (Path): the picker HTML page written by hold_detection.

    Returns:
        tuple[Image.Image, list[dict], dict | None]: photo, HOLDS (id and normalized box
            [x0, y0, x1, y1]), HOLD_DATA (id -> hold record) or None.
    """
    page = Path(path).read_text(encoding="utf-8")
    data = re.search(r"data:image/jpeg;base64,([A-Za-z0-9+/=]+)", page).group(1)
    img = Image.open(io.BytesIO(base64.b64decode(data))).convert("RGB")

    def const(name: str):
        """
        Parse one `const NAME = <json>;` of the page.

        Args:
            name (str): the constant's name.

        Returns:
            object: its JSON value.
        """
        key = f"const {name} = "
        i = page.index(key) + len(key)
        return json.JSONDecoder().raw_decode(page[i:])[0]

    return img, const("HOLDS"), const("HOLD_DATA")


def _route_to_recon(route: dict) -> tuple[np.ndarray, float]:
    """
    Similarity from the route file's frame (position) to hold_detection's reconstruction frame (position_3d).

    Args:
        route (dict): route file JSON.

    Returns:
        tuple[np.ndarray, float]: (4, 4) transform and its largest residual on the route's holds.
    """
    A = np.array([h["position"] for h in route["holds"]], float)
    B = np.array([h["position_3d"] for h in route["holds"]], float)
    return similarity(A, B)


def camera_from_picker(route_path: Path, picker: Path) -> tuple[Image.Image, np.ndarray, dict]:
    """
    Fit a route's camera from a wall C route-picker page (all its holds with 3D records).

    Args:
        route_path (Path): route file JSON.
        picker (Path): picker page with HOLDS and HOLD_DATA.

    Returns:
        tuple[Image.Image, np.ndarray, dict]: photo, P (route file frame -> photo pixels), fit report.
    """
    route = json.loads(Path(route_path).read_text(encoding="utf-8"))
    img, boxes, data = read_picker(picker)
    if not data:
        raise ValueError(f"{picker} has no 3D hold records; use --frontal/--scene3d")
    W, H = img.size
    box = {b["id"]: b["box"] for b in boxes}
    ids = [i for i in box if data.get(i) and data[i].get("position_3d")]
    X = np.array([data[i]["position_3d"] for i in ids], float)
    x = np.array([[(box[i][0] + box[i][2]) / 2 * W, (box[i][1] + box[i][3]) / 2 * H] for i in ids])
    P_recon, keep = robust_fit(X, x)
    err = np.linalg.norm(project(P_recon, X) - x, axis=1)
    T, sim_res = _route_to_recon(route)
    P = P_recon @ T
    own = [(project(P, h["position"]), box[h["id"]]) for h in route["holds"] if h["id"] in box]
    own_err = [float(np.linalg.norm(p - [(b[0] + b[2]) / 2 * W, (b[1] + b[3]) / 2 * H])) for p, b in own]
    fit = dict(method="picker holds (DLT)", holds_used=int(keep.sum()), holds_seen=len(ids),
               median_px=round(float(np.median(err[keep])), 1), p90_px=round(float(np.percentile(err[keep], 90)), 1),
               route_holds_median_px=round(float(np.median(own_err)), 1), route_holds_max_px=round(max(own_err), 1),
               similarity_residual_m=round(sim_res, 5), source=str(picker))
    return img, P, fit


def camera_from_frontal(route_path: Path, frontal_scene: Path, scene3d: Path, hold_map_log: Path,
                        photo_from: Path) -> tuple[Image.Image, np.ndarray, dict]:
    """
    Fit a route's camera for a frontal photo (walls B, D, E): start from the route file's
    frontal_camera, match the wall's 3D holds to the frontal 2D holds, refit.

    Args:
        route_path (Path): route file JSON (with frontal_camera).
        frontal_scene (Path): hold_detection's frontal 2D scene.json of the route's photo.
        scene3d (Path): the wall's 3D scene.json (holds with position_3d).
        hold_map_log (Path): the route's .log from hold_detection (hold_map: frontal id -> 3D id),
            used only to measure the error on the route's own holds.
        photo_from (Path): the frontal picker page that embeds the photo.

    Returns:
        tuple[Image.Image, np.ndarray, dict]: photo, P (route file frame -> photo pixels), fit report.
    """
    route = json.loads(Path(route_path).read_text(encoding="utf-8"))
    img, _, _ = read_picker(photo_from)
    W, H = img.size
    cam = route["frontal_camera"]
    K = np.array([[cam["fx"], 0, cam["cx"]], [0, cam["fy"], cam["cy"]], [0, 0, 1.0]])
    Rt = np.c_[np.array(cam["rotation"], float), np.array(cam["translation"], float)]
    to_photo = np.diag([W / cam["width"], H / cam["height"], 1.0])
    P_recon = to_photo @ K @ Rt
    f2d = {h["id"]: np.array(h["position_2d_normalized"], float) * [W, H]
           for h in json.loads(Path(frontal_scene).read_text(encoding="utf-8"))["holds"]}
    h3d = {h["id"]: np.array(h["position_3d"], float)
           for h in json.loads(Path(scene3d).read_text(encoding="utf-8"))["holds"] if h.get("position_3d")}
    fids, fpx = list(f2d), np.array(list(f2d.values()))
    hids, hX = list(h3d), np.array(list(h3d.values()))
    pairs: list[tuple[int, int]] = []
    for radius in (40.0, 25.0, 15.0):
        proj = project(P_recon, hX)
        d = np.linalg.norm(proj[:, None, :] - fpx[None, :, :], axis=2)
        pairs = [(i, j) for i, j in enumerate(d.argmin(1)) if d[:, j].argmin() == i and d[i, j] <= radius]
        if len(pairs) < 8:
            raise ValueError(f"only {len(pairs)} holds matched for {route_path}")
        P_recon, keep = robust_fit(hX[[i for i, _ in pairs]], fpx[[j for _, j in pairs]])
    X, x = hX[[i for i, _ in pairs]], fpx[[j for _, j in pairs]]
    err = np.linalg.norm(project(P_recon, X) - x, axis=1)
    T, sim_res = _route_to_recon(route)
    P = P_recon @ T
    hmap = {m["hold_id"]: m["frontal_hold_id"]
            for m in json.loads(Path(hold_map_log).read_text(encoding="utf-8"))["hold_map"]}
    own_err = [float(np.linalg.norm(project(P, h["position"]) - f2d[hmap[h["id"]]]))
               for h in route["holds"] if h["id"] in hmap]
    fit = dict(method="frontal_camera, then matched holds (DLT)", holds_used=int(keep.sum()), holds_matched=len(pairs),
               median_px=round(float(np.median(err[keep])), 1), p90_px=round(float(np.percentile(err[keep], 90)), 1),
               route_holds_median_px=round(float(np.median(own_err)), 1), route_holds_max_px=round(max(own_err), 1),
               similarity_residual_m=round(sim_res, 5), source=str(frontal_scene))
    return img, P, fit


def save_camera(out: Path, route_path: Path, img: Image.Image, P: np.ndarray, fit: dict) -> Path:
    """
    Write a route's photo and camera.

    Args:
        out (Path): folder.
        route_path (Path): route file (its stem names the files).
        img (Image.Image): the photo.
        P (np.ndarray): (3, 4) projection, route file frame -> photo pixels.
        fit (dict): fit report.

    Returns:
        Path: the camera JSON.
    """
    out.mkdir(parents=True, exist_ok=True)
    stem = Path(route_path).stem
    img.save(out / f"{stem}_frontal.jpg", quality=92)
    cam = dict(route=stem, photo=f"{stem}_frontal.jpg", width=img.size[0], height=img.size[1],
               P=[[float(v) for v in row] for row in P], fit=fit)
    path = out / f"{stem}_camera.json"
    path.write_text(json.dumps(cam, indent=1) + "\n", encoding="utf-8")
    return path


# ----------------------------------------------------------------------------- figures

def held_positions(beta_json: dict) -> list[tuple[dict, dict, list[str]]]:
    """
    The held positions of a beta: joints, contacts and the limbs that moved to get there.

    Args:
        beta_json (dict): the run's beta.json (joints are in the route file's frame).

    Returns:
        list[tuple[dict, dict, list[str]]]: (joints, contacts, moved limbs) per state, start first.
    """
    b = beta_json["betas"][0]
    out = [(b["start"]["pose"]["joints"], b["start"]["contacts"], [])]
    for m in b["moves"]:
        out.append((m["end_pose"]["joints"], m["contacts_after"], list(m["limbs"])))
    return out


def limb_end(joints: dict, limb: str, contact: dict | None) -> str:
    """
    The joint that marks a limb's end: the grip for a hand, the heel for a heel hook, else the toe.

    Args:
        joints (dict): joint name -> position.
        limb (str): "LH", "RH", "LF" or "RF".
        contact (dict | None): the limb's contact ({"hold_id", "kind"}) or None.

    Returns:
        str: joint name.
    """
    side = limb[0].lower()
    if limb.endswith("H"):
        return f"{side}_grip"
    return f"{side}_heel" if contact and contact.get("kind") == "heel" else f"{side}_toe"


def _color(a: str, b: str) -> str:
    """
    Segment color by body side, as in the planner's other pictures.

    Args:
        a (str): first joint.
        b (str): second joint.

    Returns:
        str: color.
    """
    trunk = ("neck", "pelvis")
    if any(n.startswith("l_") for n in (a, b)) and not any(n in trunk for n in (a, b)):
        return LEFT
    if any(n.startswith("r_") for n in (a, b)) and not any(n in trunk for n in (a, b)):
        return RIGHT
    return TRUNK


def draw_state(ax, crop: np.ndarray, box: tuple[int, int, int, int], P: np.ndarray, state: tuple,
               prev: tuple | None, holds_px: dict[int, np.ndarray], lw: float = 1.6) -> None:
    """
    Draw one held position on the cropped photo.

    Args:
        ax (matplotlib.axes.Axes): axis.
        crop (np.ndarray): the photo crop (H, W, 3).
        box (tuple[int, int, int, int]): crop box (x0, y0, x1, y1) in photo pixels.
        P (np.ndarray): (3, 4) projection, route file frame -> photo pixels.
        state (tuple): (joints, contacts, moved limbs) of this position.
        prev (tuple | None): the previous position, for the moving limb's arrow.
        holds_px (dict[int, np.ndarray]): hold number -> pixel of its center.
        lw (float): line width.

    Returns:
        None
    """
    x0, y0, x1, y1 = box
    ax.imshow(crop, extent=(x0, x1, y1, y0), interpolation="bilinear")
    for n, p in holds_px.items():
        ax.text(p[0] + 6, p[1] - 6, str(n), fontsize=5.5, color="white", fontweight="bold", zorder=6,
                path_effects=[pe.withStroke(linewidth=1.6, foreground="black")])
    joints, contacts, moved = state
    px = {k: project(P, v) for k, v in joints.items()}
    outline = [pe.withStroke(linewidth=lw + 1.6, foreground="white")]
    for a, b in STICK:
        ax.plot([px[a][0], px[b][0]], [px[a][1], px[b][1]], color=_color(a, b), lw=lw, solid_capstyle="round",
                zorder=4, path_effects=outline)
    head = px["head_com"]
    ax.scatter([head[0]], [head[1]], s=28, color="#f2d3b3", edgecolors=TRUNK, linewidths=0.8, zorder=5)
    for limb, c in contacts.items():
        if c:
            p = px[limb_end(joints, limb, c)]
            ax.scatter([p[0]], [p[1]], s=30, facecolors="none", edgecolors="#ffeb3b", linewidths=1.2, zorder=5)
    if prev is not None:
        pj, pc, _ = prev
        for limb in moved:
            a = project(P, pj[limb_end(pj, limb, pc.get(limb))])
            b = px[limb_end(joints, limb, contacts.get(limb))]
            ax.annotate("", xy=b, xytext=a, zorder=7,
                        arrowprops=dict(arrowstyle="->", color=MOVE_COLOR, lw=1.4, linestyle="--",
                                        path_effects=[pe.withStroke(linewidth=2.6, foreground="white")]))
    ax.set_xlim(x0, x1)
    ax.set_ylim(y1, y0)
    ax.set_xticks([])
    ax.set_yticks([])


def crop_box(points: np.ndarray, W: int, H: int, margin: float = 0.06) -> tuple[int, int, int, int]:
    """
    A crop of the photo around the given pixels, with a margin, inside the photo.

    Args:
        points (np.ndarray): (n, 2) pixels to keep in view.
        W (int): photo width.
        H (int): photo height.
        margin (float): margin as a share of the larger side of the points' box.

    Returns:
        tuple[int, int, int, int]: (x0, y0, x1, y1).
    """
    lo, hi = points.min(0), points.max(0)
    m = margin * float(max(hi - lo))
    x0, y0 = max(0, int(lo[0] - m)), max(0, int(lo[1] - m))
    x1, y1 = min(W, int(hi[0] + m)), min(H, int(hi[1] + m))
    return x0, y0, x1, y1


def route_figures(exp: Path, route: str, runs: dict[str, list[dict]], cam_dir: Path, per_part: int) -> list[Path]:
    """
    Photo report figures of one route: one row per planner, one column per state.

    Args:
        exp (Path): comparison folder.
        route (str): route name.
        runs (dict[str, list[dict]]): planner -> result rows (planner.beta_grid.route_runs).
        cam_dir (Path): folder with <route>_camera.json and the photo.
        per_part (int): states per figure.

    Returns:
        list[Path]: written figures.
    """
    cam = json.loads((cam_dir / f"{route}_camera.json").read_text(encoding="utf-8"))
    P = np.array(cam["P"], float)
    photo = np.asarray(Image.open(cam_dir / cam["photo"]).convert("RGB"))
    H, W = photo.shape[:2]
    route_path = Path("input") / f"{route}.json"
    numbers = hold_numbers(route_path)
    route_file = json.loads(route_path.read_text(encoding="utf-8"))
    holds_px = {numbers[h["id"]]: project(P, h["position"]) for h in route_file["holds"] if h["id"] in numbers}
    lanes = []
    for p, rs in runs.items():
        r = median_run(rs)
        bj = json.loads((Path(r["run_dir"]) / "beta.json").read_text(encoding="utf-8")) if r else None
        lanes.append((p, r, bj, held_positions(bj) if bj and bj.get("betas") else None))
    pts = [np.array(list(holds_px.values()))]
    for _, _, _, states in lanes:
        for joints, _, _ in states or []:
            pts.append(project(P, np.array(list(joints.values()), float)))
    box = crop_box(np.vstack(pts), W, H)
    crop = photo[box[1]:box[3], box[0]:box[2]]
    aspect = (box[3] - box[1]) / max(1, box[2] - box[0])
    n_states = max([len(s) for *_, s in lanes if s] or [1])
    files = []
    out = exp / "beta_grid" / "report_photo"
    out.mkdir(parents=True, exist_ok=True)
    for part, start in enumerate(range(0, n_states, per_part), 1):
        cols = list(range(start, min(n_states, start + per_part)))
        cw = 1.55
        fig, axes = plt.subplots(len(lanes), len(cols), figsize=(cw * len(cols) + 0.9, (cw * aspect + 0.3) * len(lanes)),
                                 squeeze=False, dpi=170)
        for li, (p, r, bj, states) in enumerate(lanes):
            for ci, i in enumerate(cols):
                ax = axes[li][ci]
                if states is None or i >= len(states):
                    ax.axis("off")
                    if states is None and ci == 0:
                        ax.text(0.5, 0.5, "no beta", ha="center", va="center", fontsize=9, color="#a00",
                                transform=ax.transAxes)
                    continue
                draw_state(ax, crop, box, P, states[i], states[i - 1] if i else None, holds_px)
                ax.set_title(short_caption(bj, numbers, i), fontsize=6)
            seed = "" if r is None or r["seed"] is None else f"\nseed {r['seed']} (median)"
            cost = "" if r is None else f"\ncost {r['total_cost']:.1f}, {r['n_moves']} moves"
            axes[li][0].set_ylabel(f"{NAMES.get(p, p)}{seed}{cost}", fontsize=7.5, rotation=0, ha="right", va="center")
        fig.suptitle(f"{route}: betas side by side on the route photo (part {part})", fontsize=10)
        fig.tight_layout()
        path = out / f"{route}_part{part}.png"
        fig.savefig(path, bbox_inches="tight")
        plt.close(fig)
        files.append(path)
    return files


def main(argv: list[str] | None = None) -> None:
    """
    Command line: fit a route's camera, or draw the photo report figures of a comparison.

    Args:
        argv (list[str] | None): arguments (sys.argv[1:] if None).

    Returns:
        None
    """
    ap = argparse.ArgumentParser(prog="python -m planner.photo_report", description=__doc__.split("\n\n")[0])
    sub = ap.add_subparsers(dest="cmd", required=True)
    c = sub.add_parser("cameras", help="fit one route's camera and save it with the photo")
    c.add_argument("--out", required=True, help="folder for <route>_camera.json and <route>_frontal.jpg")
    c.add_argument("--route", required=True, help="route file JSON")
    c.add_argument("--picker", help="wall C route-picker page (photo, 2D boxes and 3D hold records)")
    c.add_argument("--frontal", help="frontal 2D scene.json (walls B, D, E)")
    c.add_argument("--scene3d", help="the wall's 3D scene.json")
    c.add_argument("--hold-map", help="the route's hold_detection .log (hold_map)")
    c.add_argument("--photo-from", help="frontal picker page that embeds the photo")
    f = sub.add_parser("figures", help="draw the photo report figures of a comparison")
    f.add_argument("experiment", help="comparison folder (with results.csv)")
    f.add_argument("--cameras", required=True, help="folder written by the cameras command")
    f.add_argument("--body", default="me")
    f.add_argument("--routes", nargs="*", default=None)
    f.add_argument("--planners", nargs="*", default=None)
    f.add_argument("--per-part", type=int, default=10)
    args = ap.parse_args(argv)
    if args.cmd == "cameras":
        if args.picker:
            img, P, fit = camera_from_picker(Path(args.route), Path(args.picker))
        else:
            img, P, fit = camera_from_frontal(Path(args.route), Path(args.frontal), Path(args.scene3d),
                                              Path(args.hold_map), Path(args.photo_from))
        print(save_camera(Path(args.out), Path(args.route), img, P, fit), json.dumps(fit))
        return
    exp = Path(args.experiment)
    rows = read_rows(exp / "results.csv")
    present = {r["planner"] for r in rows}
    planners = args.planners or [p for p in PLANNER_ORDER if p in present]
    routes = args.routes or sorted({r["route"] for r in rows if r["body"] == args.body},
                                   key=lambda n: ("wall" in n, n))
    for route in routes:
        if not (Path(args.cameras) / f"{route}_camera.json").exists():
            print(f"{route}: no camera, skipped")
            continue
        for path in route_figures(exp, route, route_runs(rows, route, args.body, planners), Path(args.cameras),
                                  args.per_part):
            print(path, flush=True)


if __name__ == "__main__":
    main()
