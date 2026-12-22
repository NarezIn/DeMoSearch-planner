"""
Matplotlib visualization of betas: one 3D image per state, an animation that
interpolates between optimized poses (with the center-of-mass arc of dynamic
moves), and side-by-side comparisons of two climbers on the same route.

Plot axes are wall coordinates: x = along the wall to the climber's right,
y = into the wall, z = height above the wall bottom. The camera looks at the
wall from behind the climber.
"""

from __future__ import annotations

import math
from pathlib import Path

import matplotlib

matplotlib.use("Agg")
import matplotlib.pyplot as plt  # noqa: E402
import numpy as np  # noqa: E402
from matplotlib import animation  # noqa: E402

from planner.body import FEET, HANDS, STICK_SEGMENTS  # noqa: E402
from planner.moves import Move, MoveModel, state_str  # noqa: E402
from planner.search import Beta  # noqa: E402
from planner.statics import PoseResult, contact_point  # noqa: E402

LEFT, RIGHT, TRUNK = "#1f6fd1", "#d1361f", "#222222"


def _to_plot(model: MoveModel, P: np.ndarray) -> np.ndarray:
    """
    World points to plot coordinates (u, -w, height).

    Args:
        model (MoveModel): model (wall frame and floor).
        P (np.ndarray): (..., 3) world points.

    Returns:
        np.ndarray: (..., 3) plot coordinates.
    """
    uvw = np.asarray(P) @ model.wall.R_base
    out = np.empty_like(uvw)
    out[..., 0] = uvw[..., 0]
    out[..., 1] = -uvw[..., 2]
    out[..., 2] = uvw[..., 1] - model.wall.floor_y
    return out


def _segment_color(a: str, b: str) -> str:
    """
    Color of a stick-figure segment by body side.

    Args:
        a (str): first point name.
        b (str): second point name.

    Returns:
        str: color.
    """
    names = (a, b)
    if any(n.startswith("l_") for n in names) and not any(n in ("neck", "pelvis") for n in names):
        return LEFT
    if any(n.startswith("r_") for n in names) and not any(n in ("neck", "pelvis") for n in names):
        return RIGHT
    return TRUNK


def _load_color(r: float) -> tuple:
    """
    Green-to-red color for a load ratio.

    Args:
        r (float): ratio of max (0..1+).

    Returns:
        tuple: RGBA color.
    """
    return plt.cm.RdYlGn_r(float(np.clip(r / 0.8, 0.0, 1.0)))


class Scene:
    """Draws the route and stick figures on a 3D axis with fixed limits."""

    def __init__(self, model: MoveModel, poses: list[PoseResult]):
        """
        Precompute the wall surface and axis limits.

        Args:
            model (MoveModel): model.
            poses (list[PoseResult]): poses that will be drawn (for limits).

        Returns:
            None
        """
        self.model = model
        self.vp = model.cfg.viz
        route_ids = list(model.route.holds)
        pts = [model.pos(h) for h in route_ids]
        for p in poses:
            pts.extend(model.sk.fk(p.q).P)
        X = _to_plot(model, np.array(pts))
        self.lo = X.min(axis=0) - np.array([0.25, 0.3, 0.0])
        self.hi = X.max(axis=0) + np.array([0.25, 0.3, 0.2])
        self.lo[2] = 0.0
        uu = np.linspace(self.lo[0], self.hi[0], 14)
        vv = np.linspace(model.wall.floor_y, model.wall.floor_y + self.hi[2], 18)
        U, V = np.meshgrid(uu, vv)
        W = model.wall.depth_at(U, V)
        self.wall_grid = (U, -W, V - model.wall.floor_y)

    def axis(self, fig, pos=111):
        """
        Create a 3D axis with the scene's limits and camera.

        Args:
            fig (matplotlib.figure.Figure): figure.
            pos (int | SubplotSpec): subplot position.

        Returns:
            Axes3D: the axis.
        """
        ax = fig.add_subplot(pos, projection="3d")
        ax.set_xlim(self.lo[0], self.hi[0])
        ax.set_ylim(self.lo[1], self.hi[1])
        ax.set_zlim(self.lo[2], self.hi[2])
        ax.set_box_aspect(self.hi - self.lo)
        ax.view_init(elev=self.vp.elev, azim=-90 + self.vp.azim_offset)
        ax.set_xlabel("x along wall (m)", fontsize=7)
        ax.set_ylabel("into wall (m)", fontsize=7)
        ax.set_zlabel("height (m)", fontsize=7)
        ax.tick_params(labelsize=6)
        return ax

    def draw_wall(self, ax, labels: bool = True) -> None:
        """
        Draw the wall surface and the holds.

        Args:
            ax (Axes3D): axis.
            labels (bool): write hold names.

        Returns:
            None
        """
        U, Y, Z = self.wall_grid
        ax.plot_surface(U, Y, Z, color="#c9c2b8", alpha=0.18, linewidth=0, shade=False)
        ax.plot_wireframe(U, Y, Z, color="#9a9187", linewidth=0.3, alpha=0.4)
        m = self.model
        for hid, h in m.route.holds.items():
            p = _to_plot(m, h.position)
            edge = "#ff8c00" if h.defaults_used else "black"
            size = 90 if (h.is_start or h.is_top) else 55
            ax.scatter(*p, s=size, color=h.color, edgecolors=edge, linewidths=1.4, depthshade=False)
            if labels:
                tag = h.short + ("*" if h.defaults_used else "")
                if h.is_start:
                    tag += " START"
                if h.is_top:
                    tag += " TOP"
                ax.text(p[0] + 0.05, p[1], p[2] + 0.03, tag, fontsize=6.5,
                        color="darkgreen" if h.is_start else ("darkred" if h.is_top else "black"))

    def draw_body(self, ax, model: MoveModel, pose: PoseResult, q: np.ndarray | None = None, alpha: float = 1.0,
                  contacts: bool = True, lw: float = 2.4) -> None:
        """
        Draw the stick figure and highlight its active contacts.

        Args:
            ax (Axes3D): axis.
            model (MoveModel): model (its skeleton gives the proportions).
            pose (PoseResult): pose (contacts and forces).
            q (np.ndarray | None): configuration to draw (defaults to pose.q).
            alpha (float): opacity.
            contacts (bool): highlight loaded contacts and reach targets.
            lw (float): line width.

        Returns:
            None
        """
        sk = model.sk
        kin = sk.fk(pose.q if q is None else q)
        X = _to_plot(model, kin.P)
        for a, b in STICK_SEGMENTS:
            ia, ib = sk.pidx(a), sk.pidx(b)
            ax.plot(*zip(X[ia], X[ib]), color=_segment_color(a, b), lw=lw, alpha=alpha, solid_capstyle="round")
        head = X[sk.pidx("head_com")]
        ax.scatter(*head, s=160 * (sk.seg.height / 1.75), color="#f2d3b3", edgecolors=TRUNK, alpha=alpha,
                   depthshade=False)
        if not contacts:
            return
        for c in pose.contacts:
            p = X[contact_point(sk, c.limb, c.kind)]
            r = pose.contact_ratios.get(c.limb, 0.0)
            ax.scatter(*p, s=170, facecolors="none", edgecolors=[_load_color(r)], linewidths=2.5, alpha=alpha,
                       depthshade=False)
        for limb, t in pose.reach.items():
            p = _to_plot(model, t)
            ax.scatter(*p, s=170, facecolors="none", edgecolors="#7a3fbf", linewidths=1.5, linestyle="--",
                       alpha=alpha, depthshade=False)


    def draw_2d(self, ax, model: MoveModel, pose: PoseResult, view: str) -> None:
        """
        Orthographic front or side view of the wall, holds and stick figure.

        Args:
            ax (matplotlib.axes.Axes): 2D axis.
            model (MoveModel): model.
            pose (PoseResult): pose to draw.
            view (str): "front" (along the wall vs height) or "side" (distance from wall vs height).

        Returns:
            None
        """
        d = 0 if view == "front" else 1
        sk = model.sk
        X = _to_plot(model, sk.fk(pose.q).P)
        if view == "side":
            # wall profile in the vertical plane through the pelvis (the wall curves sideways too)
            wall = model.wall
            u_b = float(X[sk.pidx("pelvis"), 0])
            vv = np.linspace(wall.floor_y, wall.floor_y + self.hi[2], 40)
            yy = -wall.depth_at(np.full_like(vv, u_b), vv)
            ax.fill_betweenx(vv - wall.floor_y, yy, self.hi[1], color="#c9c2b8", alpha=0.5, lw=0)
            ax.plot(yy, vv - wall.floor_y, color="#9a9187", lw=1)
        for hid, h in model.route.holds.items():
            p = _to_plot(model, h.position)
            ax.scatter(p[d], p[2], s=30 if not (h.is_start or h.is_top) else 55, color=h.color,
                       edgecolors="#ff8c00" if h.defaults_used else "black", linewidths=1.0, zorder=2)
            if view == "front":
                ax.text(p[d] + 0.04, p[2] + 0.02, h.short, fontsize=5.5, zorder=4)
        for a, b in STICK_SEGMENTS:
            ia, ib = sk.pidx(a), sk.pidx(b)
            ax.plot([X[ia, d], X[ib, d]], [X[ia, 2], X[ib, 2]], color=_segment_color(a, b), lw=1.8,
                    solid_capstyle="round", zorder=3)
        head = X[sk.pidx("head_com")]
        ax.scatter(head[d], head[2], s=70, color="#f2d3b3", edgecolors=TRUNK, zorder=4)
        for c in pose.contacts:
            p = X[contact_point(sk, c.limb, c.kind)]
            ax.scatter(p[d], p[2], s=90, facecolors="none", edgecolors=[_load_color(pose.contact_ratios.get(c.limb, 0))],
                       linewidths=2.0, zorder=5)
        ax.set_xlim(self.lo[d], self.hi[d])
        ax.set_ylim(self.lo[2], self.hi[2])
        ax.set_aspect("equal")
        ax.tick_params(labelsize=6)
        ax.set_title("front view" if view == "front" else "side view (wall on the right)", fontsize=7)
        ax.set_xlabel("x along wall (m)" if view == "front" else "into wall (m)", fontsize=6)
        ax.grid(alpha=0.3)


def _move_text(model: MoveModel, mv: Move, i: int) -> str:
    """
    One-line description of a move.

    Args:
        model (MoveModel): model.
        mv (Move): move.
        i (int): 1-based index.

    Returns:
        str: text.
    """
    tgt = model.holds[mv.to_hold].short if mv.to_hold else "off"
    return f"{i}. {'+'.join(mv.limbs)} to {tgt} ({mv.move_type}, cost {mv.cost:.1f})"


def _legend(fig) -> None:
    """
    Small legend for contact colors and hold markers.

    Args:
        fig (matplotlib.figure.Figure): figure.

    Returns:
        None
    """
    fig.text(0.01, 0.01, "contact rings: green = light load, red = near the 80% limit | "
             "orange-edged hold / * = grip features defaulted | purple dashed = reach target | "
             "blue = left limbs, red = right limbs", fontsize=6.5, color="#444")


def render_states(model: MoveModel, beta: Beta, outdir: str | Path, labels: list[list[str]] | None = None) -> list[Path]:
    """
    Save one image per state of a beta.

    Args:
        model (MoveModel): model.
        beta (Beta): solution.
        outdir (str | Path): output directory.
        labels (list[list[str]] | None): technique labels per move.

    Returns:
        list[Path]: written files.
    """
    outdir = Path(outdir)
    outdir.mkdir(parents=True, exist_ok=True)
    poses = [beta.start_pose] + [m.pose_end for m in beta.moves]
    scene = Scene(model, poses)
    files = []
    titles = [f"start: {state_str(beta.start_state, model.holds)}"]
    for i, mv in enumerate(beta.moves, 1):
        t = _move_text(model, mv, i)
        if labels and labels[i - 1]:
            t += "  [" + ", ".join(labels[i - 1]) + "]"
        titles.append(t)
    for i, (pose, title) in enumerate(zip(poses, titles)):
        fig = plt.figure(figsize=(12, 8), dpi=model.cfg.viz.dpi)
        gs = fig.add_gridspec(1, 3, width_ratios=[1.6, 1.0, 0.8], wspace=0.15)
        ax = scene.axis(fig, gs[0, 0])
        scene.draw_wall(ax)
        scene.draw_body(ax, model, pose)
        scene.draw_2d(fig.add_subplot(gs[0, 1]), model, pose, "front")
        scene.draw_2d(fig.add_subplot(gs[0, 2]), model, pose, "side")
        if i == 0:
            load = f"max load: {pose.max_contact[0]} {pose.max_contact[1] * 100:.0f}%" if pose.max_contact[0] else ""
        else:
            ml = beta.moves[i - 1].max_load
            load = (f"max load during the move: {ml['limb']} {ml['ratio'] * 100:.0f}% ({ml['pose']} pose); "
                    f"after: {pose.max_contact[0]} {pose.max_contact[1] * 100:.0f}%") if ml.get("limb") else ""
        fig.suptitle(f"{model.sk.profile.name} on {model.route.name}\n{title}\n{load}", fontsize=9)
        _legend(fig)
        name = "start" if i == 0 else "_".join(beta.moves[i - 1].limbs) + "_" + (
            model.holds[beta.moves[i - 1].to_hold].short if beta.moves[i - 1].to_hold else "off")
        f = outdir / f"state_{i:02d}_{name}.png".replace("(", "").replace(")", "").replace(",", "_")
        fig.savefig(f, bbox_inches="tight")
        plt.close(fig)
        files.append(f)
    return files


def _frames(model: MoveModel, beta: Beta, n: int) -> list[dict]:
    """
    Interpolated animation frames: start -> (mid) -> end for every move.

    Args:
        model (MoveModel): model.
        beta (Beta): solution.
        n (int): frames per move.

    Returns:
        list[dict]: frames with q, pose (for contacts), title and optional arc.
    """
    frames = []
    prev = beta.start_pose
    frames.append(dict(q=prev.q, pose=prev, title="start", arc=None, com=None))
    for i, mv in enumerate(beta.moves, 1):
        title = _move_text(model, mv, i)
        keys = [prev] + ([mv.pose_mid] if mv.pose_mid is not None and mv.pose_mid.torque_ratios is not None else []) \
            + [mv.pose_end]
        arc = np.array(mv.dynamic["arc"]) if mv.dynamic and "arc" in mv.dynamic else None
        seg_n = max(2, n // (len(keys) - 1))
        for k in range(len(keys) - 1):
            a, b = keys[k], keys[k + 1]
            for j in range(1, seg_n + 1):
                t = j / seg_n
                q = (1 - t) * a.q + t * b.q
                tt = (k + t) / (len(keys) - 1)
                com = arc[min(int(tt * (len(arc) - 1)), len(arc) - 1)] if arc is not None else None
                frames.append(dict(q=q, pose=b if t > 0.5 else a, title=title, arc=arc, com=com))
        prev = mv.pose_end
    for _ in range(n // 2):
        frames.append(dict(frames[-1]))
    return frames


def _writer(model: MoveModel, path: Path):
    """
    Animation writer for the configured format.

    Args:
        model (MoveModel): model (viz config).
        path (Path): output file (its suffix picks the format).

    Returns:
        matplotlib.animation.AbstractMovieWriter: writer.
    """
    fps = model.cfg.viz.fps
    if path.suffix == ".mp4":
        try:
            import imageio_ffmpeg

            plt.rcParams["animation.ffmpeg_path"] = imageio_ffmpeg.get_ffmpeg_exe()
        except ImportError:
            pass
        return animation.FFMpegWriter(fps=fps)
    return animation.PillowWriter(fps=fps)


def animate(model: MoveModel, beta: Beta, path: str | Path) -> Path:
    """
    Save an animation of a beta (GIF or MP4 by file suffix).

    Args:
        model (MoveModel): model.
        beta (Beta): solution.
        path (str | Path): output file.

    Returns:
        Path: written file.
    """
    path = Path(path)
    frames = _frames(model, beta, model.cfg.viz.frames_per_move)
    scene = Scene(model, [beta.start_pose] + [m.pose_end for m in beta.moves])
    fig = plt.figure(figsize=(6, 7), dpi=model.cfg.viz.dpi)
    ax = scene.axis(fig)

    def draw(i: int) -> list:
        """
        Draw frame i.

        Args:
            i (int): frame index.

        Returns:
            list: artists (unused with blit=False).
        """
        ax.cla()
        scene_ax_reset(scene, ax)
        fr = frames[i]
        scene.draw_wall(ax, labels=True)
        scene.draw_body(ax, model, fr["pose"], q=fr["q"])
        if fr["arc"] is not None:
            arc = _to_plot(model, fr["arc"])
            ax.plot(arc[:, 0], arc[:, 1], arc[:, 2], ls="--", color="#7a3fbf", lw=1.5)
            if fr["com"] is not None:
                c = _to_plot(model, fr["com"])
                ax.scatter(*c, s=40, color="#7a3fbf", depthshade=False)
        ax.set_title(f"{model.sk.profile.name}: {fr['title']}", fontsize=8)
        return []

    anim = animation.FuncAnimation(fig, draw, frames=len(frames), blit=False)
    path.parent.mkdir(parents=True, exist_ok=True)
    anim.save(path, writer=_writer(model, path))
    plt.close(fig)
    return path


def scene_ax_reset(scene: Scene, ax) -> None:
    """
    Restore limits and camera after clearing an axis.

    Args:
        scene (Scene): scene with limits.
        ax (Axes3D): axis.

    Returns:
        None
    """
    ax.set_xlim(scene.lo[0], scene.hi[0])
    ax.set_ylim(scene.lo[1], scene.hi[1])
    ax.set_zlim(scene.lo[2], scene.hi[2])
    ax.set_box_aspect(scene.hi - scene.lo)
    ax.view_init(elev=scene.vp.elev, azim=-90 + scene.vp.azim_offset)
    ax.tick_params(labelsize=6)


def _overview(ax, scene: Scene, model: MoveModel, beta: Beta) -> None:
    """
    Draw a whole beta on one axis: hand/foot paths and ghosted key poses.

    Args:
        ax (Axes3D): axis.
        scene (Scene): scene.
        model (MoveModel): model.
        beta (Beta): solution.

    Returns:
        None
    """
    scene.draw_wall(ax)
    states = [beta.start_state] + [m.state_to for m in beta.moves]
    for limb, color, ls in (("LH", LEFT, "-"), ("RH", RIGHT, "-"), ("LF", LEFT, ":"), ("RF", RIGHT, ":")):
        pts = []
        for s in states:
            h = s.hold(limb)
            if h is not None:
                pts.append(_to_plot(model, model.pos(h)))
        if len(pts) > 1:
            pts = np.array(pts)
            ax.plot(pts[:, 0], pts[:, 1], pts[:, 2], color=color, ls=ls, lw=1.2, alpha=0.8)
    poses = [beta.start_pose] + [m.pose_end for m in beta.moves]
    pick = sorted({0, len(poses) // 2, len(poses) - 1})
    for i in pick:
        scene.draw_body(ax, model, poses[i], alpha=0.35 if i != len(poses) - 1 else 1.0, contacts=(i == len(poses) - 1),
                        lw=1.8)


def compare(models: list[MoveModel], betas: list[Beta | None], path: str | Path,
            titles: list[str] | None = None) -> Path:
    """
    Side-by-side overview of two (or more) climbers' betas on the same route.

    Args:
        models (list[MoveModel]): one model per climber.
        betas (list[Beta | None]): their best betas (None if not found).
        path (str | Path): output PNG.
        titles (list[str] | None): panel names (default: climber name and height); used to
            compare planners on one climber.

    Returns:
        Path: written file.
    """
    path = Path(path)
    n = len(models)
    fig = plt.figure(figsize=(6.5 * n, 8.5), dpi=models[0].cfg.viz.dpi)
    allposes = [b.start_pose for b in betas if b] + [m.pose_end for b in betas if b for m in b.moves]
    for k, (model, beta) in enumerate(zip(models, betas)):
        scene = Scene(model, allposes)
        ax = scene.axis(fig, 100 + 10 * n + k + 1)
        name = titles[k] if titles else f"{model.sk.profile.name} ({model.sk.seg.height * 100:.0f} cm)"
        if beta is None:
            scene.draw_wall(ax)
            ax.set_title(f"{name}: no beta found", fontsize=9)
            continue
        _overview(ax, scene, model, beta)
        lines = [_move_text(model, mv, i) for i, mv in enumerate(beta.moves, 1)]
        ax.set_title(f"{name}: {len(beta.moves)} moves, cost {beta.cost:.1f}", fontsize=9)
        fig.text(0.02 + k / n, 0.02, "\n".join(lines[:22]) + ("\n..." if len(lines) > 22 else ""), fontsize=6.5,
                 family="monospace", va="bottom")
    fig.subplots_adjust(bottom=0.30)
    path.parent.mkdir(parents=True, exist_ok=True)
    fig.savefig(path, bbox_inches="tight")
    plt.close(fig)
    return path


def compare_animation(models: list[MoveModel], betas: list[Beta], path: str | Path) -> Path:
    """
    Side-by-side animation, one move per step for each climber.

    Args:
        models (list[MoveModel]): one model per climber.
        betas (list[Beta]): their best betas.
        path (str | Path): output file (.gif or .mp4).

    Returns:
        Path: written file.
    """
    path = Path(path)
    nf = models[0].cfg.viz.frames_per_move
    frame_sets = [_frames(m, b, nf) for m, b in zip(models, betas)]
    total = max(len(f) for f in frame_sets)
    allposes = [b.start_pose for b in betas] + [mv.pose_end for b in betas for mv in b.moves]
    scenes = [Scene(m, allposes) for m in models]
    n = len(models)
    fig = plt.figure(figsize=(5.5 * n, 7), dpi=models[0].cfg.viz.dpi)
    axes = [sc.axis(fig, 100 + 10 * n + k + 1) for k, sc in enumerate(scenes)]

    def draw(i: int) -> list:
        """
        Draw frame i for every climber.

        Args:
            i (int): frame index.

        Returns:
            list: artists (unused).
        """
        for ax, sc, m, fs in zip(axes, scenes, models, frame_sets):
            ax.cla()
            scene_ax_reset(sc, ax)
            fr = fs[min(i, len(fs) - 1)]
            sc.draw_wall(ax, labels=False)
            sc.draw_body(ax, m, fr["pose"], q=fr["q"])
            if fr["arc"] is not None:
                arc = _to_plot(m, fr["arc"])
                ax.plot(arc[:, 0], arc[:, 1], arc[:, 2], ls="--", color="#7a3fbf", lw=1.5)
            ax.set_title(f"{m.sk.profile.name}: {fr['title']}", fontsize=8)
        return []

    anim = animation.FuncAnimation(fig, draw, frames=total, blit=False)
    path.parent.mkdir(parents=True, exist_ok=True)
    anim.save(path, writer=_writer(models[0], path))
    plt.close(fig)
    return path
