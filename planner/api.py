"""HTTP jobs for the metric 3D route planner."""

from concurrent.futures import ThreadPoolExecutor
from contextlib import asynccontextmanager
import json
import logging
import os
from pathlib import Path
from secrets import compare_digest
import shutil
import subprocess
import sys
from threading import BoundedSemaphore
from typing import Annotated, Literal
from uuid import UUID, uuid4

from fastapi import Depends, FastAPI, HTTPException, Response
from fastapi.security import HTTPAuthorizationCredentials, HTTPBearer
from pydantic import BaseModel, Field

from planner.body import BodyProfile, load_body
from planner.schema import RouteFormatError, validate_route_dict

logger = logging.getLogger(__name__)
bearer = HTTPBearer(auto_error=False, scheme_name="PlannerBearer")
State = Literal["queued", "running", "succeeded", "no_route", "failed"]
Style = Literal["static", "dynamic"]
PlannerName = Literal["astar", "cem", "icem", "mppi", "ps", "sgd", "adam", "pgd", "auglag"]
# Search states per job when the request gives none. Real routes need a few hundred:
# on 2026-12-07 wallC blue found its beta after 187 states (yellow 54, green 22).
DEFAULT_BUDGET = 500  # wallC yellow needs about 360 states (2026-12-08)


class PlanRequest(BaseModel):
    """Body of POST /plans: the scene to plan, and optionally the climber, budget, style, planner and seed."""

    scene: dict = Field(description="The metric Y-up scene from the wall API's planner-input response.")
    body: BodyProfile | None = Field(default=None, description="Climber measurements. Defaults to the demo profile.")
    budget: int = Field(default=DEFAULT_BUDGET, ge=1, le=500, description="Maximum search states.")
    style: Style = Field(default="static", description=(
        "Climbing style. static: dynos only where static climbing is impossible or much costlier. "
        "dynamic: dynos whenever they reach a hold, for a demo."))
    planner: PlannerName = Field(default="astar", description=(
        "Planner. astar (default): A* search, the baseline. cem, icem, mppi, ps: sampling planners from "
        "stable-worldmodel, run as model-predictive control on the same physics. sgd, adam, pgd, auglag: "
        "EXPERIMENTAL gradient planners on a simplified surrogate of the physics (every executed move is "
        "still checked with the real physics). beta.json's \"planner\" block reports which planner ran, "
        "whether it succeeded, its runtime and effort. budget applies to astar only."))
    seed: int | None = Field(default=None, ge=0, description="Random seed of the non-A* planners (default 0).")


class PlanStatus(BaseModel):
    """A plan job's status, with beta.json once the job has finished."""

    id: UUID
    status: State
    status_url: str
    beta: dict | None = Field(default=None, description="The planner's beta.json, including diagnostics for no_route.")
    error: str | None = None


def write_status(job: Path, status: State, **fields) -> dict:
    """
    Write a job's status.json atomically.

    Args:
        job (Path): job folder.
        status (State): new status.
        **fields: extra fields to store, such as error.

    Returns:
        dict: the status that was written.
    """
    value = {"id": job.name, "status": status, "status_url": f"/plans/{job.name}", **fields}
    temporary = job / "status.tmp"
    temporary.write_text(json.dumps(value), encoding="utf-8")
    temporary.replace(job / "status.json")
    return value


def solvers_available() -> bool:
    """
    Whether the optional stable-worldmodel planners can run here (requirements-solvers.txt installed).

    Returns:
        bool: True if stable_worldmodel and torch can be found.
    """
    from importlib.util import find_spec

    return find_spec("stable_worldmodel") is not None and find_spec("torch") is not None


def run_worker(job: Path, budget: int, timeout: int, style: Style = "static") -> None:
    """
    Run planner.api_worker for one job in a child process.

    Args:
        job (Path): job folder.
        budget (int): maximum search states.
        timeout (int): seconds before the child is killed.
        style (Style): climbing style.

    Returns:
        None
    """
    command = [sys.executable, "-m", "planner.api_worker", str(job), str(budget), style]
    env = {**os.environ, "MPLBACKEND": "Agg"}
    with (job / "worker.log").open("w", encoding="utf-8") as log:
        # Its own process group (POSIX) so a timeout can stop the search's worker processes too.
        proc = subprocess.Popen(command, env=env, stdout=log, stderr=subprocess.STDOUT,
                                start_new_session=os.name != "nt")
        try:
            code = proc.wait(timeout=timeout)
        except subprocess.TimeoutExpired:
            kill_tree(proc)
            raise
    if code != 0:
        raise subprocess.CalledProcessError(code, command)


def kill_tree(proc: subprocess.Popen) -> None:
    """
    Stop a child process and every process it started.

    The search runs a pool of worker processes; killing only the child would
    leave them running after a timeout.

    Args:
        proc (subprocess.Popen): the child process.

    Returns:
        None
    """
    if os.name == "nt":
        subprocess.run(["taskkill", "/F", "/T", "/PID", str(proc.pid)], stdout=subprocess.DEVNULL,
                       stderr=subprocess.DEVNULL, check=False)
    else:
        import signal

        try:
            os.killpg(proc.pid, signal.SIGKILL)
        except ProcessLookupError:
            pass
    try:
        proc.kill()
    except OSError:
        pass
    proc.wait()


def run_plan(job: Path, budget: int, timeout: int, slots: BoundedSemaphore, style: Style = "static") -> None:
    """
    Run one queued job and record its final status.

    Args:
        job (Path): job folder.
        budget (int): maximum search states.
        timeout (int): seconds before the job fails.
        slots (BoundedSemaphore): queue slots; one is released when the job ends.
        style (Style): climbing style.

    Returns:
        None
    """
    try:
        write_status(job, "running")
        run_worker(job, budget, timeout, style)
        beta = json.loads((job / "beta.json").read_text(encoding="utf-8"))
        # Confirm the result can be sent as standard JSON before marking the job complete.
        json.dumps(beta, allow_nan=False)
        write_status(job, "succeeded" if beta["betas"] else "no_route")
    except subprocess.TimeoutExpired:
        write_status(job, "failed", error="The planner exceeded the time limit.")
    except Exception:
        logger.exception("Planner job %s failed. See its worker.log.", job.name)
        write_status(job, "failed", error="The planner could not complete this job.")
    finally:
        slots.release()


def create_app() -> FastAPI:
    """
    Build the planner HTTP API from environment variables.

    PLANNER_API_TOKEN (required), PLANNER_API_ROOT (job storage, default results/api),
    PLANNER_TIMEOUT_S (default 600) and PLANNER_WORKERS (search processes per job,
    default CPU count - 1, at most 14; read by planner.api_worker).

    Returns:
        FastAPI: the application.
    """
    token = os.environ.get("PLANNER_API_TOKEN")
    if not token:
        raise RuntimeError("Set PLANNER_API_TOKEN before starting the planner API.")
    root = Path(os.environ.get("PLANNER_API_ROOT", "results/api")).resolve()
    timeout = int(os.environ.get("PLANNER_TIMEOUT_S", "600"))
    if timeout < 1:
        raise ValueError("PLANNER_TIMEOUT_S must be positive.")
    default_body = load_body(Path(__file__).resolve().parents[1] / "bodies/me.json")
    slots = BoundedSemaphore(4)

    def authorize(credentials: Annotated[HTTPAuthorizationCredentials | None, Depends(bearer)]) -> None:
        """
        Reject requests without the bearer token.

        Args:
            credentials (HTTPAuthorizationCredentials | None): the Authorization header.

        Returns:
            None
        """
        if credentials is None or not compare_digest(credentials.credentials.encode(), token.encode()):
            raise HTTPException(401, "A valid planner bearer token is required.",
                                headers={"WWW-Authenticate": "Bearer"})

    @asynccontextmanager
    async def lifespan(app):
        """
        Mark jobs interrupted by a restart as failed, then run one job at a time.

        Args:
            app (FastAPI): the application.

        Yields:
            None
        """
        root.mkdir(parents=True, exist_ok=True)
        for path in root.glob("*/status.json"):
            saved = json.loads(path.read_text(encoding="utf-8"))
            if saved["status"] in {"queued", "running"}:
                write_status(path.parent, "failed", error="The planner API restarted during the job.")
        with ThreadPoolExecutor(max_workers=1) as executor:
            app.state.executor = executor
            yield

    app = FastAPI(title="DeMoSearch Route Planner API", version="1.0.0", lifespan=lifespan)
    protected = [Depends(authorize)]

    @app.post("/plans", response_model=PlanStatus, response_model_exclude_none=True, status_code=202,
              dependencies=protected, operation_id="submitPlan", summary="Queue a 3D route plan",
              responses={401: {"description": "Invalid bearer token"}, 429: {"description": "Planner queue is full"}})
    def submit(payload: PlanRequest, response: Response) -> dict:
        """
        Validate the scene and queue a plan job.

        Args:
            payload (PlanRequest): scene, optional body, budget, style, planner and seed.
            response (Response): used to set the Location header.

        Returns:
            dict: the queued job's status.
        """
        if payload.scene.get("analysis_mode") == "2d":
            raise HTTPException(422, "The planner requires a metric 3D scene with Y up.")
        try:
            validate_route_dict(payload.scene, "scene")
        except RouteFormatError as error:
            raise HTTPException(422, str(error)) from error
        if payload.planner != "astar" and not solvers_available():
            raise HTTPException(422, f"Planner {payload.planner!r} needs the optional solver packages "
                                     "(pip install -r requirements-solvers.txt); only 'astar' is available here.")
        if not slots.acquire(blocking=False):
            raise HTTPException(429, "The planner queue is full.", headers={"Retry-After": "5"})

        job = root / str(uuid4())
        try:
            job.mkdir()
            (job / "scene.json").write_text(json.dumps(payload.scene, allow_nan=False), encoding="utf-8")
            body = payload.body or default_body
            (job / "body.json").write_text(body.model_dump_json(), encoding="utf-8")
            options = {"planner": payload.planner, "seed": payload.seed}
            (job / "options.json").write_text(json.dumps(options), encoding="utf-8")
            state = write_status(job, "queued")
            app.state.executor.submit(run_plan, job, payload.budget, timeout, slots, payload.style)
        except Exception:
            slots.release()
            if job.is_dir():
                shutil.rmtree(job)
            raise
        response.headers["Location"] = state["status_url"]
        return state

    @app.get("/plans/{plan_id}", response_model=PlanStatus, response_model_exclude_none=True,
             dependencies=protected, operation_id="getPlan", summary="Get plan status or beta.json",
             responses={401: {"description": "Invalid bearer token"}, 404: {"description": "Unknown plan"}})
    def status(plan_id: UUID, response: Response) -> dict:
        """
        Return a job's status, with beta.json when it succeeded or found no route.

        Args:
            plan_id (UUID): job id.
            response (Response): used to disable caching.

        Returns:
            dict: the job's status.
        """
        job = root / str(plan_id)
        try:
            state = json.loads((job / "status.json").read_text(encoding="utf-8"))
        except FileNotFoundError as error:
            raise HTTPException(404, "Unknown plan.") from error
        if state["status"] in {"succeeded", "no_route"}:
            state["beta"] = json.loads((job / "beta.json").read_text(encoding="utf-8"))
        response.headers["Cache-Control"] = "no-store"
        return state

    return app
