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


class PlanRequest(BaseModel):
    scene: dict = Field(description="The metric Y-up scene from the wall API's planner-input response.")
    body: BodyProfile | None = Field(default=None, description="Climber measurements. Defaults to the demo profile.")
    budget: int = Field(default=100, ge=1, le=500, description="Maximum search states.")


class PlanStatus(BaseModel):
    id: UUID
    status: State
    status_url: str
    beta: dict | None = Field(default=None, description="The planner's beta.json, including diagnostics for no_route.")
    error: str | None = None


def write_status(job: Path, status: State, **fields):
    value = {"id": job.name, "status": status, "status_url": f"/plans/{job.name}", **fields}
    temporary = job / "status.tmp"
    temporary.write_text(json.dumps(value), encoding="utf-8")
    temporary.replace(job / "status.json")
    return value


def run_worker(job: Path, budget: int, timeout: int):
    command = [sys.executable, "-m", "planner.api_worker", str(job), str(budget)]
    env = {**os.environ, "MPLBACKEND": "Agg"}
    with (job / "worker.log").open("w", encoding="utf-8") as log:
        subprocess.run(command, env=env, stdout=log, stderr=subprocess.STDOUT, check=True, timeout=timeout)


def run_plan(job: Path, budget: int, timeout: int, slots: BoundedSemaphore):
    try:
        write_status(job, "running")
        run_worker(job, budget, timeout)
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


def create_app():
    token = os.environ.get("PLANNER_API_TOKEN")
    if not token:
        raise RuntimeError("Set PLANNER_API_TOKEN before starting the planner API.")
    root = Path(os.environ.get("PLANNER_API_ROOT", "results/api")).resolve()
    timeout = int(os.environ.get("PLANNER_TIMEOUT_S", "300"))
    if timeout < 1:
        raise ValueError("PLANNER_TIMEOUT_S must be positive.")
    default_body = load_body(Path(__file__).resolve().parents[1] / "bodies/me.json")
    slots = BoundedSemaphore(4)

    def authorize(credentials: Annotated[HTTPAuthorizationCredentials | None, Depends(bearer)]):
        if credentials is None or not compare_digest(credentials.credentials.encode(), token.encode()):
            raise HTTPException(401, "A valid planner bearer token is required.",
                                headers={"WWW-Authenticate": "Bearer"})

    @asynccontextmanager
    async def lifespan(app):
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
    def submit(payload: PlanRequest, response: Response):
        if payload.scene.get("analysis_mode") == "2d":
            raise HTTPException(422, "The planner requires a metric 3D scene with Y up.")
        try:
            validate_route_dict(payload.scene, "scene")
        except RouteFormatError as error:
            raise HTTPException(422, str(error)) from error
        if not slots.acquire(blocking=False):
            raise HTTPException(429, "The planner queue is full.", headers={"Retry-After": "5"})

        job = root / str(uuid4())
        try:
            job.mkdir()
            (job / "scene.json").write_text(json.dumps(payload.scene, allow_nan=False), encoding="utf-8")
            body = payload.body or default_body
            (job / "body.json").write_text(body.model_dump_json(), encoding="utf-8")
            state = write_status(job, "queued")
            app.state.executor.submit(run_plan, job, payload.budget, timeout, slots)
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
    def status(plan_id: UUID, response: Response):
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
