"""HTTP planning contract with a controlled background worker."""

import json
import os
from pathlib import Path
import subprocess
import sys
from threading import Event
import time

from fastapi.testclient import TestClient

from planner import api
from tests.synthetic import ladder


def poll(client, url: str) -> dict:
    """
    Poll a plan's status URL until the job leaves the queue.

    Args:
        client (TestClient): API client.
        url (str): status URL.

    Returns:
        dict: the final status.
    """
    deadline = time.monotonic() + 4
    while time.monotonic() < deadline:
        response = client.get(url)
        assert response.status_code == 200
        state = response.json()
        if state["status"] not in {"queued", "running"}:
            return state
        time.sleep(0.01)
    raise AssertionError(f"Plan did not finish: {url}")


def test_plans_validate_queue_and_return_beta(tmp_path, monkeypatch) -> None:
    """
    Jobs are validated, queued one at a time, pass their style on, and return beta.json or an error.

    Args:
        tmp_path (Path): job storage.
        monkeypatch (MonkeyPatch): replaces the worker.

    Returns:
        None
    """
    monkeypatch.setenv("PLANNER_API_ROOT", str(tmp_path))
    monkeypatch.setenv("PLANNER_API_TOKEN", "test-token")
    started = Event()
    release = Event()
    beta = {"betas": [{"moves": [{"to_hold": "r04"}]}], "search": {"message": "ok"}}

    styles = {}

    def worker(job: Path, budget: int, timeout: int, style: str) -> None:
        """
        Fake worker: the budget picks the outcome.

        Args:
            job (Path): job folder.
            budget (int): search budget from the request.
            timeout (int): timeout from the environment.
            style (str): climbing style from the request.

        Returns:
            None
        """
        assert timeout == 600
        styles[budget] = style
        if budget == api.DEFAULT_BUDGET:
            started.set()
            assert release.wait(5)
        if budget == 9:
            raise subprocess.TimeoutExpired(["planner"], timeout)
        payload = beta if budget != 7 else {"betas": [], "search": {"message": "budget exhausted"}}
        (job / "beta.json").write_text(json.dumps(payload), encoding="utf-8")

    monkeypatch.setattr(api, "run_worker", worker)
    scene = ladder(top_s=1.75)
    with TestClient(api.create_app(), headers={"Authorization": "Bearer test-token"}) as client:
        assert client.post("/plans", json={"scene": scene}, headers={"Authorization": ""}).status_code == 401
        assert client.post("/plans", json={"scene": {**scene, "analysis_mode": "2d"}}).status_code == 422
        assert client.post("/plans", json={"scene": {**scene, "units": "arbitrary"}}).status_code == 422
        assert client.post("/plans", json={"scene": scene, "style": "flashy"}).status_code == 422

        first = client.post("/plans", json={"scene": scene})
        assert first.status_code == 202
        url = first.headers["Location"]
        assert url == first.json()["status_url"]
        try:
            assert started.wait(2)
            assert client.get(url).json()["status"] == "running"
            no_route = client.post("/plans", json={"scene": scene, "budget": 7}).json()["status_url"]
            timeout = client.post("/plans", json={"scene": scene, "budget": 9}).json()["status_url"]
            queued = client.post("/plans", json={"scene": scene, "budget": 8, "style": "dynamic"}).json()["status_url"]
            assert client.get(queued).json()["status"] == "queued"
            assert client.post("/plans", json={"scene": scene}).status_code == 429
        finally:
            release.set()

        completed = poll(client, url)
        assert completed["status"] == "succeeded"
        assert completed["beta"] == beta
        assert poll(client, no_route)["status"] == "no_route"
        assert poll(client, timeout)["status"] == "failed"
        assert poll(client, queued)["status"] == "succeeded"
        assert styles[api.DEFAULT_BUDGET] == "static" and styles[8] == "dynamic"
        assert client.get(url, headers={"Authorization": ""}).status_code == 401

    with TestClient(api.create_app(), headers={"Authorization": "Bearer test-token"}) as client:
        assert client.get(url).json() == completed


def test_worker_processes_follow_the_environment(monkeypatch) -> None:
    """
    A job uses PLANNER_WORKERS processes when set, else the CLI default.

    Args:
        monkeypatch (MonkeyPatch): sets and clears the variable.

    Returns:
        None
    """
    from planner.api_worker import job_workers
    from planner.cli import default_workers

    monkeypatch.setenv("PLANNER_WORKERS", "3")
    assert job_workers() == 3
    monkeypatch.setenv("PLANNER_WORKERS", "0")
    assert job_workers() == 1
    monkeypatch.delenv("PLANNER_WORKERS")
    assert job_workers() == default_workers()


def _alive(pid: int) -> bool:
    """
    Whether a process is still running.

    Args:
        pid (int): process id.

    Returns:
        bool: True if it runs.
    """
    if os.name == "nt":
        out = subprocess.run(["tasklist", "/FI", f"PID eq {pid}", "/NH"], capture_output=True, text=True).stdout
        return str(pid) in out
    try:
        os.kill(pid, 0)
    except ProcessLookupError:
        return False
    return True


def test_timeout_stops_the_worker_processes_too(tmp_path) -> None:
    """
    kill_tree stops a child and the process it started (like the search's worker pool).

    Args:
        tmp_path (Path): folder for the grandchild's pid file.

    Returns:
        None
    """
    pid_file = tmp_path / "grandchild.pid"
    script = ("import subprocess, sys, time; "
              "p = subprocess.Popen([sys.executable, '-c', 'import time; time.sleep(60)']); "
              f"open(r'{pid_file}', 'w').write(str(p.pid)); time.sleep(60)")
    proc = subprocess.Popen([sys.executable, "-c", script], start_new_session=os.name != "nt")
    deadline = time.monotonic() + 20
    while not (pid_file.exists() and pid_file.read_text()) and time.monotonic() < deadline:
        time.sleep(0.1)
    grandchild = int(pid_file.read_text())
    assert _alive(grandchild)
    api.kill_tree(proc)
    deadline = time.monotonic() + 10
    while _alive(grandchild) and time.monotonic() < deadline:
        time.sleep(0.2)
    assert not _alive(grandchild)
    assert proc.returncode is not None
