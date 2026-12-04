"""HTTP planning contract with a controlled background worker."""

import json
from pathlib import Path
import subprocess
from threading import Event
import time

from fastapi.testclient import TestClient

from planner import api
from tests.synthetic import ladder


def poll(client, url):
    deadline = time.monotonic() + 4
    while time.monotonic() < deadline:
        response = client.get(url)
        assert response.status_code == 200
        state = response.json()
        if state["status"] not in {"queued", "running"}:
            return state
        time.sleep(0.01)
    raise AssertionError(f"Plan did not finish: {url}")


def test_plans_validate_queue_and_return_beta(tmp_path, monkeypatch):
    monkeypatch.setenv("PLANNER_API_ROOT", str(tmp_path))
    monkeypatch.setenv("PLANNER_API_TOKEN", "test-token")
    started = Event()
    release = Event()
    beta = {"betas": [{"moves": [{"to_hold": "r04"}]}], "search": {"message": "ok"}}

    def worker(job: Path, budget: int, timeout: int):
        assert timeout == 300
        if budget == 100:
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

        first = client.post("/plans", json={"scene": scene})
        assert first.status_code == 202
        url = first.headers["Location"]
        assert url == first.json()["status_url"]
        try:
            assert started.wait(2)
            assert client.get(url).json()["status"] == "running"
            no_route = client.post("/plans", json={"scene": scene, "budget": 7}).json()["status_url"]
            timeout = client.post("/plans", json={"scene": scene, "budget": 9}).json()["status_url"]
            queued = client.post("/plans", json={"scene": scene, "budget": 8}).json()["status_url"]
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
        assert client.get(url, headers={"Authorization": ""}).status_code == 401

    with TestClient(api.create_app(), headers={"Authorization": "Bearer test-token"}) as client:
        assert client.get(url).json() == completed
