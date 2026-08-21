"""REST API smoke tests (no hardware)."""

import json

from fastapi.testclient import TestClient

from server.app import AppState, create_app
from server.config import Config


def make_client(tmp_path):
    config = Config(path=None)
    config.data["jobs_dir"] = str(tmp_path / "jobs")
    state = AppState(config)
    app = create_app(state)
    return TestClient(app)


def test_state_endpoint(tmp_path):
    with make_client(tmp_path) as client:
        resp = client.get("/api/state")
        assert resp.status_code == 200
        st = resp.json()
        assert st["app_state"] == "DISCONNECTED"
        assert st["serial"]["connected"] is False
        assert st["imu"]["connected"] is False
        assert st["config"]["limit_deg"] == 90


def test_generate_load_start_guards(tmp_path):
    with make_client(tmp_path) as client:
        resp = client.post("/api/generate", json={
            "max_speed_dps": 120, "max_accel_dpss": 90,
            "max_disp_deg": 60, "duration_s": 10,
            "pattern": "sine", "freq_hz": 0.5, "seed": 1})
        assert resp.status_code == 200, resp.text
        data = resp.json()
        assert data["name"].endswith(".gcode")
        assert data["summary"]["segments"] > 5
        assert "profile" in data["sim"]

        # The file lands in the jobs dir.
        jobs_dir = tmp_path / "jobs"
        assert (jobs_dir / data["name"]).exists()

        # Listed.
        resp = client.get("/api/jobs")
        assert resp.status_code == 200
        names = [j["name"] for j in resp.json()["jobs"]]
        assert data["name"] in names

        # Loadable.
        resp = client.post("/api/job/load", json={"name": data["name"]})
        assert resp.status_code == 200, resp.text
        assert resp.json()["summary"]["ok"] is True

        # Start blocked: no serial, not zeroed.
        resp = client.post("/api/job/start")
        assert resp.status_code == 409
        assert "serial" in resp.json()["detail"].lower()


def test_generate_validation(tmp_path):
    with make_client(tmp_path) as client:
        resp = client.post("/api/generate", json={
            "max_speed_dps": 1000, "max_accel_dpss": 90,
            "max_disp_deg": 60, "duration_s": 10})
        assert resp.status_code == 422
        resp = client.post("/api/generate", json={
            "max_speed_dps": 120, "max_accel_dpss": 90,
            "max_disp_deg": 95, "duration_s": 10})  # > ±90° limit
        assert resp.status_code == 422


def test_upload_rejects_traversal_and_loads(tmp_path):
    with make_client(tmp_path) as client:
        content = ("; @steps_per_degree=8.8889\n; @limit_deg=90\n"
                   "G1 X10.0 F60 A45\n")
        resp = client.post("/api/job/upload", json={"name": "../evil.gcode",
                                                    "content": content})
        assert resp.status_code == 400
        resp = client.post("/api/job/upload", json={"name": "good.gcode",
                                                    "content": content})
        assert resp.status_code == 200, resp.text
        assert resp.json()["name"] == "good.gcode"


def test_load_rejects_limit_violations(tmp_path):
    with make_client(tmp_path) as client:
        content = ("; @steps_per_degree=8.8889\n; @limit_deg=90\n"
                   "G1 X95.0 F60 A45\n")
        resp = client.post("/api/job/upload", json={"name": "viol.gcode",
                                                    "content": content})
        assert resp.status_code == 422
        assert "limits" in resp.json()["detail"]


def test_zero_and_serial_connect_guards(tmp_path):
    with make_client(tmp_path) as client:
        resp = client.post("/api/zero")
        assert resp.status_code == 409  # no serial

        resp = client.post("/api/serial/connect", json={"port": "/dev/does-not-exist"})
        assert resp.status_code == 400

        resp = client.post("/api/serial/disconnect")
        assert resp.status_code == 200


def test_websocket_gets_state(tmp_path):
    with make_client(tmp_path) as client:
        with client.websocket_connect("/ws") as ws:
            msgs = []
            for _ in range(20):
                msg = ws.receive_json()
                msgs.append(msg)
                if msg["type"] == "state":
                    break
            assert any(m["type"] == "state" for m in msgs)
            st = [m for m in msgs if m["type"] == "state"][0]["payload"]
            assert st["app_state"] == "DISCONNECTED"
            ws.send_text("ping")  # server ignores inbound
