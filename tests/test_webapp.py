"""Tests for the dashboard server (a real server on a free port)."""

# io builds zip files in memory
import io
# json for request and response bodies
import json
# threading runs the server next to the test
import threading
# urllib is the HTTP client of the standard library
import urllib.error
import urllib.request
# zipfile builds and reads archives
import zipfile

# pytest gives us fixtures and "raises"
import pytest

# Shared test helpers
from helpers import GOOD_ARM
# The code under test
from urdf_linter.cli import main
from urdf_linter.webapp import server as web
from urdf_linter.webapp import uploads


@pytest.fixture()
def app():
    """Start a server on a free port and stop it after the test."""
    server, state = web.make_server(0)
    thread = threading.Thread(target=server.serve_forever, daemon=True)
    thread.start()
    yield f"http://127.0.0.1:{server.server_address[1]}", state
    server.shutdown()
    server.server_close()
    state.temp.cleanup()


def call(app, path, method="GET", body=None, token=True, headers=None):
    """Send one request.  Returns (status code, body bytes)."""
    base, state = app
    all_headers = dict(headers or {})
    if token:
        all_headers["X-Lint-Token"] = state.token
    request = urllib.request.Request(base + path, data=body, method=method, headers=all_headers)
    try:
        with urllib.request.urlopen(request) as response:
            return response.status, response.read()
    except urllib.error.HTTPError as error:
        return error.code, error.read()


def analyze(app, **request):
    """Call /api/analyze and return (status, answer dict)."""
    status, body = call(app, "/api/analyze", "POST", json.dumps(request).encode())
    return status, json.loads(body)


# ---------------------------------------------------------------------------
# Page and safety
# ---------------------------------------------------------------------------

def test_page_contains_the_token(app):
    status, body = call(app, "/", token=False)
    assert status == 200
    assert app[1].token in body.decode()
    assert "__TOKEN__" not in body.decode()


def test_static_files_are_served(app):
    assert call(app, "/static/app.js", token=False)[0] == 200
    assert call(app, "/static/vendor/three.module.min.js", token=False)[0] == 200


def test_static_cannot_leave_its_folder(app):
    # %2e%2e is ".." in disguise
    assert call(app, "/static/%2e%2e/server.py", token=False)[0] == 404
    assert call(app, "/static/../server.py", token=False)[0] == 404


def test_api_needs_the_token(app):
    assert call(app, "/api/info", token=False)[0] == 403
    assert call(app, "/api/analyze", "POST", b"{}", token=False)[0] == 403
    assert call(app, "/api/info")[0] == 200


def test_requests_for_another_host_name_are_refused(app):
    # A web site that points its own name at 127.0.0.1 sends its name as Host
    assert call(app, "/api/info", headers={"Host": "evil.example"})[0] == 403


# ---------------------------------------------------------------------------
# Analysis
# ---------------------------------------------------------------------------

def test_analyze_a_local_path(app):
    status, answer = analyze(app, path=GOOD_ARM, targets=[])
    assert status == 200
    assert answer["report"]["status"] == "PASS"
    assert answer["report"]["path"] == "good_arm.urdf"
    assert answer["has_scene"] is True
    assert answer["scope"] == {"in_scope": True, "moving_joints": 3}


def test_scene_and_meshes(app):
    _, answer = analyze(app, path=GOOD_ARM, targets=[])
    status, body = call(app, f"/api/result/{answer['id']}/scene")
    scene = json.loads(body)
    assert status == 200
    assert [link["name"] for link in scene["links"]][:2] == ["world", "base_link"]
    assert len(scene["joints"]) == 5
    assert len(scene["joints"][0]["origin"]) == 16
    assert len(scene["reach_points"]) == 2000
    # Mesh block: two counts, then points (12 bytes each) and triangles (12 bytes each)
    status, block = call(app, f"/api/result/{answer['id']}/mesh/0")
    points = int.from_bytes(block[0:4], "little")
    triangles = int.from_bytes(block[4:8], "little")
    assert status == 200 and len(block) == 8 + 12 * points + 12 * triangles
    assert call(app, f"/api/result/{answer['id']}/mesh/999")[0] == 404


def test_upload_then_analyze(app):
    _, body = call(app, "/api/session", "POST")
    session = json.loads(body)["session"]
    with open(GOOD_ARM, "rb") as handle:
        status, _ = call(app, f"/api/session/{session}/file?path=my_robot/urdf/arm.urdf", "PUT", handle.read())
    assert status == 200
    status, answer = analyze(app, session=session, targets=[])
    assert status == 200 and answer["report"]["robot"] == "good_arm"


def test_upload_of_a_zip_is_unpacked_and_candidates_are_offered(app):
    # A zip with two robot files: the server asks which one
    data = io.BytesIO()
    with zipfile.ZipFile(data, "w") as archive:
        archive.write(GOOD_ARM, "pkg/a.urdf")
        archive.write(GOOD_ARM, "pkg/b.urdf")
    session = json.loads(call(app, "/api/session", "POST")[1])["session"]
    assert call(app, f"/api/session/{session}/file?path=robots.zip", "PUT", data.getvalue())[0] == 200
    _, answer = analyze(app, session=session, targets=[])
    assert answer == {"candidates": ["pkg/a.urdf", "pkg/b.urdf"]}
    _, answer = analyze(app, session=session, targets=[], file="pkg/b.urdf")
    assert answer["report"]["path"] == "b.urdf"


def test_upload_cannot_escape_its_folder(app):
    session = json.loads(call(app, "/api/session", "POST")[1])["session"]
    status, body = call(app, f"/api/session/{session}/file?path=../../evil.urdf", "PUT", b"x")
    assert status == 400 and "not allowed" in json.loads(body)["error"]


def test_bad_requests_get_clear_messages(app):
    assert "nothing to analyze" in analyze(app, targets=[])[1]["error"]
    assert "path not found" in analyze(app, path="/does/not/exist.urdf")[1]["error"]
    assert "unknown simulator" in analyze(app, path=GOOD_ARM, targets=["isaac"])[1]["error"]
    assert call(app, "/api/result/nope/scene")[0] == 404


def test_report_downloads(app):
    _, answer = analyze(app, path=GOOD_ARM, targets=[])
    status, body = call(app, f"/api/result/{answer['id']}/export/json")
    assert status == 200 and json.loads(body)[0]["robot"] == "good_arm"
    status, body = call(app, f"/api/result/{answer['id']}/export/markdown")
    assert status == 200 and b"good_arm" in body


def test_mujoco_export_download(app):
    pytest.importorskip("mujoco")
    _, answer = analyze(app, path=GOOD_ARM, targets=["mujoco"])
    assert answer["simulators"]["mujoco"]["loaded"] is True
    assert answer["simulators"]["mujoco"]["mass"] == pytest.approx(4.5)
    status, body = call(app, f"/api/result/{answer['id']}/export/mujoco")
    assert status == 200
    names = zipfile.ZipFile(io.BytesIO(body)).namelist()
    assert "good_arm.xml" in names and "CONVERSION_NOTES.txt" in names


# ---------------------------------------------------------------------------
# Upload helpers
# ---------------------------------------------------------------------------

def test_safe_join(tmp_path):
    assert uploads.safe_join(str(tmp_path), "a/b.urdf") == str(tmp_path / "a" / "b.urdf")
    assert uploads.safe_join(str(tmp_path), "a\\b.urdf") == str(tmp_path / "a" / "b.urdf")
    for bad in ("../x", "a/../../x", "/", ""):
        with pytest.raises(uploads.UploadError):
            uploads.safe_join(str(tmp_path), bad)


def test_zip_with_a_path_that_escapes_is_refused(tmp_path):
    archive_path = tmp_path / "bad.zip"
    with zipfile.ZipFile(archive_path, "w") as archive:
        archive.writestr("../outside.txt", "x")
    target = tmp_path / "in"
    target.mkdir()
    with pytest.raises(uploads.UploadError):
        uploads.extract_zip(str(archive_path), str(target))
    assert not (tmp_path / "outside.txt").exists()


def test_upload_size_limit(tmp_path, monkeypatch):
    monkeypatch.setattr(uploads, "MAX_SESSION_BYTES", 10)
    with pytest.raises(uploads.UploadError, match="too large"):
        uploads.save_stream(str(tmp_path), "big.bin", io.BytesIO(b"x" * 11), 11)


# ---------------------------------------------------------------------------
# Command line
# ---------------------------------------------------------------------------

def test_no_arguments_starts_the_dashboard(monkeypatch):
    # Replace the real server by a recorder
    calls = []
    monkeypatch.setattr(web, "serve", lambda port, open_browser: calls.append((port, open_browser)) or 0)
    assert main([]) == 0
    assert main(["--no-browser", "--port", "9000"]) == 0
    assert calls == [(8765, True), (9000, False)]


def test_export_dir_option(tmp_path, capsys):
    pytest.importorskip("mujoco")
    assert main([GOOD_ARM, "--target", "mujoco", "--export-dir", str(tmp_path)]) == 0
    written = [path.name for path in tmp_path.iterdir()]
    assert len(written) == 1 and written[0].endswith("_mujoco.zip")
