"""The local web server behind the dashboard.

It only uses the Python standard library.  It listens on 127.0.0.1, which
means: this computer only, nobody else on the network can reach it.

What the browser can ask for:

    GET  /                               the dashboard page
    GET  /static/<file>                  style sheet, script, three.js
    GET  /api/info                       which simulators and examples exist
    POST /api/session                    start an upload, returns its id
    PUT  /api/session/<id>/file?path=..  store one dropped file
    POST /api/analyze                    run the checks
    GET  /api/result/<id>/scene          links and joints for the 3D viewer
    GET  /api/result/<id>/mesh/<number>  triangles of one link shape
    GET  /api/result/<id>/export/<kind>  mujoco | gazebo | json | markdown

Safety: every /api request must carry a secret token that is only written
into the dashboard page.  Other web sites that are open in the same browser
therefore cannot use this server to read files from the computer.
"""

# json reads and writes the request and response bodies
import json
# os is used for file paths
import os
# secrets makes the random token and ids
import secrets
# sys prints messages to the terminal
import sys
# tempfile gives us the folder for uploads
import tempfile
# threading protects the shared dicts
import threading
# webbrowser opens the dashboard
import webbrowser
# The HTTP server classes of the standard library
from http.server import BaseHTTPRequestHandler, ThreadingHTTPServer
# Splits "/path?name=value" addresses
from urllib.parse import parse_qs, urlsplit

# Version shown on the page
from urdf_linter import __version__
# Finds robot files in a folder
from urdf_linter.core.loader import find_robot_files
# Report formats
from urdf_linter.reports.markdown import format_json, format_markdown, report_to_dict
# Runs the checks
from urdf_linter.runner import KNOWN_TARGETS, lint_file
# Exports of the simulators
from urdf_linter.targets.export import ExportError, export_target
# Data for the 3D viewer
from urdf_linter.webapp.scene import build_scene
# Safe file storage
from urdf_linter.webapp.uploads import UploadError, extract_zip, save_stream

# Folder with the page files
STATIC_DIR = os.path.join(os.path.dirname(os.path.abspath(__file__)), "static")
# Folder with the example robots (exists when the repository is used directly)
EXAMPLES_DIR = os.path.join(os.path.dirname(os.path.dirname(os.path.dirname(STATIC_DIR))), "examples")
# Content types of the files we serve
CONTENT_TYPES = {
    ".html": "text/html; charset=utf-8",
    ".css": "text/css; charset=utf-8",
    ".js": "text/javascript; charset=utf-8",
    ".txt": "text/plain; charset=utf-8",
    ".svg": "image/svg+xml",
}
# The largest JSON request body we accept (bytes)
MAX_JSON_BYTES = 64 * 1024
# How many finished results are kept in memory
MAX_RESULTS = 8


class ApiError(Exception):
    """An error that is sent to the browser as a message."""

    def __init__(self, message, status=400):
        super().__init__(message)
        # HTTP status code, 400 = "the request was wrong"
        self.status = status


class AppState:
    """Everything the server remembers while it runs."""

    def __init__(self):
        # The secret the page must send with every request
        self.token = secrets.token_urlsafe(24)
        # Temporary folder for uploads, deleted when the server stops
        self.temp = tempfile.TemporaryDirectory(prefix="urdf_lint_")
        # upload id -> folder
        self.sessions = {}
        # result id -> dict with report, scene and meshes (newest last)
        self.results = {}
        # Several requests can arrive at the same time
        self.lock = threading.Lock()

    def new_session(self):
        """Create a folder for one upload and return its id."""
        session_id = secrets.token_hex(8)
        folder = os.path.join(self.temp.name, session_id)
        os.makedirs(folder)
        with self.lock:
            self.sessions[session_id] = folder
        return session_id

    def session_folder(self, session_id):
        """Return the folder of an upload id."""
        with self.lock:
            folder = self.sessions.get(session_id)
        if folder is None:
            raise ApiError("unknown upload session", 404)
        return folder

    def store_result(self, result):
        """Keep a finished result and return its id."""
        result_id = secrets.token_hex(8)
        with self.lock:
            self.results[result_id] = result
            # Forget the oldest results, robots with meshes use a lot of memory
            while len(self.results) > MAX_RESULTS:
                self.results.pop(next(iter(self.results)))
        return result_id

    def get_result(self, result_id):
        """Return a stored result."""
        with self.lock:
            result = self.results.get(result_id)
        if result is None:
            raise ApiError("this result is no longer available, please analyze again", 404)
        return result


# ---------------------------------------------------------------------------
# The work behind the requests
# ---------------------------------------------------------------------------

def examples():
    """Return the example robots as a list of {name, path}."""
    if not os.path.isdir(EXAMPLES_DIR):
        return []
    return [
        {"name": os.path.basename(path), "path": path}
        for path in find_robot_files([EXAMPLES_DIR])
    ]


def target_availability():
    """Say for every simulator whether its live test can run here."""
    # MuJoCo is a Python package
    from urdf_linter.targets import gazebo_target, mujoco_target

    gazebo_problem = gazebo_target.gazebo_tools_problem()
    return {
        "mujoco": {
            "available": mujoco_target.mujoco is not None,
            "note": "" if mujoco_target.mujoco is not None else "not installed (pip install mujoco): rules only",
        },
        "gazebo": {
            "available": not gazebo_problem,
            "note": "" if not gazebo_problem else gazebo_problem + ": rules only",
        },
    }


def simulator_summary(report):
    """Collect the numbers for the 'what each simulator does' table."""
    model = report.extras.get("model")
    summary = {"urdf": None, "mujoco": None, "gazebo": None}
    if model is None:
        return summary
    # Facts about the file itself
    summary["urdf"] = {
        "links": len(model.link_names()),
        "moving_joints": len(model.movable_joints()),
        "mass": report.extras.get("total_mass"),
        "root": (model.root_links() or [""])[0],
    }
    mujoco = report.extras.get("mujoco")
    if mujoco is not None:
        # Copy, so the stored report is not changed
        summary["mujoco"] = dict(mujoco)
        # Total of the masses MuJoCo really uses (None when it did not load)
        masses = [row["mujoco"] for row in mujoco.get("mass_table", []) if row["mujoco"] is not None]
        summary["mujoco"]["mass"] = sum(masses) if mujoco.get("loaded") else None
    gazebo = report.extras.get("gazebo")
    if gazebo is not None:
        # Everything except the long SDF text
        summary["gazebo"] = {key: value for key, value in gazebo.items() if key != "sdf"}
    return summary


def analyze(state, request):
    """Run the checks for one request and return the answer dict."""
    # --- which simulators ---------------------------------------------------
    targets = request.get("targets", [])
    if not isinstance(targets, list) or any(target not in KNOWN_TARGETS for target in targets):
        raise ApiError("unknown simulator in 'targets'")
    # Keep the fixed order mujoco, gazebo
    targets = [target for target in KNOWN_TARGETS if target in targets]
    # --- where the robot is ---------------------------------------------------
    if request.get("session"):
        # Uploaded files: look into the upload folder
        root = state.session_folder(str(request["session"]))
    elif request.get("path"):
        # A path typed by the user on this computer
        root = os.path.abspath(os.path.expanduser(str(request["path"])))
        if not os.path.exists(root):
            raise ApiError(f"path not found: {root}")
    else:
        raise ApiError("nothing to analyze: drop a file or type a path")
    # --- which file -------------------------------------------------------------
    if os.path.isfile(root):
        robot_file = root
    else:
        candidates = find_robot_files([root])
        if not candidates:
            raise ApiError("no .urdf or .xacro file found in what you dropped")
        # Names relative to the folder are nicer to read
        relative = [os.path.relpath(path, root) for path in candidates]
        chosen = request.get("file")
        if chosen in relative:
            robot_file = candidates[relative.index(chosen)]
        elif len(candidates) == 1:
            robot_file = candidates[0]
        else:
            # Several robots: the page asks the user which one
            return {"candidates": relative}
    # --- run the checks -----------------------------------------------------------
    report = lint_file(robot_file, targets)
    model = report.extras.get("model")
    # The viewer data only exists when the file could be loaded
    scene, meshes = build_scene(model, report) if model is not None else (None, [])
    result_id = state.store_result({"report": report, "scene": scene, "meshes": meshes, "targets": targets})
    # Show a short name instead of a long temporary path
    as_dict = report_to_dict(report)
    as_dict["path"] = os.path.basename(robot_file)
    return {
        "id": result_id,
        "targets": targets,
        "report": as_dict,
        "simulators": simulator_summary(report),
        "scope": report.extras.get("scope"),
        "has_scene": scene is not None,
    }


def export_bytes(state, result_id, kind):
    """Return (file name, content type, bytes) of one download."""
    result = state.get_result(result_id)
    report = result["report"]
    # A file name made of safe characters only
    name = "".join(c if c.isalnum() or c in "-_" else "_" for c in (report.robot_name or "robot"))
    if kind == "json":
        return f"{name}_report.json", "application/json", format_json([report]).encode("utf-8")
    if kind == "markdown":
        return f"{name}_report.md", "text/markdown; charset=utf-8", format_markdown(report).encode("utf-8")
    if kind in KNOWN_TARGETS:
        # The zip is written into the temp folder and read back
        zip_path = os.path.join(state.temp.name, f"export_{secrets.token_hex(8)}.zip")
        try:
            export_target(report, kind, zip_path)
            with open(zip_path, "rb") as handle:
                return f"{name}_{kind}.zip", "application/zip", handle.read()
        except ExportError as error:
            raise ApiError(str(error), 409) from error
        finally:
            if os.path.exists(zip_path):
                os.remove(zip_path)
    raise ApiError("unknown export", 404)


# ---------------------------------------------------------------------------
# The HTTP handler
# ---------------------------------------------------------------------------

def make_handler(state):
    """Create the request handler class for one server."""

    class Handler(BaseHTTPRequestHandler):
        # Shown in the "Server" header
        server_version = "urdf-lint/" + __version__

        # --- small helpers ---------------------------------------------------

        def log_message(self, format, *args):
            """Keep the terminal quiet (the default prints every request)."""

        def send_bytes(self, body, content_type, status=200, download_name=None):
            """Send a complete answer."""
            self.send_response(status)
            self.send_header("Content-Type", content_type)
            self.send_header("Content-Length", str(len(body)))
            # The page must always show fresh results
            self.send_header("Cache-Control", "no-store")
            # Never let a browser guess a different file type
            self.send_header("X-Content-Type-Options", "nosniff")
            if download_name:
                self.send_header("Content-Disposition", f'attachment; filename="{download_name}"')
            self.end_headers()
            self.wfile.write(body)

        def send_json(self, data, status=200):
            """Send a dict as JSON."""
            self.send_bytes(json.dumps(data).encode("utf-8"), "application/json", status)

        def check_host(self):
            """Refuse requests that were not addressed to this computer."""
            host = (self.headers.get("Host") or "").split(":")[0]
            if host not in ("127.0.0.1", "localhost"):
                raise ApiError("this server only answers on 127.0.0.1", 403)

        def check_token(self, query):
            """Refuse API requests without the secret of the page."""
            given = self.headers.get("X-Lint-Token") or (query.get("token") or [""])[0]
            # compare_digest compares without leaking how many letters matched
            if not secrets.compare_digest(given, state.token):
                raise ApiError("missing or wrong token, reload the page", 403)

        def read_json(self):
            """Read the JSON body of a request."""
            length = int(self.headers.get("Content-Length") or 0)
            if length > MAX_JSON_BYTES:
                raise ApiError("request too large", 413)
            try:
                data = json.loads(self.rfile.read(length) or b"{}")
            except ValueError as error:
                raise ApiError("the request is not valid JSON") from error
            if not isinstance(data, dict):
                raise ApiError("the request must be a JSON object")
            return data

        def handle_safely(self, action):
            """Run a handler and turn errors into answers."""
            try:
                self.check_host()
                action()
            except ApiError as error:
                self.send_json({"error": str(error)}, error.status)
            except UploadError as error:
                self.send_json({"error": str(error)}, 400)
            except BrokenPipeError:
                # The browser closed the connection, nothing to answer
                pass
            except Exception as error:  # the server must survive any bug in a check
                print(f"urdf-lint: internal error: {error!r}", file=sys.stderr)
                self.send_json({"error": f"internal error: {error}"}, 500)

        # --- GET ---------------------------------------------------------------

        def do_GET(self):
            self.handle_safely(self.get)

        def get(self):
            address = urlsplit(self.path)
            query = parse_qs(address.query)
            parts = [part for part in address.path.split("/") if part]
            # The page itself, with the token written into it
            if not parts:
                with open(os.path.join(STATIC_DIR, "index.html"), encoding="utf-8") as handle:
                    page = handle.read().replace("__TOKEN__", state.token).replace("__VERSION__", __version__)
                return self.send_bytes(page.encode("utf-8"), CONTENT_TYPES[".html"])
            # Files of the page
            if parts[0] == "static":
                return self.send_static(parts[1:])
            # Everything else is the API
            if parts[0] != "api":
                raise ApiError("not found", 404)
            self.check_token(query)
            if parts[1:] == ["info"]:
                return self.send_json(
                    {"version": __version__, "targets": target_availability(), "examples": examples()}
                )
            if len(parts) >= 4 and parts[1] == "result":
                result = state.get_result(parts[2])
                if parts[3:] == ["scene"]:
                    if result["scene"] is None:
                        raise ApiError("this file has no 3D scene", 404)
                    return self.send_json(result["scene"])
                if len(parts) == 5 and parts[3] == "mesh" and parts[4].isdigit():
                    number = int(parts[4])
                    if number >= len(result["meshes"]):
                        raise ApiError("unknown mesh", 404)
                    return self.send_bytes(result["meshes"][number], "application/octet-stream")
                if len(parts) == 5 and parts[3] == "export":
                    name, content_type, body = export_bytes(state, parts[2], parts[4])
                    return self.send_bytes(body, content_type, download_name=name)
            raise ApiError("not found", 404)

        def send_static(self, parts):
            """Send one file of the static folder."""
            # Only names that really exist in the folder are served, so a
            # request such as /static/../server.py finds nothing
            path = os.path.realpath(os.path.join(STATIC_DIR, *parts))
            inside = path.startswith(os.path.realpath(STATIC_DIR) + os.sep)
            content_type = CONTENT_TYPES.get(os.path.splitext(path)[1])
            if not inside or not os.path.isfile(path) or content_type is None:
                raise ApiError("not found", 404)
            with open(path, "rb") as handle:
                self.send_bytes(handle.read(), content_type)

        # --- POST and PUT ---------------------------------------------------------

        def do_POST(self):
            self.handle_safely(self.post)

        def do_PUT(self):
            self.handle_safely(self.put)

        def post(self):
            address = urlsplit(self.path)
            self.check_token(parse_qs(address.query))
            if address.path == "/api/session":
                return self.send_json({"session": state.new_session()})
            if address.path == "/api/analyze":
                return self.send_json(analyze(state, self.read_json()))
            raise ApiError("not found", 404)

        def put(self):
            address = urlsplit(self.path)
            query = parse_qs(address.query)
            self.check_token(query)
            parts = [part for part in address.path.split("/") if part]
            # /api/session/<id>/file?path=relative/name
            if len(parts) != 4 or parts[:2] != ["api", "session"] or parts[3] != "file":
                raise ApiError("not found", 404)
            folder = state.session_folder(parts[2])
            relative_path = (query.get("path") or [""])[0]
            length = int(self.headers.get("Content-Length") or 0)
            saved = save_stream(folder, relative_path, self.rfile, length)
            # A dropped zip archive is unpacked right away
            if saved.lower().endswith(".zip"):
                extract_zip(saved, os.path.dirname(saved))
            self.send_json({"ok": True})

    return Handler


# ---------------------------------------------------------------------------
# Starting the server
# ---------------------------------------------------------------------------

def make_server(port=0):
    """Create the server (port 0 = any free port).  Returns (server, state)."""
    state = AppState()
    server = ThreadingHTTPServer(("127.0.0.1", port), make_handler(state))
    # Requests still running must not keep the program alive after Ctrl+C
    server.daemon_threads = True
    return server, state


def serve(port=8765, open_browser=True):
    """Start the dashboard and block until Ctrl+C.  Returns the exit code."""
    try:
        server, state = make_server(port)
    except OSError:
        # The port is taken (maybe by an older urdf-lint): use any free one
        server, state = make_server(0)
    address = f"http://127.0.0.1:{server.server_address[1]}/"
    print(f"urdf-lint dashboard: {address}")
    print("Press Ctrl+C to stop.")
    if open_browser:
        try:
            webbrowser.open(address)
        except Exception:
            # No browser (for example inside Docker): the address is printed above
            pass
    try:
        server.serve_forever()
    except KeyboardInterrupt:
        print("\nurdf-lint: stopped")
    finally:
        server.server_close()
        # Deletes the uploaded files
        state.temp.cleanup()
    return 0
