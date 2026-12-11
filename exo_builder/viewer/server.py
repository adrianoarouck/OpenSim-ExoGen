"""Local web viewer: edit an exo configuration and see it on the human model in real time.

    python -m exo_builder.viewer --model models/subject_walk_contact.osim --config full_bilateral

    python -m exo_builder.viewer --backend mujoco --config full_bilateral

Backend: Python standard library HTTP server + a simulator Session
(session.py: the interface and its JSON contract; opensim_session.py and
mujoco_session.py: the implementations). The simulator is chosen once with
``--backend`` when the viewer starts; restart it to switch. One lock around
every session call, simulator APIs are not thread safe.
Frontend: static/index.html with Three.js.
"""
import argparse
import json
import mimetypes
import traceback
import webbrowser
from http.server import BaseHTTPRequestHandler, ThreadingHTTPServer
from pathlib import Path
from urllib.parse import parse_qs, urlparse

from .. import config as C
from .session import BACKENDS, EXPORT_FORMATS, POSES, session_class

# Options the MuJoCo backend does not model (mujoco_backend.emitter.check_config refuses them)
UNSUPPORTED = {"mujoco": {"cuff_model": ("sliding", "contact"), "mode": ("plate_contact",)}}
DEFAULT_MODEL = {"opensim": "models/subject_walk_contact.osim", "mujoco": None}


def meta(session):
    skip = UNSUPPORTED.get(session.backend, {})
    enums = {"mode": C.FOOT_MODES, "model": C.COUPLING_MODELS, "cuff_model": C.CUFF_MODELS,
             "limits": C.LIMIT_MODES, "integrator": C.MUJOCO_INTEGRATORS}
    enums = {k: [o for o in v if o not in skip.get(k, ())] for k, v in enums.items()}
    return {"presets": C.list_presets(), "defaults": C.DEFAULTS, "dof_defaults": C.DOF_DEFAULTS,
            "enums": enums, "unsupported": {k: list(v) for k, v in skip.items()},
            "docs": C.PARAM_DOCS, "model_docs": C.MODEL_DOCS, "references": C.REFERENCES, "poses": list(POSES),
            "human_presets": C.HUMAN_SIZE_PRESETS, "model": session.human_path, "backend": session.backend,
            "export_formats": [{"suffix": f, "label": EXPORT_FORMATS[f]} for f in session.export_formats()]}

STATIC = Path(__file__).parent / "static"


def make_handler(session):
    class Handler(BaseHTTPRequestHandler):
        def log_message(self, *args):
            pass

        def _send(self, code, body, ctype="application/json"):
            data = body if isinstance(body, bytes) else json.dumps(body, default=float).encode()
            self.send_response(code)
            self.send_header("Content-Type", ctype)
            self.send_header("Content-Length", str(len(data)))
            self.send_header("Cache-Control", "no-store")
            self.end_headers()
            self.wfile.write(data)

        def _json(self):
            n = int(self.headers.get("Content-Length", 0))
            return json.loads(self.rfile.read(n) or b"{}")

        def _guard(self, fn):
            try:
                with session.lock:
                    self._send(200, fn())
            except (C.ConfigError, ValueError) as e:  # bad config, or not supported by the backend
                self._send(400, {"error": str(e)})
            except Exception as e:  # report to the page instead of killing the server
                traceback.print_exc()
                self._send(500, {"error": f"{type(e).__name__}: {e}"})

        def do_GET(self):
            url = urlparse(self.path)
            if url.path in ("/", "/index.html"):
                return self._send(200, (STATIC / "index.html").read_bytes(), "text/html; charset=utf-8")
            if url.path.startswith("/static/"):
                p = (STATIC / url.path[len("/static/"):]).resolve()
                if STATIC.resolve() in p.parents and p.exists():
                    ctype = mimetypes.guess_type(str(p))[0] or "application/octet-stream"
                    return self._send(200, p.read_bytes(), ctype)
                return self._send(404, {"error": "not found"})
            if url.path == "/api/scene":
                return self._guard(session.scene)
            if url.path == "/api/meta":
                return self._guard(lambda: meta(session))
            if url.path == "/api/mesh":
                name = parse_qs(url.query).get("file", [""])[0]
                return self._guard(lambda: session.mesh(Path(name).name) or {"missing": name})
            if url.path == "/api/preset":
                name = parse_qs(url.query).get("name", [""])[0]
                return self._guard(lambda: C.load_config(name))
            self._send(404, {"error": "not found"})

        def do_POST(self):
            url = urlparse(self.path)
            body = self._json()
            if url.path == "/api/build":
                def run():
                    session.build(body["config"])
                    return session.scene()
                return self._guard(run)
            if url.path == "/api/pose":
                return self._guard(lambda: session.update_pose(
                    pose=body.get("pose"), named=body.get("named"), reset=body.get("reset"),
                    autofit=body.get("autofit"), ground_feet=body.get("ground_feet")))
            if url.path == "/api/motion":
                return self._guard(lambda: session.motion(body["path"], body.get("step", 2)))
            if url.path == "/api/save":
                return self._guard(lambda: session.save_config(body["path"]))
            if url.path == "/api/export":
                return self._guard(lambda: session.export(body["path"]))
            self._send(404, {"error": "not found"})

    return Handler


def main(argv=None):
    p = argparse.ArgumentParser(description="exo_builder web viewer")
    p.add_argument("--model", help="human model: .osim (opensim; mujoco uses its converted skeleton in "
                   "<dir>/mujoco/ or converts it with OpenSim) or skeleton JSON (mujoco). "
                   "Default: the bundled Rajagopal-type model")
    p.add_argument("--config", default="full_bilateral", help="preset name or YAML")
    p.add_argument("--backend", default="opensim", choices=list(BACKENDS),
                   help="simulator used to build, pose and analyse the model; chosen once at startup "
                        "(restart the viewer to switch)")
    p.add_argument("--port", type=int, default=8765)
    p.add_argument("--no-browser", action="store_true")
    args = p.parse_args(argv)
    print("preparing model ...", flush=True)
    try:
        cls = session_class(args.backend)
        cls.configure()
        session = cls(args.model or DEFAULT_MODEL[args.backend], args.config)
    except ModuleNotFoundError as e:
        if e.name not in ("opensim", "mujoco"):
            raise
        other = "mujoco" if e.name == "opensim" else "opensim"
        raise SystemExit(f"exo viewer: --backend {args.backend} needs {e.name}, which is not installed "
                         f"(see README > Installation); or start with --backend {other}") from None
    server = ThreadingHTTPServer(("127.0.0.1", args.port), make_handler(session))
    url = f"http://127.0.0.1:{args.port}/"
    print(f"exo viewer ({session.backend}) ready at {url}  (Ctrl+C to stop)", flush=True)
    if not args.no_browser:
        webbrowser.open(url)
    try:
        server.serve_forever()
    except KeyboardInterrupt:
        pass


if __name__ == "__main__":
    main()
