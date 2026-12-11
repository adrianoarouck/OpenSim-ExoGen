"""Local web viewer: edit an exo configuration and see it on the human model in real time.

    python -m exo_builder.viewer --model models/subject_walk_contact.osim --config full_bilateral

Backend: Python standard library HTTP server + a simulator Session
(session.py: the interface and its JSON contract; opensim_session.py: the
OpenSim implementation, the only one for now, chosen with ``--backend``). One
lock around every session call, simulator APIs are not thread safe.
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
from .session import BACKENDS, POSES, session_class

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
            except C.ConfigError as e:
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
                return self._guard(lambda: {
                    "presets": C.list_presets(), "defaults": C.DEFAULTS, "dof_defaults": C.DOF_DEFAULTS,
                    "enums": {"mode": C.FOOT_MODES, "model": C.COUPLING_MODELS, "cuff_model": C.CUFF_MODELS,
                              "limits": C.LIMIT_MODES},
                    "docs": C.PARAM_DOCS, "model_docs": C.MODEL_DOCS, "references": C.REFERENCES, "poses": list(POSES),
                    "human_presets": C.HUMAN_SIZE_PRESETS,
                    "model": session.human_path, "backend": session.backend})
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
    p.add_argument("--model", default="models/subject_walk_contact.osim", help="human .osim")
    p.add_argument("--config", default="full_bilateral", help="preset name or YAML")
    p.add_argument("--backend", default="opensim", choices=list(BACKENDS),
                   help="simulator used to build and pose the model")
    p.add_argument("--port", type=int, default=8765)
    p.add_argument("--no-browser", action="store_true")
    args = p.parse_args(argv)
    print("preparing model ...", flush=True)
    cls = session_class(args.backend)
    cls.configure()
    session = cls(args.model, args.config)
    server = ThreadingHTTPServer(("127.0.0.1", args.port), make_handler(session))
    url = f"http://127.0.0.1:{args.port}/"
    print(f"exo viewer ready at {url}  (Ctrl+C to stop)", flush=True)
    if not args.no_browser:
        webbrowser.open(url)
    try:
        server.serve_forever()
    except KeyboardInterrupt:
        pass


if __name__ == "__main__":
    main()
