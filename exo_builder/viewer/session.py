"""Viewer session interface: what the HTTP server needs from a simulator backend.

The web page (static/app.js) only sees the JSON below, so a backend that fills
it can be shown as is. ``server.py --backend NAME`` picks the class from
BACKENDS. Every call runs under ``session.lock`` (simulator APIs are not
thread safe).

JSON contract
-------------
scene()  -> {"frames": [{"path", "exo": bool, "geoms": [geom]}], "coordinates": [coordinate],
             "info": build info, "config": resolved config, "pose": pose()}
    geom: {"type": "mesh", "file"} | {"type": "cylinder", "radius", "half_height"} |
          {"type": "brick", "half": [x, y, z]} | {"type": "ellipsoid", "radii": [x, y, z]} |
          {"type": "sphere", "radius"}; plus "color" [r, g, b], "opacity", "scale" [x, y, z].
          Cylinders are along the frame's Y axis.
    coordinate: {"name", "rotational", "min", "max", "value"} (degrees for rotations, m otherwise)
pose()   -> {"transforms": {path: [x, y, z, qx, qy, qz, qw]} (world, Y up),
             "loads": [{"name", "origin", "force", "axes", "F_ap", "F_axial", "F_ml", "M_ap", "M_axial",
                        "M_ml", "F_lat", "F_total"}] (see exo_builder.analysis),
             "exo_coordinates": {name: value (deg / m)}, "coordinates": [coordinate] or None}
motion(path, step) -> {"frames": [{"t", **pose()}], "energy": [J per frame]}
export(path)       -> {"written": path, "warnings": [...]}  (.osim or .xml: export_model)
mesh(name)         -> {"points", "triangles"...} (see vtp.py) or None
"""
import abc
import importlib
import importlib.util
import threading
from pathlib import Path

import numpy as np

from .. import config as C
from .vtp import read_vtp

# Named human poses (degrees). Both sides get the same values; pelvis_ty is set
# afterwards so the lowest contact sphere touches the floor ("feet on the floor").
# Sign conventions of the Rajagopal-type model: pelvis_tilt < 0 leans the trunk
# forward, ankle_angle > 0 is dorsiflexion; feet stay flat when
# ankle = knee - hip - pelvis_tilt.
POSES = {
    "standing": {},
    "sitting": {"pelvis_tilt": 0, "hip_flexion": 90, "knee_angle": 90, "ankle_angle": 0},
    "squat": {"pelvis_tilt": -20, "hip_flexion": 105, "knee_angle": 105, "ankle_angle": 20},
    "half_squat": {"pelvis_tilt": -10, "hip_flexion": 60, "knee_angle": 70, "ankle_angle": 20},
    "step_up": {"hip_flexion_r": 60, "knee_angle_r": 75, "ankle_angle_r": 15,
                       "hip_flexion_l": -5, "knee_angle_l": 5, "ankle_angle_l": 0},
}

# backend name -> "module:class" (imported only when chosen)
BACKENDS = {"opensim": "exo_builder.viewer.opensim_session:OpenSimSession",
            "mujoco": "exo_builder.viewer.mujoco_session:MuJoCoSession"}


def session_class(backend):
    if backend not in BACKENDS:
        raise ValueError(f"unknown viewer backend {backend!r}; options: {list(BACKENDS)}")
    module, cls = BACKENDS[backend].split(":")
    return getattr(importlib.import_module(module), cls)


def quat(R):
    """Rotation matrix -> (x, y, z, w) quaternion."""
    t = np.trace(R)
    if t > 0:
        s = 2 * np.sqrt(1 + t)
        return [(R[2, 1] - R[1, 2]) / s, (R[0, 2] - R[2, 0]) / s, (R[1, 0] - R[0, 1]) / s, 0.25 * s]
    i = int(np.argmax(np.diag(R)))
    j, k = (i + 1) % 3, (i + 2) % 3
    s = 2 * np.sqrt(1 + R[i, i] - R[j, j] - R[k, k])
    q = [0.0, 0.0, 0.0, (R[k, j] - R[j, k]) / s]
    q[i] = 0.25 * s
    q[j] = (R[j, i] + R[i, j]) / s
    q[k] = (R[k, i] + R[i, k]) / s
    return q


def export_model(path, cfg, skeleton=None, osim_path=None):
    """Write the exo of ``cfg`` to ``path``: MJCF if it ends in .xml, .osim otherwise (built on the
    original human: ``skeleton`` description for MJCF, ``osim_path`` for .osim). Also writes the
    resolved config next to it. Shared by both viewer backends; the simulator
    needed for the chosen format is imported here, so a backend works without the other one."""
    path = Path(path)
    if path.suffix.lower() == ".xml":
        if skeleton is None:  # convert the human .osim (as convert-human does)
            import opensim as osim
            from ..opensim_backend.skeleton import export_skeleton
            skeleton = export_skeleton(osim.Model(str(osim_path)), source=Path(osim_path).name)
        from ..mujoco_backend.builder import build_mjcf
        b = build_mjcf(skeleton, cfg)
        b.save(path)
        warnings = b.info["warnings"]
    else:
        if osim_path is None:
            raise RuntimeError("exporting .osim needs the human .osim (start the viewer with --model HUMAN.osim)")
        try:
            from ..builder import build_exo
        except ImportError as e:
            raise RuntimeError("exporting .osim needs OpenSim installed; export .xml instead") from e
        model, info = build_exo(str(osim_path), cfg)
        model.printToXML(str(path))
        warnings = info["warnings"]
    C.save_config(cfg, path.with_suffix(".exo.yaml"))
    return {"written": str(path.resolve()), "warnings": warnings}


EXPORT_FORMATS = {".osim": "OpenSim .osim", ".xml": "MuJoCo .xml"}
NATIVE_FORMAT = {"opensim": ".osim", "mujoco": ".xml"}


class Session(abc.ABC):
    """One human model + exo config, posed. Subclasses implement the simulator side."""

    backend = None  # name in BACKENDS

    def __init__(self, human_model, cfg):
        self.lock = threading.RLock()
        self.human_path = str(Path(human_model).resolve())
        self.mesh_dirs = [Path(self.human_path).parent / "Geometry", Path(self.human_path).parent,
                          Path.cwd() / "Geometry"]
        self.mesh_cache = {}
        self.pose_deg = {}      # human coordinate -> value set by the user (deg / m)
        self.autofit = True     # refit the exo to the human after every pose change
        self.ground_feet = True  # move the pelvis vertically so the feet touch the floor
        self.cfg = C.load_config(cfg)

    # ------------------------------------------------------- backend side
    @classmethod
    def configure(cls):
        """Process-wide setup before the first session of a viewer run (e.g. log level)."""

    @abc.abstractmethod
    def build(self, cfg):
        """(Re)build the exo from ``cfg`` on the viewer copy of the human and apply the pose."""

    @abc.abstractmethod
    def coordinate_names(self):
        """Names of the model's coordinates; POSES keys are matched against them."""

    @abc.abstractmethod
    def reset_pose(self):
        """Back to the model's default pose (pose_deg is cleared by the caller)."""

    @abc.abstractmethod
    def apply_pose(self):
        """Set pose_deg on the model, then autofit / ground_feet as requested."""

    @abc.abstractmethod
    def scene(self):
        """Static scene (frames + geometry) and the current pose; see the module docstring."""

    @abc.abstractmethod
    def pose(self):
        """Transforms, coupling loads and coordinates at the current pose."""

    @abc.abstractmethod
    def motion(self, path, step):
        """Fit the exo along a human motion file and return a pose per frame."""

    @abc.abstractmethod
    def export(self, path):
        """Build the exo on the original (full) human model and write it to ``path``."""

    # ------------------------------------------------------- shared logic
    def set_named_pose(self, name):
        if name not in POSES:
            raise ValueError(f"unknown pose {name!r}; options: {list(POSES)}")
        self.pose_deg = {}
        self.reset_pose()
        names = set(self.coordinate_names())
        for key, v in POSES[name].items():
            for n in ([key] if key in names else [f"{key}_{s}" for s in ("r", "l")]):
                if n in names:
                    self.pose_deg[n] = v

    def update_pose(self, pose=None, named=None, reset=False, autofit=None, ground_feet=None):
        """One /api/pose request: options, named pose, then individual values, then apply."""
        if autofit is not None:
            self.autofit = bool(autofit)
        if ground_feet is not None:
            self.ground_feet = bool(ground_feet)
        if named:
            self.set_named_pose(named)
        self.pose_deg.update(pose or {})
        if reset:
            self.set_named_pose("standing")
        self.apply_pose()
        return self.pose()

    def mesh(self, name):
        if name not in self.mesh_cache:
            for d in self.mesh_dirs:
                p = d / name
                if p.exists():
                    self.mesh_cache[name] = read_vtp(p)
                    break
            else:
                self.mesh_cache[name] = None
        return self.mesh_cache[name]

    def osim_source(self):
        """The human .osim the exo is built on for an .osim export (None if unknown)."""
        return self.human_path if self.human_path.lower().endswith(".osim") else None

    def export_formats(self):
        """Suffixes the export can write here, native format first: .osim needs OpenSim and the
        human .osim; .xml needs MuJoCo (and OpenSim to convert the human, unless it is converted)."""
        have = {m: importlib.util.find_spec(m) is not None for m in ("opensim", "mujoco")}
        osim = have["opensim"] and self.osim_source() is not None
        xml = have["mujoco"] and (have["opensim"] or self.backend == "mujoco")
        out = [f for f, ok in ((".osim", osim), (".xml", xml)) if ok]
        return sorted(out, key=lambda f: f != NATIVE_FORMAT.get(self.backend))

    def save_config(self, path):
        C.save_config(self.cfg, path)
        return {"written": str(Path(path).resolve())}
