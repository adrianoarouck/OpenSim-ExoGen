"""MuJoCo implementation of the viewer :class:`~exo_builder.viewer.session.Session`.

The human is the skeleton description written by ``convert-human`` (an ``.osim``
next to a converted skeleton, or any ``.osim`` when OpenSim is installed, also
works). The page gets the same JSON as with OpenSim: transforms in the OpenSim
ground convention (Y up), human meshes (.vtp) and exo shapes on their bodies,
coupling loads from the MuJoCo analysis. Export writes an MJCF (.xml) or, when
OpenSim and the original .osim are available, an .osim.
"""
from pathlib import Path

import mujoco
import numpy as np

from .. import config as C
from ..ir import GeomSpec
from ..mujoco_backend import analysis as MA
from ..mujoco_backend.builder import DEFAULT_SKELETON, build_mjcf
from ..mujoco_backend.human import W_R_G, load_skeleton
from .session import Session, export_model, quat

G = W_R_G.T  # MuJoCo world -> OpenSim ground (the page's Y-up world)


def resolve_human(path):
    """(skeleton JSON path or description, .osim path or None) for a --model argument."""
    if path is None:
        return DEFAULT_SKELETON, DEFAULT_SKELETON.parents[1] / "subject_walk_contact.osim"
    p = Path(path)
    if p.suffix.lower() != ".osim":
        osim_path = p.parents[1] / load_skeleton(p).get("source", "") if len(p.parents) > 1 else None
        return p, (osim_path if osim_path and osim_path.is_file() else None)
    converted = p.parent / "mujoco" / f"{p.stem}.skeleton.json"
    if converted.is_file():
        return converted, p
    try:  # convert on the fly (needs OpenSim)
        import opensim as osim
        from ..opensim_backend.skeleton import export_skeleton
    except ImportError as e:
        raise RuntimeError(f"{p} has no converted skeleton ({converted}) and OpenSim is not installed to "
                           "convert it: run 'python -m exo_builder convert-human' on a machine with OpenSim") from e
    return export_skeleton(osim.Model(str(p)), source=p.name), p


class MuJoCoSession(Session):
    backend = "mujoco"

    def __init__(self, human_model, cfg):
        skeleton, self.osim_path = resolve_human(human_model)
        self.desc = skeleton if isinstance(skeleton, dict) else load_skeleton(skeleton)
        super().__init__(self.osim_path if isinstance(skeleton, dict) else skeleton, cfg)
        root = Path(self.human_path).parent
        self.mesh_dirs += [root.parent / "Geometry", root / "Geometry"]
        self.build(self.cfg)

    # ----------------------------------------------------------- building
    def build(self, cfg):
        cfg = C.load_config(cfg)
        b = build_mjcf(self.desc, cfg)
        self.b, self.model, self.info, self.cfg = b, b.model, b.info, cfg
        self.data = mujoco.MjData(self.model)
        self.fitter = MA.ExoFitter(self.model)
        self.human_coords = b.human.desc["coordinates"]
        self.exo_joints = [mujoco.mj_id2name(self.model, mujoco.mjtObj.mjOBJ_JOINT, j)
                           for j in MA.exo_joints(self.model)]
        # Frames named as in the OpenSim viewer (same transform keys in both backends): shapes on
        # the body frame itself -> /bodyset/<body>, on an offset frame -> /bodyset/<body>/<frame>.
        frames = {}

        def add(path, body, R, p, geom, exo):
            f = frames.setdefault(path, {"path": path, "exo": exo, "body": body, "geoms": [],
                                         "R": np.eye(3) if R is None else np.asarray(R, float),
                                         "p": np.zeros(3) if p is None else np.asarray(p, float)})
            f["geoms"].append(geom)

        for i, g in enumerate(b.human.desc.get("meshes", [])):
            R, p = np.asarray(g["R"], float), np.asarray(g["pos"], float)
            on_body = np.allclose(R, np.eye(3)) and np.allclose(p, 0)
            add(f"/bodyset/{g['body']}" + ("" if on_body else f"/mesh_{i}"), g["body"], R, p,
                {"type": "mesh", "file": g["file"], "color": g["color"], "opacity": g["opacity"],
                 "scale": g["scale"]}, False)
        for a in b.ir.attachments:
            if not isinstance(a, GeomSpec):
                continue
            geom = {"cylinder": lambda s: {"type": "cylinder", "radius": s[0], "half_height": s[1]},
                    "brick": lambda s: {"type": "brick", "half": list(s)},
                    "ellipsoid": lambda s: {"type": "ellipsoid", "radii": list(s)}}[a.shape](a.size)
            geom.update(color=list(a.color), opacity=float(a.opacity), scale=[1.0, 1.0, 1.0])
            path = f"/bodyset/{a.body}" + ("" if a.pos is None else f"/{a.body}_{a.name}_geom")
            add(path, a.body, a.R, a.pos, geom, True)
        self.frames = list(frames.values())
        self.reset_pose()
        self.apply_pose()

    def coordinate_names(self):
        return list(self.human_coords) + self.exo_joints

    def _qadr(self, name):
        return self.model.jnt_qposadr[self.model.joint(name).id]

    def coordinates(self):
        out = []
        for name, c in self.human_coords.items():
            k = np.degrees(1) if c["rotational"] else 1.0
            out.append({"name": name, "rotational": c["rotational"], "min": c["range"][0] * k,
                        "max": c["range"][1] * k, "value": float(self.data.qpos[self._qadr(name)] * k)})
        return out

    # ------------------------------------------------------------- posing
    def reset_pose(self):
        mujoco.mj_resetDataKeyframe(self.model, self.data, 0)
        mujoco.mj_kinematics(self.model, self.data)

    def _set_human(self, values):
        """values: {coordinate: value} in rad / m."""
        for name, v in values.items():
            if name in self.human_coords:
                self.data.qpos[self._qadr(name)] = v
        self.data.qvel[:] = 0
        MA.human_dependents(self.model, self.data)

    def _fit_or_follow(self, x0=None):
        if self.autofit:
            return self.fitter.fit(self.data, x0)[1]
        MA.set_bushing_q(self.model, self.data)
        return float(0.5 * np.sum(self.fitter.residual(self.data) ** 2))

    def apply_pose(self):
        self._set_human({n: (np.radians(v) if self.human_coords[n]["rotational"] else v)
                         for n, v in self.pose_deg.items() if n in self.human_coords})
        self._fit_or_follow()
        if self.ground_feet and "pelvis_ty" in self.human_coords:
            self._put_feet_on_floor()
        mujoco.mj_forward(self.model, self.data)

    def _put_feet_on_floor(self):
        """Shift pelvis_ty so the lowest contact sphere touches the floor, then refit the exo."""
        mujoco.mj_kinematics(self.model, self.data)
        lowest = min(((G @ self.data.geom(s["name"]).xpos)[1] - s["radius"]
                      for s in self.b.human.desc["contact_spheres"]), default=np.inf)
        if not np.isfinite(lowest) or abs(lowest) < 1e-5:
            return
        a = self._qadr("pelvis_ty")
        self.data.qpos[a] -= lowest
        self.pose_deg["pelvis_ty"] = float(self.data.qpos[a])
        self._fit_or_follow()

    # ----------------------------------------------------------- outputs
    def scene(self):
        return {"frames": [{k: f[k] for k in ("path", "exo", "geoms")} for f in self.frames],
                "coordinates": self.coordinates(), "info": self.info, "config": self.cfg,
                "pose": self.pose()}

    def pose(self, with_coordinates=True):
        m, d = self.model, self.data
        mujoco.mj_forward(m, d)
        transforms = {}
        for f in self.frames:
            Rb, pb = G @ d.body(f["body"]).xmat.reshape(3, 3), G @ d.body(f["body"]).xpos
            transforms[f["path"]] = (pb + Rb @ f["p"]).tolist() + quat(Rb @ f["R"])
        loads = []
        for name, v in MA.coupling_loads(m, d, ground="opensim").items():
            loads.append({"name": name, "origin": v["origin"].tolist(), "force": v["F_ground"].tolist(),
                          "axes": v["axes"].tolist(),
                          **{k: float(v[k]) for k in ("F_ap", "F_axial", "F_ml", "M_ap", "M_axial", "M_ml",
                                                      "F_lat", "F_total")}})
        exo = {}
        for n in sorted(self.exo_joints):
            j = m.joint(n).id
            q = float(d.qpos[m.jnt_qposadr[j]])
            exo[n] = float(np.degrees(q)) if m.jnt_type[j] == mujoco.mjtJoint.mjJNT_HINGE else q
        return {"transforms": transforms, "loads": loads, "exo_coordinates": exo,
                "coordinates": self.coordinates() if with_coordinates else None}

    def motion(self, path, step):
        """Fit the exo to every ``step``-th frame, then give each frame finite-difference speeds
        (as the OpenSim viewer does) so the loads include the coupling damping."""
        time, table, degrees = MA.read_motion(path)
        rows = list(range(0, len(time), max(1, int(step))))
        Q, energy, x = [], [], None
        for i in rows:
            values = {}
            for name, col in table.items():
                c = self.human_coords.get(name)
                if c is not None:
                    values[name] = np.radians(col[i]) if degrees and c["rotational"] else col[i]
            self._set_human(values)
            x, cost = self.fitter.fit(self.data, x)
            energy.append(cost)
            Q.append(self.data.qpos.copy())
        t = np.asarray(time)[rows]
        V = MA.finite_difference_qvel(self.model, Q, t, self.fitter.parts)
        frames = []
        for k in range(len(rows)):
            self.data.qpos[:], self.data.qvel[:] = Q[k], V[k]
            frames.append({"t": float(t[k]), **self.pose(with_coordinates=False)})
        self.data.qvel[:] = 0
        self.reset_pose()
        self.apply_pose()
        return {"frames": frames, "energy": energy}

    def osim_source(self):
        return str(self.osim_path) if self.osim_path else None

    def export(self, path):
        return export_model(path, self.cfg, skeleton=self.desc, osim_path=self.osim_path)

