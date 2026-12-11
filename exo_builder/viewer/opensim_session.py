"""OpenSim implementation of the viewer :class:`~exo_builder.viewer.session.Session`.

The viewer builds on a muscle-free copy of the human model (faster);
"Export .osim" builds on the original model.
"""
import tempfile
from pathlib import Path

import opensim as osim  # before numpy (OpenSim 4.6 DLL clash)
import numpy as np

from .. import config as C
from ..builder import build_exo
from ..opensim_backend.analysis import coupling_loads, iterate_states, read_coordinates
from ..opensim_backend.geometry import rot_to_np, to_np
from ..opensim_backend.kinematics import ExoFitter, exo_coordinates, fit_exo_to_motion
from .session import Session, quat

GEOMS = {
    "Mesh": lambda g: {"type": "mesh", "file": osim.Mesh.safeDownCast(g).get_mesh_file()},
    "Cylinder": lambda g: {"type": "cylinder", "radius": osim.Cylinder.safeDownCast(g).get_radius(),
                           "half_height": osim.Cylinder.safeDownCast(g).get_half_height()},
    "Brick": lambda g: {"type": "brick", "half": to_np(osim.Brick.safeDownCast(g).get_half_lengths()).tolist()},
    "Ellipsoid": lambda g: {"type": "ellipsoid", "radii": to_np(osim.Ellipsoid.safeDownCast(g).get_radii()).tolist()},
    "Sphere": lambda g: {"type": "sphere", "radius": osim.Sphere.safeDownCast(g).get_radius()},
}


class OpenSimSession(Session):
    backend = "opensim"

    @classmethod
    def configure(cls):
        osim.Logger.setLevelString("warn")

    def __init__(self, human_model, cfg):
        super().__init__(human_model, cfg)
        proc = osim.ModelProcessor(self.human_path)
        proc.append(osim.ModOpRemoveMuscles())
        tmp = Path(tempfile.mkdtemp(prefix="exo_viewer_")) / "human_viewer.osim"
        proc.process().printToXML(str(tmp))
        self.viewer_path = str(tmp)
        self.build(self.cfg)

    # ----------------------------------------------------------- building
    def build(self, cfg):
        cfg = C.load_config(cfg)
        model, info = build_exo(self.viewer_path, cfg)
        self.state = model.initSystem()
        self.model, self.info, self.cfg = model, info, cfg
        self.exo_names = set(exo_coordinates(model))
        self.fitter = ExoFitter(model, self.state)
        self.frames = []
        for comp in model.getComponentsList():
            f = osim.Frame.safeDownCast(comp)
            if f is None:
                continue
            geoms = []
            for i in range(f.getPropertyByName("attached_geometry").size()):
                g = f.get_attached_geometry(i)
                maker = GEOMS.get(g.getConcreteClassName())
                app = g.get_Appearance()
                if maker is None or not app.get_visible():
                    continue
                d = maker(g)
                d.update(color=to_np(app.get_color()).tolist(), opacity=app.get_opacity(),
                         scale=to_np(g.get_scale_factors()).tolist())
                geoms.append(d)
            if geoms:
                path = f.getAbsolutePathString()
                self.frames.append({"path": path, "exo": "/exo_" in path, "geoms": geoms, "obj": f})
        self.apply_pose()

    def coordinate_names(self):
        return [c.getName() for c in self.model.getCoordinateSet()]

    def coordinates(self):
        out = []
        for c in self.model.getCoordinateSet():
            name = c.getName()
            if name in self.exo_names or c.isDependent(self.state):
                continue
            rot = c.getMotionType() == 1
            k = np.degrees(1) if rot else 1.0
            out.append({"name": name, "rotational": rot, "min": c.getRangeMin() * k, "max": c.getRangeMax() * k,
                        "value": c.getValue(self.state) * k})
        return out

    # ------------------------------------------------------------- posing
    def reset_pose(self):
        self.state = self.model.initSystem()
        self.fitter = ExoFitter(self.model, self.state)

    def apply_pose(self):
        cs = self.model.getCoordinateSet()
        for name, v in self.pose_deg.items():
            if cs.contains(name) and name not in self.exo_names:
                c = cs.get(name)
                c.setValue(self.state, float(np.radians(v) if c.getMotionType() == 1 else v), False)
        self._update_dependent()
        if self.autofit:
            self.fitter.fit(self.state)
        if self.ground_feet and cs.contains("pelvis_ty"):
            self._put_feet_on_floor()
        self.model.realizeVelocity(self.state)

    def _put_feet_on_floor(self):
        """Shift pelvis_ty so the lowest contact sphere touches y = 0, then refit the exo."""
        self.model.realizePosition(self.state)
        lowest = np.inf
        floor = self.cfg["human"]["floor"]
        on_floor = set()  # spheres that touch the floor (not the pads of contact cuffs)
        for f in self.model.getForceSet():
            if f.getConcreteClassName() == "SmoothSphereHalfSpaceForce" and \
                    f.getSocket("half_space").getConnecteePath().endswith(f"/{floor}"):
                on_floor.add(f.getSocket("sphere").getConnecteePath().split("/")[-1])
        cgs = self.model.getContactGeometrySet()
        for i in range(cgs.getSize()):
            sph = osim.ContactSphere.safeDownCast(cgs.get(i))
            if sph is not None and sph.getName() in on_floor:
                y = sph.getFrame().findStationLocationInGround(self.state, sph.get_location()).get(1)
                lowest = min(lowest, y - sph.getRadius())
        if not np.isfinite(lowest) or abs(lowest) < 1e-5:
            return
        ty = self.model.getCoordinateSet().get("pelvis_ty")
        ty.setValue(self.state, ty.getValue(self.state) - lowest, False)
        self.pose_deg["pelvis_ty"] = ty.getValue(self.state)
        if self.autofit:
            self.fitter.fit(self.state)

    def _update_dependent(self):
        """Patella-like CoordinateCouplerConstraints (dependent = f(independent))."""
        cs = self.model.getCoordinateSet()
        for con in self.model.getConstraintSet():
            cc = osim.CoordinateCouplerConstraint.safeDownCast(con)
            if cc is None:
                continue
            names = cc.getIndependentCoordinateNames()
            x = osim.Vector([cs.get(names.get(i)).getValue(self.state) for i in range(names.getSize())])
            dep = cs.get(cc.getDependentCoordinateName())
            # no getScaleFactor() in Python: read the property directly
            k = osim.PropertyHelper.getValueDouble(cc.getPropertyByName("scale_factor"))
            dep.setValue(self.state, cc.getFunction().calcValue(x) * k, False)

    # ----------------------------------------------------------- outputs
    def scene(self):
        return {"frames": [{k: f[k] for k in ("path", "exo", "geoms")} for f in self.frames],
                "coordinates": self.coordinates(), "info": self.info, "config": self.cfg,
                "pose": self.pose()}

    def pose(self, state=None):
        s = state or self.state
        transforms = {}
        for f in self.frames:
            T = f["obj"].getTransformInGround(s)
            transforms[f["path"]] = to_np(T.p()).tolist() + quat(rot_to_np(T.R()))
        loads = []
        for name, d in coupling_loads(self.model, s).items():
            loads.append({"name": name, "origin": d["origin"].tolist(), "force": d["F_ground"].tolist(),
                          # cuff axes in ground: anteroposterior, longitudinal, mediolateral
                          "axes": d["axes"].tolist(),
                          **{k: float(d[k]) for k in ("F_ap", "F_axial", "F_ml", "M_ap", "M_axial", "M_ml",
                                                      "F_lat", "F_total")}})
        exo = {n: float(np.degrees(self.model.getCoordinateSet().get(n).getValue(s))
                        if self.model.getCoordinateSet().get(n).getMotionType() == 1
                        else self.model.getCoordinateSet().get(n).getValue(s)) for n in sorted(self.exo_names)}
        return {"transforms": transforms, "loads": loads, "exo_coordinates": exo,
                "coordinates": self.coordinates() if state is None else None}

    def motion(self, path, step):
        time, table, energy = fit_exo_to_motion(self.model, path, step=max(1, int(step)))
        t, data = read_coordinates(table, self.model)
        frames = [{"t": float(tt), **self.pose(s)} for tt, s in iterate_states(self.model, t, data)]
        self.reset_pose()
        self.apply_pose()
        return {"frames": frames, "energy": energy.tolist()}

    def export(self, path):
        model, info = build_exo(self.human_path, self.cfg)
        model.printToXML(str(path))
        C.save_config(self.cfg, Path(path).with_suffix(".exo.yaml"))
        return {"written": str(Path(path).resolve()), "warnings": info["warnings"]}
