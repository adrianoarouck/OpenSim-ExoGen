"""Export the skeleton of a human OpenSim model to a simulator-neutral description (JSON).

This is the one-time conversion of the human model for the MuJoCo backend
(``python -m exo_builder convert-human``). Only this step needs OpenSim; the
description is versioned next to the model and mujoco_backend/human.py builds
the MJCF from it (and scales it) without OpenSim.

What is kept: bodies (mass, centre of mass, inertia), joints, coordinates,
contact spheres, the floor, markers, coordinate actuators. Muscles, wrapping
and visual meshes are not exported.

Joints are described the way OpenSim defines them, with the parent and child
offset frames (F on the parent body, C on the child body) and up to six
transform axes (three rotations applied in order, then translations in F).
Each axis is one of:

* ``coordinate``: driven 1:1 (slope +-1) by an independent coordinate;
* ``polynomial``: a function of one independent coordinate (e.g. the walker
  knee splines, or the patella through its coupler constraint), fitted with a
  4th-order polynomial over the coordinate range (MuJoCo's joint equality); the
  fit error is stored;
* ``constant``: a fixed value.

PinJoint (rotation about Z of the joint frames) and WeldJoint are supported;
other joint types raise an error.
"""
import json
from pathlib import Path

import opensim as osim  # before numpy (see exo_builder/__init__.py)
import numpy as np

from ..geometry import rot_from_xyz
from .geometry import rot_to_np, to_np

POLY_DEGREE = 4  # MuJoCo joint equalities take a quartic polynomial
SAMPLES = 401
FORMAT = "exo_builder.skeleton/1"


def _transform_in_base(frame):
    T = frame.findTransformInBaseFrame()
    return rot_to_np(T.R()), to_np(T.p())


def _frame(R, p):
    return {"pos": [float(x) for x in p], "R": [[float(x) for x in row] for row in R]}


def _coupled(model):
    """Dependent coordinate -> (independent coordinate, callable value(x))."""
    out = {}
    for con in model.getConstraintSet():
        cc = osim.CoordinateCouplerConstraint.safeDownCast(con)
        if cc is None:
            continue
        names = cc.getIndependentCoordinateNames()
        if names.getSize() != 1:
            raise NotImplementedError(f"{cc.getName()}: couplers with several independent coordinates")
        k = osim.PropertyHelper.getValueDouble(cc.getPropertyByName("scale_factor"))
        f = cc.getFunction()
        out[cc.getDependentCoordinateName()] = (names.get(0), lambda x, f=f, k=k: k * f.calcValue(osim.Vector(1, x)))
    return out


def _axis_entry(model, ta, kind, coupled):
    axis = [float(x) for x in to_np(ta.getAxis())]
    names = ta.getCoordinateNamesInArray()
    coords = [names.get(k) for k in range(names.getSize())]
    f = ta.get_function()
    if not coords:
        return {"kind": kind, "axis": axis, "constant": float(f.calcValue(osim.Vector(1, 0.0)))}
    if len(coords) > 1:
        raise NotImplementedError(f"transform axis driven by several coordinates: {coords}")
    c = coords[0]
    lin = osim.LinearFunction.safeDownCast(f)
    if lin is not None and c not in coupled and lin.getIntercept() == 0.0 and abs(lin.getSlope()) == 1.0:
        return {"kind": kind, "axis": [lin.getSlope() * a for a in axis], "coordinate": c}
    driver, inner = coupled.get(c, (c, lambda x: x))
    dc = model.getCoordinateSet().get(driver)
    x = np.linspace(dc.getRangeMin(), dc.getRangeMax(), SAMPLES)
    y = np.array([f.calcValue(osim.Vector(1, inner(v))) for v in x])
    coef = np.polynomial.polynomial.polyfit(x, y, POLY_DEGREE)  # a0 + a1 x + ...
    err = float(np.max(np.abs(np.polynomial.polynomial.polyval(x, coef) - y)))
    return {"kind": kind, "axis": axis, "driver": driver, "polynomial": [float(a) for a in coef],
            "fit_max_error": err, "fit_range": [float(x[0]), float(x[-1])]}


def _joint(model, j, coupled):
    cls = j.getConcreteClassName()
    Rf, pf = _transform_in_base(j.getParentFrame())
    Rc, pc = _transform_in_base(j.getChildFrame())
    out = {"name": j.getName(), "type": cls, "parent": j.getParentFrame().findBaseFrame().getName(),
           "child": j.getChildFrame().findBaseFrame().getName(),
           "parent_frame": _frame(Rf, pf), "child_frame": _frame(Rc, pc), "axes": []}
    if cls == "WeldJoint":
        return out
    if cls == "PinJoint":
        out["axes"] = [{"kind": "rotation", "axis": [0.0, 0.0, 1.0], "coordinate": j.get_coordinates(0).getName()}]
        return out
    cj = osim.CustomJoint.safeDownCast(j)
    if cj is None:
        raise NotImplementedError(f"joint {j.getName()}: {cls} is not supported (Custom, Pin and Weld are)")
    st = cj.getSpatialTransform()
    out["axes"] = [_axis_entry(model, st.getTransformAxis(i), "rotation" if i < 3 else "translation", coupled)
                   for i in range(6)]
    return out


def export_skeleton(model, source=""):
    """Description (dict) of ``model``'s skeleton; see the module docstring."""
    model.initSystem()
    coupled = _coupled(model)
    bodies = []
    for b in model.getBodySet():
        I = to_np(b.get_inertia())  # Ixx Iyy Izz Ixy Ixz Iyz
        bodies.append({"name": b.getName(), "mass": b.getMass(), "com": to_np(b.getMassCenter()).tolist(),
                       "inertia": [[I[0], I[3], I[4]], [I[3], I[1], I[5]], [I[4], I[5], I[2]]]})
    coordinates = {}
    for c in model.getCoordinateSet():
        if c.getName() in coupled:
            continue
        coordinates[c.getName()] = {"joint": c.getJoint().getName(), "rotational": c.getMotionType() == 1,
                                    "default": c.getDefaultValue(),
                                    "range": [c.getRangeMin(), c.getRangeMax()], "locked": c.get_locked()}
    spheres, floor = [], None
    cgs = model.getContactGeometrySet()
    for i in range(cgs.getSize()):
        g = cgs.get(i)
        R, p = _transform_in_base(g.getFrame())
        body = g.getFrame().findBaseFrame().getName()
        sph = osim.ContactSphere.safeDownCast(g)
        if sph is not None:
            spheres.append({"name": g.getName(), "body": body, "radius": sph.getRadius(),
                            "pos": (p + R @ to_np(g.get_location())).tolist()})
        elif osim.ContactHalfSpace.safeDownCast(g) is not None and body == "ground":
            # ContactHalfSpace: outward normal = -X of its frame
            Rg = R @ rot_from_xyz(to_np(g.get_orientation()))
            floor = {"name": g.getName(), "point": (p + R @ to_np(g.get_location())).tolist(),
                     "normal": (-Rg[:, 0]).tolist()}
    friction = {}
    for f in model.getForceSet():
        sf = osim.SmoothSphereHalfSpaceForce.safeDownCast(f)
        if sf is not None:
            friction[f.getSocket("sphere").getConnecteePath().split("/")[-1]] = {
                "static_friction": sf.get_static_friction(), "dynamic_friction": sf.get_dynamic_friction(),
                "stiffness": sf.get_stiffness(), "dissipation": sf.get_dissipation()}
    for s in spheres:
        s.update(friction.get(s["name"], {}))
    markers = []
    for mk in model.getMarkerSet():
        R, p = _transform_in_base(mk.getParentFrame())
        markers.append({"name": mk.getName(), "body": mk.getParentFrame().findBaseFrame().getName(),
                        "pos": (p + R @ to_np(mk.get_location())).tolist()})
    actuators = []
    for f in model.getForceSet():
        a = osim.CoordinateActuator.safeDownCast(f)
        if a is not None:
            actuators.append({"name": a.getName(), "coordinate": a.get_coordinate(),
                              "optimal_force": a.getOptimalForce(),
                              "control_range": [a.getMinControl(), a.getMaxControl()]})
    meshes = []  # visual meshes (.vtp), for the web viewer
    for comp in model.getComponentsList():
        fr = osim.Frame.safeDownCast(comp)
        if fr is None:
            continue
        for i in range(fr.getPropertyByName("attached_geometry").size()):
            g = osim.Mesh.safeDownCast(fr.get_attached_geometry(i))
            if g is None or not g.get_Appearance().get_visible():
                continue
            R, p = _transform_in_base(fr)
            app = g.get_Appearance()
            meshes.append({"body": fr.findBaseFrame().getName(), "file": g.get_mesh_file(), **_frame(R, p),
                           "scale": to_np(g.get_scale_factors()).tolist(), "color": to_np(app.get_color()).tolist(),
                           "opacity": app.get_opacity()})
    return {"format": FORMAT, "name": model.getName(), "source": source,
            "opensim_version": osim.__version__, "gravity": to_np(model.getGravity()).tolist(),
            "bodies": bodies, "joints": [_joint(model, j, coupled) for j in model.getJointSet()],
            "coordinates": coordinates, "coupled_coordinates": sorted(coupled),
            "contact_spheres": spheres, "floor": floor, "markers": markers, "actuators": actuators,
            "meshes": meshes,
            "dropped": sorted({f.getConcreteClassName() for f in model.getForceSet()} -
                              {"CoordinateActuator", "SmoothSphereHalfSpaceForce"})}


def write_skeleton(osim_path, out_path):
    model = osim.Model(str(osim_path))
    desc = export_skeleton(model, source=Path(osim_path).name)
    Path(out_path).parent.mkdir(parents=True, exist_ok=True)
    with open(out_path, "w") as fh:
        json.dump(desc, fh, indent=1)
    return desc
