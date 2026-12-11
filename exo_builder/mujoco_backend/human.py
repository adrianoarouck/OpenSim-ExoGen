"""MuJoCo human adapter: skeleton description (JSON) -> mjSpec, body-size scaling, snapshot.

The description comes from a one-time conversion of the OpenSim model
(opensim_backend/skeleton.py, ``python -m exo_builder convert-human``).

MJCF layout
-----------
* World: Z up. The OpenSim ground (Y up) is rotated +90 deg about X
  (``W_R_G``); the IR world stays the OpenSim ground, so the same layout code
  serves both backends.
* Bodies keep the OpenSim body frames and names, so every position the layout
  gives "in a human body frame" is valid in both models.
* A joint with offset frames F (parent) and C (child) becomes: slides for the
  translations (along F axes), then hinges for the rotations in the OpenSim
  order, about the origin of C. Joints driven 1:1 by a coordinate carry the
  coordinate's name, so qpos = the OpenSim coordinate value. Axes that follow a
  function of a coordinate (walker knee splines, patella) are joints named
  ``<joint>_r<i>`` / ``<joint>_t<i>`` tied to that coordinate by a quartic
  joint equality; constants are folded into the body placement.
* Sites: one per OpenSim joint, named like the joint, at the child frame C
  (group 4; human.joints in the config refers to them), and one per marker
  (group 3).
* Contact spheres are sphere geoms that collide only with the floor plane.
  Bones are drawn as capsules (no meshes). Visual geoms do not collide.
* Coordinates are not range-limited (OpenSim does not enforce ranges either).
  Keyframe ``default`` = the OpenSim default pose (added by the builder).

Scaling follows OpenSim's Model.scale with "preserve mass distribution" (see
:func:`scale_skeleton`), so a scaled MuJoCo human matches the OpenSim human
scaled with the same factors.
"""
import copy
import json

import mujoco
import numpy as np

from ..ir import ContactSphereInfo, HumanSnapshot
from ..landmarks import Landmarks, body_scale_factors, size_factors

W_R_G = np.array([[1.0, 0.0, 0.0], [0.0, 0.0, -1.0], [0.0, 1.0, 0.0]])  # OpenSim ground -> MuJoCo world
GROUP_MARKER, GROUP_JOINT = 3, 4
BONE_RGBA = [0.89, 0.85, 0.79, 1.0]


def load_skeleton(path):
    with open(path) as fh:
        desc = json.load(fh)
    if not str(desc.get("format", "")).startswith("exo_builder.skeleton/"):
        raise ValueError(f"{path}: not a skeleton description (convert the .osim with 'convert-human')")
    return desc


# ----------------------------------------------------------------- rotations
def axis_rotation(axis, angle):
    a = np.asarray(axis, float)
    a = a / np.linalg.norm(a)
    K = np.array([[0, -a[2], a[1]], [a[2], 0, -a[0]], [-a[1], a[0], 0]])
    return np.eye(3) + np.sin(angle) * K + (1 - np.cos(angle)) * K @ K


def quat(R):
    q = np.zeros(4)
    mujoco.mju_mat2Quat(q, np.asarray(R, float).reshape(9))
    return q


# ------------------------------------------------------------------ joints
def _is_const(a):
    return "constant" in a


def joint_layout(j):
    """Body placement (R0, p0 in the parent body frame, with every joint value at 0) and the
    MuJoCo joints [{name, type, axis, pos, coordinate | driver+polynomial | constant}] of an
    OpenSim joint description, in MJCF order (slides, then hinges)."""
    Rf, pf = np.array(j["parent_frame"]["R"]), np.array(j["parent_frame"]["pos"])
    Rc, pc = np.array(j["child_frame"]["R"]), np.array(j["child_frame"]["pos"])
    rots = [dict(a, index=i) for i, a in enumerate(j["axes"]) if a["kind"] == "rotation"]
    trans = [dict(a, index=i) for i, a in enumerate(j["axes"]) if a["kind"] == "translation"]
    p_const = sum((a["constant"] * np.asarray(a["axis"], float) for a in trans if _is_const(a)), np.zeros(3))
    R_lead, R_trail = np.eye(3), np.eye(3)
    while rots and _is_const(rots[0]):
        a = rots.pop(0)
        R_lead = R_lead @ axis_rotation(a["axis"], a["constant"])
    while rots and _is_const(rots[-1]):
        a = rots.pop()
        R_trail = axis_rotation(a["axis"], a["constant"]) @ R_trail
    R0 = Rf @ R_lead @ R_trail @ Rc.T
    p0 = pf + Rf @ p_const - R0 @ pc
    to_body = Rc @ R_trail.T  # joint-frame (M) directions -> child body frame
    joints = []
    for a in trans:
        if _is_const(a):
            continue
        joints.append(_mj_joint(j, a, "slide", to_body @ R_lead.T @ np.asarray(a["axis"], float), pc))
    for a in rots:
        if _is_const(a) and a["constant"] == 0.0:
            continue
        joints.append(_mj_joint(j, a, "hinge", to_body @ np.asarray(a["axis"], float), pc))
    return R0, p0, joints


def _mj_joint(j, a, kind, axis, pos):
    out = {"type": kind, "axis": axis, "pos": np.asarray(pos, float)}
    if "coordinate" in a:
        out.update(name=a["coordinate"], coordinate=a["coordinate"])
    else:
        out["name"] = f"{j['name']}_{'t' if kind == 'slide' else 'r'}{a['index']}"
        if "polynomial" in a:
            out.update(driver=a["driver"], polynomial=list(a["polynomial"]))
        else:
            out["constant"] = a["constant"]
    return out


# ------------------------------------------------------------------ scaling
def scale_inertia(I, mass, s):
    """OpenSim Body::scaleInertialProperties(s, scaleMass=false): exact for uniform s, else
    the segment is treated as a cylinder along its smallest principal moment."""
    I = np.array(I, float)
    s = np.asarray(s, float)
    if mass <= np.finfo(float).eps:
        return np.zeros((3, 3))
    if np.isclose(s[0], s[1], rtol=1e-12) and np.isclose(s[1], s[2], rtol=1e-12):
        return I * s[0] ** 2
    d = np.diag(I)
    axis = (0 if d[0] <= d[2] else 2) if d[0] <= d[1] else (1 if d[1] <= d[2] else 2)
    radius = np.sqrt(max(2.0 * I[axis, axis] / mass, 0.0))
    oa = 1 if axis == 0 else 0
    length = np.sqrt(max(12.0 * (I[oa, oa] - 0.25 * mass * radius ** 2) / mass, 0.0)) * s[axis]
    others = [k for k in range(3) if k != axis]
    rad_sqr = radius * s[others[0]] * radius * s[others[1]]
    out = I.copy()
    for k in range(3):
        out[k, k] = 0.5 * mass * rad_sqr if k == axis else mass * (length ** 2 / 12.0 + 0.25 * rad_sqr)
    for a in range(3):
        for b in range(3):
            if a != b:
                out[a, b] = I[a, b] * s[a] * s[b]
    return out


def scale_skeleton(desc, body_factors, final_mass=None, default_scale=None):
    """Copy of ``desc`` scaled like OpenSim's Model.scale(preserveMassDist=True, finalMass):
    centres of mass, joint frames and markers scale with their body's factors; translation
    functions of a joint with its parent's factors; inertias as in scale_inertia; then all
    masses (and inertias) by finalMass / total. Contact spheres are not scaled (OpenSim does
    not scale contact geometry). ``default_scale``: {coordinate: factor} for default values."""
    d = copy.deepcopy(desc)
    one = np.ones(3)
    sf = {b["name"]: np.asarray(body_factors.get(b["name"], one), float) for b in d["bodies"]}
    for b in d["bodies"]:
        s = sf[b["name"]]
        b["com"] = (np.asarray(b["com"]) * s).tolist()
        b["inertia"] = scale_inertia(b["inertia"], b["mass"], s).tolist()
    for j in d["joints"]:
        sp, sc = sf.get(j["parent"], one), sf.get(j["child"], one)
        j["parent_frame"]["pos"] = (np.asarray(j["parent_frame"]["pos"]) * sp).tolist()
        j["child_frame"]["pos"] = (np.asarray(j["child_frame"]["pos"]) * sc).tolist()
        for a in j["axes"]:
            if a["kind"] != "translation" or ("coordinate" in a and a["axis"] == [abs(x) for x in a["axis"]]):
                continue  # OpenSim leaves the 1:1 translation DOFs (LinearFunction 1, 0) unscaled
            k = float(np.abs(np.asarray(a["axis"])) @ sp)
            if "polynomial" in a:
                a["polynomial"] = [c * k for c in a["polynomial"]]
            elif "constant" in a:
                a["constant"] *= k
    for mk in d["markers"]:
        mk["pos"] = (np.asarray(mk["pos"]) * sf.get(mk["body"], one)).tolist()
    for g in d.get("meshes", []):  # visual meshes: frame offset and scale factors, as OpenSim does
        k = sf.get(g["body"], one)
        g["pos"], g["scale"] = (np.asarray(g["pos"]) * k).tolist(), (np.asarray(g["scale"]) * k).tolist()
    for name, k in (default_scale or {}).items():
        d["coordinates"][name]["default"] *= k
    if final_mass:
        f = final_mass / sum(b["mass"] for b in d["bodies"])
        for b in d["bodies"]:
            b["mass"] *= f
            b["inertia"] = (np.asarray(b["inertia"]) * f).tolist()
    return d


# ------------------------------------------------------------------ spec
class HumanSpec:
    """The human part of an MJCF model built from a skeleton description."""

    def __init__(self, desc, spec=None):
        self.desc = desc
        self.spec = spec or mujoco.MjSpec()
        self.spec.modelname = desc.get("name") or "human"
        self.spec.compiler.degree = False
        self.bodies = {}         # name -> MjsBody
        self.dependent = {}      # mj joint name -> (driver, polynomial) or (None, [constant])
        self.coordinates = {}    # coordinate -> mj joint name (same)
        self.coordinate_axis = {}  # rotational coordinate -> (parent body, axis in that body)
        self._build()

    def _build(self):
        d, sp = self.desc, self.spec
        sp.option.gravity = W_R_G @ np.asarray(d["gravity"], float)
        inertial = {b["name"]: b for b in d["bodies"]}
        children = {}
        for j in d["joints"]:
            children.setdefault(j["parent"], []).append(j)
        if d.get("floor"):
            f = d["floor"]
            sp.worldbody.add_geom(name=f["name"], type=mujoco.mjtGeom.mjGEOM_PLANE, size=[0, 0, 0.05],
                                  pos=W_R_G @ np.asarray(f["point"]), quat=quat(_plane_frame(W_R_G @ np.asarray(f["normal"]))),
                                  contype=1, conaffinity=1, rgba=[0.8, 0.8, 0.8, 1])
        stack = [(sp.worldbody, "ground", j) for j in children.get("ground", [])]
        while stack:
            parent_mj, parent, j = stack.pop(0)
            R0, p0, joints = joint_layout(j)
            self._record_axes(j)
            if parent == "ground":
                R0, p0 = W_R_G @ R0, W_R_G @ p0
            b = inertial[j["child"]]
            body = parent_mj.add_body(name=b["name"], pos=p0, quat=quat(R0))
            I = np.asarray(b["inertia"])
            body.mass, body.ipos, body.explicitinertial = b["mass"], b["com"], True
            body.fullinertia = [I[0, 0], I[1, 1], I[2, 2], I[0, 1], I[0, 2], I[1, 2]]
            for jt in joints:
                self._add_joint(body, jt)
            body.add_site(name=j["name"], pos=j["child_frame"]["pos"], quat=quat(j["child_frame"]["R"]),
                          group=GROUP_JOINT, size=[0.01, 0, 0])
            self.bodies[b["name"]] = body
            if parent != "ground":
                self._bone(self.bodies[parent], j["parent_frame"]["pos"])
            stack += [(body, b["name"], c) for c in children.get(b["name"], [])]
        for name, body in self.bodies.items():
            if name not in children:  # leaf: a small sphere at the centre of mass
                body.add_geom(type=mujoco.mjtGeom.mjGEOM_SPHERE, size=[0.025, 0, 0], pos=inertial[name]["com"],
                              contype=0, conaffinity=0, group=1, rgba=BONE_RGBA)
        for s in d["contact_spheres"]:
            self.bodies[s["body"]].add_geom(
                name=s["name"], type=mujoco.mjtGeom.mjGEOM_SPHERE, size=[s["radius"], 0, 0], pos=s["pos"],
                contype=0, conaffinity=1, friction=[s.get("static_friction", 1.0), 0.005, 0.0001],
                rgba=[0.2, 0.4, 0.9, 1])
        for mk in d["markers"]:
            self.bodies[mk["body"]].add_site(name=mk["name"], pos=mk["pos"], group=GROUP_MARKER, size=[0.008, 0, 0],
                                             rgba=[1, 0.4, 0.4, 1])
        for a in d["actuators"]:
            lo, hi = a["control_range"]
            act = sp.add_actuator(name=a["name"], target=a["coordinate"], trntype=mujoco.mjtTrn.mjTRN_JOINT,
                                  gear=[a["optimal_force"], 0, 0, 0, 0, 0])
            if np.isfinite(lo) and np.isfinite(hi):
                act.ctrlrange, act.ctrllimited = [lo, hi], mujoco.mjtLimited.mjLIMITED_TRUE
            else:
                act.ctrllimited = mujoco.mjtLimited.mjLIMITED_FALSE

    def _record_axes(self, j):
        """Axis of each rotational coordinate as opensim_backend.human._coordinate_axis gives it:
        the rotation axis with the steepest slope at 0, in the joint's parent frame."""
        Rf = np.asarray(j["parent_frame"]["R"], float)
        best = {}
        for a in j["axes"]:
            if a["kind"] != "rotation":
                continue
            c, slope = (a["coordinate"], 1.0) if "coordinate" in a else (a.get("driver"), (a.get("polynomial") or [0, 0])[1])
            owner = self.desc["coordinates"].get(c, {}).get("joint")
            if c is None or owner != j["name"] or abs(slope) <= abs(best.get(c, (None, 0.0))[1]):
                continue
            best[c] = (Rf @ np.asarray(a["axis"], float) * np.sign(slope), slope)
        for c, (axis, _) in best.items():
            self.coordinate_axis[c] = (j["parent"], axis / np.linalg.norm(axis))

    def _add_joint(self, body, jt):
        kind = mujoco.mjtJoint.mjJNT_SLIDE if jt["type"] == "slide" else mujoco.mjtJoint.mjJNT_HINGE
        mj = body.add_joint(name=jt["name"], type=kind, axis=jt["axis"], pos=jt["pos"],
                            limited=mujoco.mjtLimited.mjLIMITED_FALSE)
        if "coordinate" in jt:
            c = self.desc["coordinates"][jt["coordinate"]]
            mj.range = c["range"]
            self.coordinates[jt["coordinate"]] = jt["name"]
            return
        eq = self.spec.add_equality(type=mujoco.mjtEq.mjEQ_JOINT, name1=jt["name"], name=f"{jt['name']}_coupling")
        if "polynomial" in jt:
            eq.name2 = jt["driver"]
            eq.data[:5] = jt["polynomial"]
            self.dependent[jt["name"]] = (jt["driver"], jt["polynomial"])
        else:
            eq.data[:5] = [jt["constant"], 0, 0, 0, 0]
            self.dependent[jt["name"]] = (None, [jt["constant"]])

    def _bone(self, body, to):
        to = np.asarray(to, float)
        if np.linalg.norm(to) > 0.02:
            body.add_geom(type=mujoco.mjtGeom.mjGEOM_CAPSULE, fromto=np.concatenate([np.zeros(3), to]),
                          size=[0.02, 0, 0], contype=0, conaffinity=0, group=1, rgba=BONE_RGBA)

    # ---------------------------------------------------------------- poses
    def default_coordinates(self):
        return {k: c["default"] for k, c in self.desc["coordinates"].items()}

    def human_qpos(self, model, qpos, coords):
        """Write coordinates (OpenSim names/units) and the joints that follow them into ``qpos``."""
        for name, v in coords.items():
            if name in self.coordinates:
                qpos[model.jnt_qposadr[model.joint(name).id]] = v
        for name, (driver, poly) in self.dependent.items():
            x = qpos[model.jnt_qposadr[model.joint(driver).id]] if driver else 0.0
            qpos[model.jnt_qposadr[model.joint(name).id]] = np.polynomial.polynomial.polyval(x, poly)
        return qpos


def _plane_frame(normal):
    z = np.asarray(normal, float) / np.linalg.norm(normal)
    x = np.cross([0.0, 1.0, 0.0], z)
    if np.linalg.norm(x) < 1e-9:
        x = np.array([1.0, 0.0, 0.0])
    x /= np.linalg.norm(x)
    return np.column_stack([x, np.cross(z, x), z])


# ---------------------------------------------------------------- snapshot
def snapshot(human, model, data):
    """HumanSnapshot (OpenSim ground frame) of the compiled ``model`` posed in ``data``."""
    mujoco.mj_kinematics(model, data)
    G = W_R_G.T
    bodies = list(human.bodies)
    pose = {b: (G @ data.body(b).xmat.reshape(3, 3), G @ data.body(b).xpos) for b in bodies}
    joints = {j["name"]: G @ data.site(j["name"]).xpos for j in human.desc["joints"]}
    def frame_R(body):
        return np.eye(3) if body == "ground" else G @ data.body(body).xmat.reshape(3, 3)
    axes = {c: None for c, v in human.desc["coordinates"].items()}
    axes.update({c: frame_R(parent) @ axis for c, (parent, axis) in human.coordinate_axis.items()})
    markers = {mk["name"]: G @ data.site(mk["name"]).xpos for mk in human.desc["markers"]}
    spheres = [ContactSphereInfo(s["name"], s["body"], G @ data.geom(s["name"]).xpos, s["radius"])
               for s in human.desc["contact_spheres"]]
    names = [s.name for s in spheres] + ([human.desc["floor"]["name"]] if human.desc.get("floor") else [])
    return HumanSnapshot(body_pose=pose, body_mass={b["name"]: b["mass"] for b in human.desc["bodies"]},
                         joint_center=joints, coordinate_axis=axes, markers=markers,
                         contact_geometry=names, contact_spheres=spheres, contact_forces=[])


def posed_snapshot(desc):
    """Compile the human alone, put it in its default pose and take a snapshot."""
    human = HumanSpec(desc)
    model = human.spec.compile()
    data = mujoco.MjData(model)
    human.human_qpos(model, data.qpos, human.default_coordinates())
    return human, snapshot(human, model, data)


def scale_human(desc, cfg):
    """Scale the skeleton to ``cfg['human']['size']`` like opensim_backend.human.scale_human.
    Returns (scaled description, {"reference", "size", "factors"})."""
    _, snap = posed_snapshot(desc)
    out, changed = size_factors(Landmarks(snap, cfg), cfg)
    if not changed:
        return desc, out
    factors = body_scale_factors(cfg, [b["name"] for b in desc["bodies"]], out["factors"])
    pelvis = cfg["human"]["pelvis"]
    pelvis_t = {a["coordinate"]: out["factors"]["height"] for j in desc["joints"] if j["child"] == pelvis
                for a in j["axes"] if a["kind"] == "translation" and "coordinate" in a}
    return scale_skeleton(desc, factors, out["size"]["mass"], pelvis_t), out


def human_mjcf(desc):
    """MJCF text of the human alone (no exo), with the keyframe ``default``."""
    human = HumanSpec(desc)
    model = human.spec.compile()
    data = mujoco.MjData(model)
    human.human_qpos(model, data.qpos, human.default_coordinates())
    human.spec.add_key(name="default", qpos=data.qpos.copy())
    return human.spec.to_xml()
