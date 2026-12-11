"""MuJoCo emitter: write an :class:`~exo_builder.ir.ExoIR` into an mjSpec that already holds the human.

Element mapping (the OpenSim one is in opensim_backend/emitter.py):

    BodySpec            -> body (explicit inertia)     FrameSpec -> site (group 5)
    GeomSpec            -> visual geom (group 2, no collision; cylinders turned from Y to Z)
    JointSpec weld      -> child body fixed to its parent
    JointSpec custom    -> slides along the parent-frame axes, then hinges in axis order
                           (= OpenSim CustomJoint); fixed axes are dropped
    ActuatorSpec        -> motor, gear = optimal_force, ctrlrange [-1, 1]
    SpringSpec          -> joint stiffness / springref / damping
    LimitForceSpec      -> fixed tendon on the joint with a dead-band spring outside [lower, upper]
                           (the 2 deg smoothing and the out-of-range damping are not represented)
    BushingSpec         -> "bushing body": a light body on frame1 with 3 slides (frame1 axes) and
                           3 hinges (X, Y, Z body-fixed), each with the bushing stiffness (cubic
                           term through the joint stiffness polynomial) and damping, welded to
                           frame2 by a site weld. The joint values are exactly the deflection of
                           OpenSim's BushingForce (X-Y-Z body-fixed angles + translation in frame1).
                           The tissue bushing of a ``ring`` cuff becomes the ring body's own joints.
    WeldSpec            -> site weld equality

Not supported (v1, the emitter raises :class:`UnsupportedFeature`): ``sliding`` and
``contact`` cuffs, ``plate_contact`` feet, custom bushing ``expressions``, friction forces.

Joint names: exo coordinates keep their OpenSim names; bushing joints are
``<coupling>_tx/_ty/_tz/_rx/_ry/_rz``. The keyframe ``default`` holds the default pose.
"""
import numpy as np
import mujoco

from .. import config as C
from ..config import DEFAULTS
from ..geometry import body_xyz_angles
from ..ir import (GROUND, ActuatorSpec, BushingSpec, ContactForceSpec, FrameSpec, FrictionSpec, GeomSpec,
                  LimitForceSpec, SpringSpec)
from .human import W_R_G, joint_layout, quat

GROUP_EXO, GROUP_FRAME = 2, 5
BUSHING_DOFS = ("tx", "ty", "tz", "rx", "ry", "rz")  # slides first, then X-Y-Z hinges
BUSHING_SUFFIX = "_bushing"
MUJOCO_DEFAULTS = DEFAULTS["mujoco"]
INTEGRATORS = {"euler": mujoco.mjtIntegrator.mjINT_EULER, "rk4": mujoco.mjtIntegrator.mjINT_RK4,
               "implicit": mujoco.mjtIntegrator.mjINT_IMPLICIT,
               "implicitfast": mujoco.mjtIntegrator.mjINT_IMPLICITFAST}


class UnsupportedFeature(ValueError):
    """The IR uses something the MuJoCo backend does not model (yet)."""


def check_config(cfg):
    """Refuse, before any work, a config that uses what the MuJoCo backend does not model."""
    problems = []
    for side in cfg["sides"]:
        view = C.side_view(cfg, side)
        couplings = []
        if view["pelvis_unit"]["enabled"]:
            couplings.append(("pelvis_unit.attach", view["pelvis_unit"]["attach"]))
        for seg in C.enabled_segments(view):
            spec = view["segments"][seg]
            if seg == "foot":
                if spec["mode"] == "plate_contact":
                    problems.append(f"segments.foot.mode = plate_contact ({side} side)")
                elif spec["mode"] != "weld":
                    couplings.append(("segments.foot.binding", spec["binding"]))
                continue
            for i, cuff in enumerate(spec.get("cuffs", [])):
                couplings.append((f"segments.{seg}.cuffs[{i}]", C.cuff_spec(view, cuff)))
        for where, c in couplings:
            if c.get("model") in ("sliding", "contact"):
                problems.append(f"{where}.model = {c['model']} ({side} side)")
            elif c.get("model") == "nonlinear" and c.get("expressions"):
                problems.append(f"{where}.expressions ({side} side)")
    problems = list(dict.fromkeys(problems))
    if problems:
        raise UnsupportedFeature(
            "The MuJoCo backend supports the linear, nonlinear (cubic) and ring cuff models and bushing or weld "
            "belt/foot bindings, without contact. Not supported:\n  - " + "\n  - ".join(problems) +
            "\nUse the OpenSim backend for these, or change the coupling models in the config.")


def check_supported(ir):
    """Raise UnsupportedFeature listing everything of ``ir`` the MuJoCo emitter cannot write."""
    problems = []
    for f in ir.forces:
        if isinstance(f, FrictionSpec):
            problems.append(f"{f.name}: sliding cuffs (friction on '{f.coordinate}')")
        elif isinstance(f, ContactForceSpec):
            problems.append(f"{f.name}: contact (contact cuffs or the plate_contact foot)")
        elif isinstance(f, BushingSpec) and f.expressions:
            problems.append(f"{f.name}: custom bushing expressions {sorted(f.expressions)}")
        elif isinstance(f, BushingSpec) and f.model not in ("linear", "nonlinear"):
            problems.append(f"{f.name}: bushing model {f.model!r}")
    for g in ir.contact_geometry:
        problems.append(f"{g.name}: contact geometry ({type(g).__name__})")
    for e in ir.human_edits:
        problems.append(f"{e.force}: contact retargeting (plate_contact foot)")
    problems = list(dict.fromkeys(problems))
    if problems:
        raise UnsupportedFeature(
            "The MuJoCo backend supports the linear, nonlinear (cubic) and ring cuff models, bushing or weld "
            "belt/foot bindings, and no contact. Not supported here:\n  - " + "\n  - ".join(problems) +
            "\nUse the OpenSim backend for these, or change the coupling models in the config.")


def _full_inertia(I):
    I = np.asarray(I, float)
    return [I[0, 0], I[1, 1], I[2, 2], I[0, 1], I[0, 2], I[1, 2]]


def _joint_desc(js):
    """IR JointSpec -> the joint description used by human.joint_layout (child frame = body frame)."""
    axes = []
    for i, a in enumerate(js.axes):
        if a is None:
            continue
        kind = "rotation" if i < 3 else "translation"
        axes.append({"kind": kind, "axis": [float(x) for x in a.axis],
                     **({"coordinate": a.coordinate} if a.coordinate else {"constant": 0.0})})
    return {"name": js.name, "parent_frame": {"pos": np.asarray(js.pos, float),
                                              "R": np.eye(3) if js.R is None else np.asarray(js.R, float)},
            "child_frame": {"pos": np.zeros(3), "R": np.eye(3)}, "axes": axes}


def bushing_q(R1, p1, R2, p2):
    """Joint values [tx, ty, tz, rx, ry, rz] of a bushing body that takes frame1 (R1, p1) to frame2."""
    R = R1.T @ R2
    return np.concatenate([R1.T @ (p2 - p1), body_xyz_angles(R)])


class MuJoCoEmitter:
    def __init__(self, human, ir, options=None):
        self.human, self.ir, self.spec = human, ir, human.spec
        self.opt = dict(MUJOCO_DEFAULTS, **(options or {}))
        self.bodies = {}            # exo body name -> MjsBody
        self.frames = {}            # (body, frame name) -> (R, pos) in the body
        self.dofs = {}              # exo coordinate -> DofSpec
        self.bushings = {}          # coupling name -> {"body", "joints", "frame2", "merged"}
        self.sites = set()

    # ------------------------------------------------------------ lookups
    def body(self, name):
        if name == GROUND:
            return self.spec.worldbody
        return self.bodies[name] if name in self.bodies else self.human.bodies[name]

    def frame_pose(self, ref):
        if ref.frame is None:
            return np.eye(3), np.zeros(3)
        return self.frames[(ref.body, ref.frame)]

    def site(self, ref):
        """Name of a site at ``ref`` (created at the body origin when ``ref`` is a body)."""
        if ref.frame is not None:
            return ref.frame
        name = f"{ref.body}_origin"
        if name not in self.sites:
            self.body(ref.body).add_site(name=name, group=GROUP_FRAME, size=[0.006, 0, 0])
            self.sites.add(name)
        return name

    # ------------------------------------------------------------- emit
    def emit(self):
        ir, sp = self.ir, self.spec
        check_supported(ir)
        sp.option.timestep = float(self.opt["timestep"])
        sp.option.integrator = INTEGRATORS[self.opt["integrator"]]
        self._foot_contacts()
        inertial = {b.name: b for b in ir.bodies}
        merged = self._merged_rings()
        for js in ir.joints:  # every exo body is the child of exactly one joint, parents first
            self._joint(js, inertial[js.child], merged.get(js.child))
        for a in ir.attachments:
            self._attachment(a)
        for f in ir.forces:
            self._force(f, merged)
        for c in ir.constraints:
            self._weld(c.name, self.site(c.frame1), self.site(c.frame2))
        self._keyframe()
        return sp

    def _foot_contacts(self):
        """Human contact spheres and floor: MuJoCo soft contacts with the configured solref/solimp.
        The OpenSim Hunt-Crossley stiffness/dissipation cannot be carried over (MuJoCo contact
        stiffness is per unit effective mass); the friction is the OpenSim static friction."""
        d = self.human.desc
        names = [s["name"] for s in d.get("contact_spheres", [])] + ([d["floor"]["name"]] if d.get("floor") else [])
        imp = list(self.opt["foot_contact_solimp"])
        imp += [0.5, 2.0][len(imp) - 3:]  # MuJoCo's midpoint and power when only [dmin, dmax, width]
        mu = min((s.get("static_friction", 1.0) for s in d.get("contact_spheres", [])), default=1.0)
        for g in self.spec.geoms:
            if g.name in names:
                g.solref, g.solimp = list(self.opt["foot_contact_solref"]), imp
                if d.get("floor") and g.name == d["floor"]["name"]:  # MuJoCo takes the max of the pair
                    g.friction = [mu, g.friction[1], g.friction[2]]

    def _merged_rings(self):
        """{ring body: tissue BushingSpec} for bushings whose frame2 is a body whose joint starts at
        frame1 with 6 coordinates: the ring body takes the bushing joints instead (one body, same physics)."""
        out = {}
        joints = {j.child: j for j in self.ir.joints}
        frames = {(a.body, a.name): a for a in self.ir.attachments if isinstance(a, FrameSpec)}
        for f in self.ir.forces:
            if not isinstance(f, BushingSpec) or f.frame2.frame is not None or f.frame1.frame is None:
                continue
            j, fr = joints.get(f.frame2.body), frames.get((f.frame1.body, f.frame1.frame))
            if j is None or fr is None or j.kind != "custom" or j.parent != f.frame1.body:
                continue
            if len(j.dofs) == 6 and np.allclose(j.pos, fr.pos) and \
                    np.allclose(np.eye(3) if j.R is None else j.R, np.eye(3) if fr.R is None else fr.R):
                out[f.frame2.body] = f
        return out

    def _body(self, parent, name, R, p, spec):
        body = parent.add_body(name=name, pos=p, quat=quat(R))
        body.mass, body.ipos, body.explicitinertial = float(spec.mass), np.asarray(spec.com, float), True
        body.fullinertia = _full_inertia(spec.inertia)
        self.bodies[name] = body
        return body

    def _joint(self, js, b, tissue):
        parent = self.body(js.parent)
        if js.kind == "weld":
            R = np.eye(3) if js.R is None else np.asarray(js.R, float)
            p = np.asarray(js.pos, float)
            if js.parent == GROUND:
                R, p = W_R_G @ R, W_R_G @ p
            self._body(parent, b.name, R, p, b)
            return
        if tissue is not None:  # ring body: its joint is the tissue bushing
            R1, p1 = self.frames_of(tissue.frame1)
            body = self._body(parent, b.name, R1, p1, b)
            self._bushing_joints(body, tissue)
            self.bushings[tissue.name] = {"body": b.name, "frame2": None, "merged": True}
            return
        R0, p0, joints = joint_layout(_joint_desc(js))
        if js.parent == GROUND:
            R0, p0 = W_R_G @ R0, W_R_G @ p0
        body = self._body(parent, b.name, R0, p0, b)
        dofs = {d.name: d for d in js.dofs}
        for jt in joints:
            if "coordinate" not in jt:
                continue
            d = dofs[jt["coordinate"]]
            kind = mujoco.mjtJoint.mjJNT_SLIDE if jt["type"] == "slide" else mujoco.mjtJoint.mjJNT_HINGE
            mj = body.add_joint(name=jt["name"], type=kind, axis=jt["axis"], pos=jt["pos"], range=list(d.range),
                                limited=mujoco.mjtLimited.mjLIMITED_TRUE if d.clamped else
                                mujoco.mjtLimited.mjLIMITED_FALSE)
            self.dofs[d.name] = (d, mj)

    def frames_of(self, ref):
        """(R, p) of a frame in its body's parent-independent terms: the FrameSpec pose in its body."""
        a = next(x for x in self.ir.attachments if isinstance(x, FrameSpec) and
                 (x.body, x.name) == (ref.body, ref.frame))
        return (np.eye(3) if a.R is None else np.asarray(a.R, float)), np.asarray(a.pos, float)

    def _attachment(self, a):
        body = self.body(a.body)
        if isinstance(a, FrameSpec):
            R = np.eye(3) if a.R is None else np.asarray(a.R, float)
            body.add_site(name=a.name, pos=np.asarray(a.pos, float), quat=quat(R), group=GROUP_FRAME,
                          size=[0.006, 0, 0])
            self.frames[(a.body, a.name)] = (R, np.asarray(a.pos, float))
            self.sites.add(a.name)
            return
        assert isinstance(a, GeomSpec), a
        R = np.eye(3) if a.R is None else np.asarray(a.R, float)
        p = np.zeros(3) if a.pos is None else np.asarray(a.pos, float)
        kw = {}
        if a.shape == "cylinder":  # OpenSim cylinders are along Y, MuJoCo's along Z
            R = R @ np.array([[1.0, 0, 0], [0, 0, 1.0], [0, -1.0, 0]])
            kw = {"type": mujoco.mjtGeom.mjGEOM_CYLINDER, "size": [a.size[0], a.size[1], 0]}
        elif a.shape == "brick":
            kw = {"type": mujoco.mjtGeom.mjGEOM_BOX, "size": list(a.size)}
        else:
            kw = {"type": mujoco.mjtGeom.mjGEOM_ELLIPSOID, "size": list(a.size)}
        body.add_geom(name=f"{a.body}_{a.name}", pos=p, quat=quat(R), contype=0, conaffinity=0, group=GROUP_EXO,
                      rgba=[*a.color, a.opacity], mass=0, **kw)

    # ------------------------------------------------------------ forces
    def _force(self, f, merged):
        sp = self.spec
        if isinstance(f, ActuatorSpec):
            sp.add_actuator(name=f.name, target=f.coordinate, trntype=mujoco.mjtTrn.mjTRN_JOINT,
                            gear=[f.optimal_force, 0, 0, 0, 0, 0], ctrlrange=[-1.0, 1.0],
                            ctrllimited=mujoco.mjtLimited.mjLIMITED_TRUE)
        elif isinstance(f, SpringSpec):
            mj = self.dofs[f.coordinate][1]
            mj.stiffness = [f.stiffness, 0, 0]
            mj.damping = [f.damping, 0, 0]
            mj.springref = f.rest
        elif isinstance(f, LimitForceSpec):
            t = sp.add_tendon(name=f.name)
            t.wrap_joint(f.coordinate, 1.0)
            t.stiffness = [f.stiffness * 180.0 / np.pi, 0, 0]  # N.m/deg -> N.m/rad
            t.springlength = [np.radians(f.lower_deg), np.radians(f.upper_deg)]
        elif isinstance(f, BushingSpec):
            if f.frame2.body in merged and merged[f.frame2.body] is f:
                return  # tissue bushing of a ring: already the ring body's joints
            R1, p1 = self.frame_pose(f.frame1)
            m, com, inertia = self._take_mass(f.frame2)
            body = self.body(f.frame1.body).add_body(name=f"{f.name}{BUSHING_SUFFIX}", pos=p1, quat=quat(R1))
            body.mass, body.ipos, body.fullinertia, body.explicitinertial = m, com, inertia, True
            self._bushing_joints(body, f, armature=float(self.opt["bushing_armature"]))
            site = f"{f.name}{BUSHING_SUFFIX}"
            body.add_site(name=site, group=GROUP_FRAME, size=[0.006, 0, 0])
            self._weld(f"{f.name}_link", site, self.site(f.frame2))
            self.bushings[f.name] = {"body": body.name, "frame2": self.site(f.frame2), "merged": False}
        else:  # check_supported() already refused the rest
            raise TypeError(f"no MuJoCo element for {type(f).__name__}")

    def _take_mass(self, ref):
        """Mass, centre of mass and inertia of a bushing body, taken from the exo body it is welded to.

        A massless body on 6 stiff springs cannot be integrated (MuJoCo's spring forces are
        explicit), so the bushing body gets a slice of the exo body: a fraction
        alpha = bushing_body_mass / exo mass (at most 1/4) of its mass and inertia, with the same
        centre of mass, expressed in the bushing body frame (= frame2 while the weld holds). The
        exo body keeps (1 - alpha): together they are exactly the original exo body."""
        exo = self.bodies[ref.body]
        R2, p2 = self.frame_pose(ref)
        m_e, c_e = float(exo.mass), np.asarray(exo.ipos, float)
        alpha = min(float(self.opt["bushing_body_mass"]) / m_e, 0.25)
        fi = exo.fullinertia
        I_e = np.array([[fi[0], fi[3], fi[4]], [fi[3], fi[1], fi[5]], [fi[4], fi[5], fi[2]]])
        exo.mass, exo.fullinertia = (1 - alpha) * m_e, _full_inertia((1 - alpha) * I_e)
        return alpha * m_e, R2.T @ (c_e - p2), _full_inertia(R2.T @ (alpha * I_e) @ R2)

    def _bushing_joints(self, body, f, armature=0.0):
        k = list(f.stiffness_translational) + list(f.stiffness_rotational)
        k3 = list(f.stiffness_cubic) + [0.0, 0.0, 0.0]
        c = list(f.damping_translational) + list(f.damping_rotational)
        for i, sfx in enumerate(BUSHING_DOFS):
            kind = mujoco.mjtJoint.mjJNT_SLIDE if i < 3 else mujoco.mjtJoint.mjJNT_HINGE
            axis = np.eye(3)[i % 3]
            body.add_joint(name=f"{f.name}_{sfx}", type=kind, axis=axis, limited=mujoco.mjtLimited.mjLIMITED_FALSE,
                           stiffness=[float(k[i]), 0.0, float(k3[i]) if f.model == "nonlinear" else 0.0],
                           damping=[float(c[i]), 0.0, 0.0], armature=armature if i >= 3 else 0.0)

    def _weld(self, name, site1, site2):
        eq = self.spec.add_equality(type=mujoco.mjtEq.mjEQ_WELD, objtype=mujoco.mjtObj.mjOBJ_SITE,
                                    name=name, name1=site1, name2=site2)
        eq.solref = list(self.opt["weld_solref"])
        eq.solimp = list(self.opt["weld_solimp"]) + [0.5, 2.0][: 5 - len(self.opt["weld_solimp"])]

    def _keyframe(self):
        """Keyframe 'default': human and exo default coordinates, bushing joints at their deflection."""
        model = self.spec.compile()
        data = mujoco.MjData(model)
        self.human.human_qpos(model, data.qpos, self.human.default_coordinates())
        for name, (d, _) in self.dofs.items():
            if d.default is not None:
                data.qpos[model.jnt_qposadr[model.joint(name).id]] = d.default
        set_bushing_q(model, data, self.bushings)
        self.spec.add_key(name="default", qpos=data.qpos.copy())


def bushing_joint_ids(model, name):
    return [model.joint(f"{name}_{s}").id for s in BUSHING_DOFS]


def set_bushing_q(model, data, bushings):
    """Put every (non-ring) bushing body where its weld wants it: q = deflection frame1 -> frame2."""
    mujoco.mj_kinematics(model, data)
    for name, b in bushings.items():
        if b["merged"]:
            continue
        bid = model.body(b["body"]).id
        parent = model.body_parentid[bid]
        Rp, pp = data.xmat[parent].reshape(3, 3), data.xpos[parent]
        R0 = np.zeros(9)
        mujoco.mju_quat2Mat(R0, model.body_quat[bid])
        R1, p1 = Rp @ R0.reshape(3, 3), pp + Rp @ model.body_pos[bid]
        s2 = model.site(b["frame2"]).id
        q = bushing_q(R1, p1, data.site_xmat[s2].reshape(3, 3), data.site_xpos[s2])
        for jid, v in zip(bushing_joint_ids(model, name), q):
            data.qpos[model.jnt_qposadr[jid]] = v
    mujoco.mj_kinematics(model, data)
    return data
