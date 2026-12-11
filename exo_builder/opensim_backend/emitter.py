"""OpenSim emitter: write an :class:`~exo_builder.ir.ExoIR` into a human OpenSim model.

Element mapping:

    BodySpec          -> Body                  FrameSpec / GeomSpec -> PhysicalOffsetFrame (+ Geometry)
    JointSpec weld    -> WeldJoint             JointSpec custom     -> CustomJoint (LinearFunction axes)
    ActuatorSpec      -> CoordinateActuator    SpringSpec           -> SpringGeneralizedForce
    LimitForceSpec    -> CoordinateLimitForce  FrictionSpec         -> ExpressionBasedCoordinateForce
    BushingSpec       -> BushingForce (linear) / ExpressionBasedBushingForce (nonlinear)
    WeldSpec          -> WeldConstraint        HalfSpaceSpec / SphereSpec -> ContactHalfSpace / ContactSphere
    ContactForceSpec  -> SmoothSphereHalfSpaceForce
    RetargetContact   -> reconnects the half_space socket of an existing human force

Each list of the IR is written in order, so the same IR always gives the same file.
"""
from collections import Counter

import opensim as osim  # before numpy (see exo_builder/__init__.py)
import numpy as np

from ..geometry import body_xyz_angles, unit
from ..ir import (GROUND, ActuatorSpec, BushingSpec, ContactForceSpec, FrameSpec, FrictionSpec, GeomSpec,
                  HalfSpaceSpec, LimitForceSpec, SphereSpec, SpringSpec)
from .contact import contact_depth
from .geometry import offset_frame, osim_inertia, vec3

SHAPES = {
    "cylinder": lambda s: osim.Cylinder(s[0], s[1]),
    "brick": lambda s: osim.Brick(vec3(s)),
    "ellipsoid": lambda s: osim.Ellipsoid(s[0], s[1], s[2]),
}


def _angles(R):
    return osim.Vec3(0) if R is None else vec3(body_xyz_angles(R))


def half_space_orientation(normal):
    """Orientation (body-fixed X-Y-Z angles) of a ContactHalfSpace whose outward normal is
    ``normal``: its frame's X axis must point into the solid; rotations about Z then Y."""
    m = -unit(normal)
    c = np.arcsin(np.clip(m[1], -1.0, 1.0))
    b = np.arctan2(-m[2], m[0]) if abs(np.cos(c)) > 1e-9 else 0.0
    return osim.Vec3(0.0, float(b), float(c))


class OpenSimEmitter:
    def __init__(self, model, ir):
        self.model, self.ir = model, ir
        self.bodies = {}            # exo bodies created here
        self.frames = {}            # (body, frame name) -> PhysicalOffsetFrame
        self.contact = {}           # contact geometry created here
        self.pad_depth = {}         # sphere name -> indentation at the preload

    # ------------------------------------------------------------ lookups
    def body(self, name):
        if name == GROUND:
            return self.model.getGround()
        if name in self.bodies:
            return self.bodies[name]
        return self.model.getBodySet().get(name)

    def frame(self, ref):
        return self.body(ref.body) if ref.frame is None else self.frames[(ref.body, ref.frame)]

    def contact_geometry(self, name, cls):
        if name in self.contact:
            return self.contact[name]
        return getattr(osim, cls).safeDownCast(self.model.getContactGeometrySet().get(name))  # owned by the model

    # ------------------------------------------------------------- emit
    def emit(self):
        m, ir = self.model, self.ir
        for b in ir.bodies:
            body = osim.Body(b.name, b.mass, vec3(b.com), osim_inertia(b.inertia))
            m.addBody(body)
            self.bodies[b.name] = body
        for a in ir.attachments:
            self._attachment(a)
        for j in ir.joints:
            self._joint(j)
        for g in ir.contact_geometry:
            self._contact_geometry(g)
        for f in ir.forces:
            m.addForce(self._force(f))
        for c in ir.constraints:
            wc = osim.WeldConstraint()
            wc.setName(c.name)
            wc.connectSocket_frame1(self.frame(c.frame1))
            wc.connectSocket_frame2(self.frame(c.frame2))
            m.addConstraint(wc)
        for e in ir.human_edits:
            f = osim.SmoothSphereHalfSpaceForce.safeDownCast(m.getForceSet().get(e.force))
            f.connectSocket_half_space(self.contact_geometry(e.half_space, "ContactHalfSpace"))
        m.finalizeConnections()
        check_unique_names(m)
        return m

    def _attachment(self, a):
        body = self.body(a.body)
        if isinstance(a, FrameSpec):
            frame = offset_frame(a.name, body, a.pos, a.R)
            body.addComponent(frame)
            self.frames[(a.body, a.name)] = frame
            return
        assert isinstance(a, GeomSpec), a
        shape = SHAPES[a.shape](a.size)
        shape.setColor(vec3(a.color))
        shape.setOpacity(float(a.opacity))
        if a.pos is None:
            body.attachGeometry(shape)
            return
        frame = offset_frame(a.frame_name, body, a.pos, a.R)
        body.addComponent(frame)
        frame.attachGeometry(shape)

    def _joint(self, js):
        parent, child = self.body(js.parent), self.body(js.child)
        if js.kind == "weld":
            j = osim.WeldJoint(js.name, parent, vec3(js.pos), _angles(js.R), child, osim.Vec3(0), osim.Vec3(0))
            self.model.addJoint(j)
            return j
        assert js.kind == "custom", js.kind
        st = osim.SpatialTransform()
        for i, axis in enumerate(js.axes):
            if axis is None:
                continue
            ta = st.getTransformAxis(i)
            ta.setAxis(vec3(axis.axis))
            if axis.coordinate is not None:
                ta.set_coordinates(0, axis.coordinate)
                ta.set_function(osim.LinearFunction(1, 0))
        j = osim.CustomJoint(js.name, parent, vec3(js.pos), _angles(js.R), child, osim.Vec3(0), osim.Vec3(0), st)
        self.model.addJoint(j)  # CustomJoint coordinates only exist after addJoint()
        dofs = {d.name: d for d in js.dofs}
        for k in range(j.numCoordinates()):
            c = j.upd_coordinates(k)
            d = dofs[c.getName()]
            c.set_range(0, d.range[0])
            c.set_range(1, d.range[1])
            if d.default is not None:
                c.setDefaultValue(d.default)
            c.setDefaultClamped(d.clamped)
        return j

    def _contact_geometry(self, g):
        body = self.body(g.body)
        if isinstance(g, HalfSpaceSpec):
            orientation = _angles(g.R) if g.normal is None else half_space_orientation(g.normal)
            geom = osim.ContactHalfSpace(vec3(g.pos), orientation, body, g.name)
        else:
            assert isinstance(g, SphereSpec), g
            pos = g.pos
            if g.preload is not None:
                p = g.preload
                depth = contact_depth(p.stiffness, g.radius, p.force)
                R_e, p_e = self.ir.pose(g.body)
                pos = R_e.T @ (p.surface + (g.radius - depth) * p.normal - p_e)
                self.pad_depth[g.name] = depth
            geom = osim.ContactSphere(g.radius, vec3(pos), body, g.name)
        self.model.addContactGeometry(geom)
        self.contact[g.name] = geom

    def _force(self, f):
        if isinstance(f, ActuatorSpec):
            act = osim.CoordinateActuator(f.coordinate)
            act.setName(f.name)
            act.setOptimalForce(f.optimal_force)
            act.setMinControl(-1.0)
            act.setMaxControl(1.0)
            return act
        if isinstance(f, SpringSpec):
            spring = osim.SpringGeneralizedForce(f.coordinate)
            spring.setName(f.name)
            spring.setStiffness(f.stiffness)
            spring.setViscosity(f.damping)
            spring.setRestLength(f.rest)
            return spring
        if isinstance(f, LimitForceSpec):  # CoordinateLimitForce works in degrees for rotations
            clf = osim.CoordinateLimitForce(f.coordinate, f.upper_deg, f.stiffness, f.lower_deg, f.stiffness,
                                            f.damping, f.transition_deg)
            clf.setName(f.name)
            return clf
        if isinstance(f, FrictionSpec):
            ecf = osim.ExpressionBasedCoordinateForce(
                f.coordinate, f"-{f.peak!r}*tanh(qdot/{f.transition_velocity!r}) - {f.viscous!r}*qdot")
            ecf.setName(f.name)
            return ecf
        if isinstance(f, BushingSpec):
            return self._bushing(f)
        if isinstance(f, ContactForceSpec):
            sshsf = osim.SmoothSphereHalfSpaceForce(f.name, self.contact_geometry(f.sphere, "ContactSphere"),
                                                    self.contact_geometry(f.half_space, "ContactHalfSpace"))
            for k, v in f.params.items():
                getattr(sshsf, f"set_{k}")(v)
            return sshsf
        raise TypeError(f"no OpenSim element for {type(f).__name__}")

    def _bushing(self, b):
        f1, f2 = self.frame(b.frame1), self.frame(b.frame2)
        if b.model == "linear":
            return osim.BushingForce(b.name, f1, f2, vec3(b.stiffness_translational), vec3(b.stiffness_rotational),
                                     vec3(b.damping_translational), vec3(b.damping_rotational))
        f = osim.ExpressionBasedBushingForce(b.name, f1, f2)
        for k1, k3, key, var in zip(b.stiffness_translational, b.stiffness_cubic, ("Fx", "Fy", "Fz"),
                                    ("delta_x", "delta_y", "delta_z")):
            getattr(f, f"set{key}Expression")(f"{k1}*{var}" + (f" + {k3}*{var}^3" if k3 else ""))
        for k, key, var in zip(b.stiffness_rotational, ("Mx", "My", "Mz"), ("theta_x", "theta_y", "theta_z")):
            getattr(f, f"set{key}Expression")(f"{k}*{var}")
        for key, expr in b.expressions.items():
            getattr(f, f"set{key}Expression")(expr)
        f.set_translational_damping(vec3(b.damping_translational))
        f.set_rotational_damping(vec3(b.damping_rotational))
        return f


def emit(ir, model):
    """Add the exo of ``ir`` to ``model`` (the OpenSim human it was laid out on). Fills the pad
    indentations in ``ir.info`` (they follow OpenSim's contact law) and returns the model."""
    em = OpenSimEmitter(model, ir)
    em.emit()
    for c in ir.info.get("contacts", []):
        for pad in c.get("pads", []):
            pad["depth"] = float(em.pad_depth[f"{pad['name']}_sphere"])
    return model


def check_unique_names(m):
    groups = {
        "coordinate": [c.getName() for c in m.getCoordinateSet()],
        "body": [b.getName() for b in m.getBodySet()],
        "joint": [j.getName() for j in m.getJointSet()],
        "force": [f.getName() for f in m.getForceSet()],
        "constraint": [c.getName() for c in m.getConstraintSet()],
        "contact geometry": [g.getName() for g in m.getContactGeometrySet()],
    }
    # OpenSim accepts duplicate names silently (e.g. the legacy q_rz/q_ry), so check here.
    dups = {k: [n for n, c in Counter(v).items() if c > 1] for k, v in groups.items()}
    dups = {k: v for k, v in dups.items() if v}
    if dups:
        raise RuntimeError(f"duplicate component names: {dups}")
