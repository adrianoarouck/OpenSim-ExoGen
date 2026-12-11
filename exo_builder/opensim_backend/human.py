"""OpenSim human adapter: snapshot of a human .osim for the layout, and body-size scaling."""
import opensim as osim  # before numpy (see exo_builder/__init__.py)
import numpy as np

from ..config import fill_side
from ..geometry import unit
from ..ir import ContactForceInfo, ContactSphereInfo, HumanSnapshot
from ..landmarks import Landmarks, reference_size
from .geometry import to_np, transform_np

CONTACT_FORCE_PARAMS = ("stiffness", "dissipation", "static_friction", "dynamic_friction", "viscous_friction",
                        "transition_velocity", "constant_contact_force", "hertz_smoothing",
                        "hunt_crossley_smoothing")


def _coordinate_axis(coord, state):
    """Ground direction about which a positive coordinate rotates at ``state``."""
    if coord.getMotionType() != 1:
        return None
    joint = coord.getJoint()
    R_parent, _ = transform_np(joint.getParentFrame(), state)
    custom = osim.CustomJoint.safeDownCast(joint)
    if custom is None:
        # Pin-like joints rotate about Z of the joint frames.
        return unit(R_parent[:, 2]) if joint.numCoordinates() == 1 else None
    st = custom.getSpatialTransform()
    best, best_slope = None, 0.0
    for i in range(3):  # rotation axes only
        ta = st.getTransformAxis(i)
        names = ta.getCoordinateNamesInArray()
        if coord.getName() not in [names.get(k) for k in range(names.getSize())]:
            continue
        f, h = ta.get_function(), 1e-3
        slope = (f.calcValue(osim.Vector(1, h)) - f.calcValue(osim.Vector(1, -h))) / (2 * h)
        if abs(slope) > abs(best_slope):
            best, best_slope = ta, slope
    if best is None:
        return None
    return unit(R_parent @ to_np(best.getAxis()) * np.sign(best_slope))


def snapshot_human(model, state=None):
    """:class:`~exo_builder.ir.HumanSnapshot` of ``model`` at its default pose (calls initSystem
    unless a ``state`` is given). Take it before adding anything to the model."""
    state = state if state is not None else model.initSystem()
    spheres = []
    cgs = model.getContactGeometrySet()
    for i in range(cgs.getSize()):
        sphere = osim.ContactSphere.safeDownCast(cgs.get(i))
        if sphere is None:
            continue
        R, p = transform_np(sphere.getFrame(), state)
        spheres.append(ContactSphereInfo(sphere.getName(), sphere.getFrame().getName(),
                                         p + R @ to_np(sphere.get_location()), sphere.getRadius()))
    forces = []
    fs = model.getForceSet()
    for i in range(fs.getSize()):
        f = osim.SmoothSphereHalfSpaceForce.safeDownCast(fs.get(i))
        if f is None:
            continue
        forces.append(ContactForceInfo(
            f.getName(), f.getSocket("sphere").getConnecteePath().split("/")[-1],
            f.getSocket("half_space").getConnecteePath().split("/")[-1],
            {p: getattr(f, f"get_{p}")() for p in CONTACT_FORCE_PARAMS}))
    return HumanSnapshot(
        body_pose={b.getName(): transform_np(b, state) for b in model.getBodySet()},
        body_mass={b.getName(): b.getMass() for b in model.getBodySet()},
        joint_center={j.getName(): transform_np(j.getChildFrame(), state)[1] for j in model.getJointSet()},
        coordinate_axis={c.getName(): _coordinate_axis(c, state) for c in model.getCoordinateSet()},
        markers={mk.getName(): to_np(mk.getLocationInGround(state)) for mk in model.getMarkerSet()},
        contact_geometry=[cgs.get(i).getName() for i in range(cgs.getSize())],
        contact_spheres=spheres, contact_forces=forces)


class HumanLandmarks(Landmarks):
    """:class:`~exo_builder.landmarks.Landmarks` of an OpenSim model (keeps ``model``;
    ``body()`` returns the OpenSim Body)."""

    def __init__(self, model, cfg, state=None):
        self.model = model
        super().__init__(snapshot_human(model, state), cfg)

    def body(self, name):
        return self.model.getBodySet().get(self.body_name(name))


def scale_human(model, cfg):
    """Scale the human to ``cfg['human']['size']`` (height, hip_width, mass; None = keep).

    Every body is scaled by height/reference along its Y axis (along the segments in
    Rajagopal-type models) and by hip_width/reference along X and Z (girth); the feet
    use the height factor for their length (X) too. Masses keep their distribution and
    add up to ``mass``. The pelvis translation defaults are scaled with the height so
    the feet stay at the same level. Returns {"reference", "size", "factors"}.
    """
    L = HumanLandmarks(model, cfg)
    ref = reference_size(L, cfg)
    want = cfg["human"].get("size") or {}
    size = {k: float(want[k]) if want.get(k) is not None else ref[k] for k in ref}
    s_h, s_w = size["height"] / ref["height"], size["hip_width"] / ref["hip_width"]
    out = {"reference": ref, "size": size, "factors": {"height": s_h, "width": s_w}}
    if abs(s_h - 1) < 1e-9 and abs(s_w - 1) < 1e-9 and abs(size["mass"] - ref["mass"]) < 1e-9:
        return out
    feet = {fill_side(cfg["human"]["bodies"][k], s) for k in ("foot", "toes") if cfg["human"]["bodies"].get(k)
            for s in ("r", "l")}
    scales = osim.ScaleSet()
    for b in model.getBodySet():
        sc = osim.Scale()
        sc.setSegmentName(b.getName())
        sc.setScaleFactors(osim.Vec3(s_h if b.getName() in feet else s_w, s_h, s_w))
        sc.setApply(True)
        scales.cloneAndAppend(sc)
    state = model.initSystem()
    model.scale(state, scales, True, size["mass"])
    pelvis = L.body(cfg["human"]["pelvis"])
    for j in model.getJointSet():
        if j.getChildFrame().findBaseFrame().getName() != pelvis.getName():
            continue
        for i in range(j.numCoordinates()):
            c = j.upd_coordinates(i)
            if c.getMotionType() == 2:  # translational
                c.setDefaultValue(c.getDefaultValue() * s_h)
    return out
