"""OpenSim's compliant contact law, sampled (used to place preloaded pads and by the fit)."""
import functools

import opensim as osim  # before numpy (see exo_builder/__init__.py)
import numpy as np


@functools.lru_cache(maxsize=64)
def contact_curve(stiffness, radius):
    """(depth, force, energy) of a SmoothSphereHalfSpaceForce with default smoothing.

    Sampled on a one-sphere probe model, so it matches OpenSim's force law exactly
    (Hertz + smoothing); depths from -radius/2 (no contact) to radius. ``energy`` is
    the integral of the force, used by kinematics.py to fit the exo pose.
    """
    m = osim.Model()
    m.setGravity(osim.Vec3(0))
    b = osim.Body("b", 1.0, osim.Vec3(0), osim.Inertia(1.0))
    m.addBody(b)
    m.addJoint(osim.SliderJoint("j", m.getGround(), osim.Vec3(0), osim.Vec3(0, 0, np.pi / 2),
                                b, osim.Vec3(0), osim.Vec3(0, 0, np.pi / 2)))  # slides along Y
    sph = osim.ContactSphere(radius, osim.Vec3(0), b, "s")
    hs = osim.ContactHalfSpace(osim.Vec3(0), osim.Vec3(0, 0, -np.pi / 2), m.getGround(), "h")
    m.addContactGeometry(sph)
    m.addContactGeometry(hs)
    f = osim.SmoothSphereHalfSpaceForce("f", sph, hs)
    f.set_stiffness(stiffness)
    f.set_dissipation(0.0)
    m.addForce(f)
    s = m.initSystem()
    q = m.getCoordinateSet().get(0)
    depth = np.concatenate([np.linspace(-radius / 2, 0, 50, endpoint=False),
                            np.geomspace(radius * 1e-4, radius, 400)])
    force = []
    for d in depth:
        q.setValue(s, radius - d)
        m.realizeDynamics(s)
        force.append(f.getRecordValues(s).get(1))
    force = np.maximum.accumulate(np.array(force))
    energy = np.concatenate([[0.0], np.cumsum(0.5 * (force[1:] + force[:-1]) * np.diff(depth))])
    return depth, force, energy


def contact_depth(stiffness, radius, force):
    """Indentation at which a pad of this stiffness and radius pushes with ``force``."""
    d, F, _ = contact_curve(stiffness, radius)
    if F[-1] < force:
        raise ValueError(f"contact: preload {force} N needs more than the pad radius of indentation; "
                         f"raise the stiffness or the pad radius")
    return float(np.interp(force, F, d))
