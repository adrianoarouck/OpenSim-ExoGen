"""numpy <-> OpenSim helpers.

Everything here was checked against OpenSim 4.5 and 4.6 (see
tests/test_api_contract.py); prefer these helpers over ad-hoc conversions.
"""
import opensim as osim  # before numpy (see exo_builder/__init__.py)
import numpy as np

from ..geometry import body_xyz_angles


def vec3(v):
    return osim.Vec3(float(v[0]), float(v[1]), float(v[2]))


def to_np(v):
    """Vec3 / Vec6 / Vector -> 1D numpy array."""
    n = v.size() if hasattr(v, "size") else 3
    return np.array([v.get(i) for i in range(n)])


def rot_to_np(R):
    return np.array([[R.get(i, j) for j in range(3)] for i in range(3)])


def transform_np(frame, state):
    """(R, p) of a frame in ground as numpy arrays."""
    T = frame.getTransformInGround(state)
    return rot_to_np(T.R()), to_np(T.p())


def offset_frame(name, parent, p_local, R_local=None):
    """PhysicalOffsetFrame on ``parent`` (not yet added to anything)."""
    frame = osim.PhysicalOffsetFrame()
    frame.setName(name)
    frame.setParentFrame(parent)
    frame.set_translation(vec3(p_local))
    if R_local is not None:
        frame.set_orientation(vec3(body_xyz_angles(R_local)))
    return frame


def osim_inertia(I):
    return osim.Inertia(float(I[0, 0]), float(I[1, 1]), float(I[2, 2]),
                        float(I[0, 1]), float(I[0, 2]), float(I[1, 2]))
