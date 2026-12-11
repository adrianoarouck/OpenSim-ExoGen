"""Rotations, frames and rigid-body mass properties (numpy only, no simulator imports).

The numpy <-> OpenSim helpers (vec3, to_np, rot_to_np, transform_np,
offset_frame, osim_inertia) live in opensim_backend/geometry.py and are still
importable from here.
"""
import numpy as np

_OPENSIM_HELPERS = ("vec3", "to_np", "rot_to_np", "transform_np", "offset_frame", "osim_inertia")


def __getattr__(name):  # backwards compatible: exo_builder.geometry.vec3 etc.
    if name in _OPENSIM_HELPERS:
        from .opensim_backend import geometry
        return getattr(geometry, name)
    raise AttributeError(f"module {__name__!r} has no attribute {name!r}")


def body_xyz_angles(R):
    """Body-fixed X-Y-Z Euler angles (OpenSim 'orientation' properties) of a rotation matrix."""
    R = np.asarray(R)
    b = np.arcsin(np.clip(R[0, 2], -1.0, 1.0))
    if abs(np.cos(b)) > 1e-9:
        a = np.arctan2(-R[1, 2], R[2, 2])
        c = np.arctan2(-R[0, 1], R[0, 0])
    else:  # gimbal lock: put everything in a
        a = np.arctan2(R[2, 1], R[1, 1])
        c = 0.0
    return np.array([a, b, c])


def rot_from_xyz(angles):
    a, b, c = angles
    ca, sa, cb, sb, cc, sc = np.cos(a), np.sin(a), np.cos(b), np.sin(b), np.cos(c), np.sin(c)
    Rx = np.array([[1, 0, 0], [0, ca, -sa], [0, sa, ca]])
    Ry = np.array([[cb, 0, sb], [0, 1, 0], [-sb, 0, cb]])
    Rz = np.array([[cc, -sc, 0], [sc, cc, 0], [0, 0, 1]])
    return Rx @ Ry @ Rz


def unit(v):
    v = np.asarray(v, dtype=float)
    n = np.linalg.norm(v)
    if n < 1e-12:
        raise ValueError("cannot normalise a zero vector")
    return v / n


def frame_from_y(y_axis, x_hint):
    """Right-handed rotation whose Y column is ``y_axis`` and X is as close as possible to ``x_hint``."""
    y = unit(y_axis)
    x = np.asarray(x_hint, dtype=float) - np.dot(x_hint, y) * y
    if np.linalg.norm(x) < 1e-9:
        x = np.cross(y, [0.0, 0.0, 1.0])
    x = unit(x)
    z = np.cross(x, y)
    return np.column_stack([x, y, z])


def complete_basis(axes):
    """Extend 1-3 (possibly non-orthogonal) unit axes to three independent axes.

    CustomJoint needs three independent rotation axes even when only one or
    two carry a coordinate.
    """
    out = [unit(a) for a in axes]
    for cand in np.eye(3):
        if len(out) == 3:
            break
        M = np.array(out + [cand])
        if np.linalg.matrix_rank(M, tol=1e-6) == len(out) + 1:
            # orthogonalise against the existing axes for numerical conditioning
            v = cand - sum(np.dot(cand, a) * a for a in out)
            out.append(unit(v) if np.linalg.norm(v) > 1e-6 else cand)
    return out


# ---------------------------------------------------------------- mass props
def rod_inertia(mass, length, radius, axis):
    """Solid cylinder about its centre, long axis ``axis`` (unit vector, body frame)."""
    a = unit(axis)
    i_ax = 0.5 * mass * radius ** 2
    i_perp = mass * (3 * radius ** 2 + length ** 2) / 12.0
    return i_perp * np.eye(3) + (i_ax - i_perp) * np.outer(a, a)


def ring_inertia(mass, radius, width, axis):
    """Thin cylindrical shell (cuff) about its centre."""
    a = unit(axis)
    i_ax = mass * radius ** 2
    i_perp = mass * (6 * radius ** 2 + width ** 2) / 12.0
    return i_perp * np.eye(3) + (i_ax - i_perp) * np.outer(a, a)


def box_inertia(mass, size, R=None):
    """Box with full edge lengths ``size`` (x, y, z), optionally rotated by R."""
    x, y, z = size
    I = mass / 12.0 * np.diag([y * y + z * z, x * x + z * z, x * x + y * y])
    return I if R is None else R @ I @ R.T


def combine(parts):
    """Combine [(mass, com, inertia_about_own_com)] -> (mass, com, inertia_about_com)."""
    m = sum(p[0] for p in parts)
    if m <= 0:
        raise ValueError("total mass must be positive")
    com = sum(p[0] * np.asarray(p[1]) for p in parts) / m
    I = np.zeros((3, 3))
    for mi, ci, Ii in parts:
        d = np.asarray(ci) - com
        I += Ii + mi * (np.dot(d, d) * np.eye(3) - np.outer(d, d))
    return m, com, I
