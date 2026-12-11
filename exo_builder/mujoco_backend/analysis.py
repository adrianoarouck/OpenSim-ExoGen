"""MuJoCo coupling analysis and exo fit, in the format of exo_builder.analysis.

Couplings are found by name in any MJCF written by the emitter (no build object needed):
a body with the six joints ``<coupling>_tx, _ty, _tz, _rx, _ry, _rz`` is the
bushing body of ``<coupling>``; its frame at zero joint values is the human-side
coupling frame (frame1). Strap bushings of ``ring`` cuffs are internal to the exo and
are left out, as in the OpenSim analysis.

Loads: the bushing joints carry the spring-damper forces as generalized forces
``tau = qfrc_passive``; the wrench they apply to the bushing body (the exo side) is
``W = J^-T tau`` with J the 6x6 Jacobian of the bushing body at the frame1 origin, and
the human gets -W. Reported in frame1 axes, moments about its origin, exactly like
opensim_backend.analysis.coupling_loads.

Poses: :func:`set_pose` takes coordinates by their OpenSim names (rad / m). Joints
tied by a joint equality (walker knee, patella) follow their driver; the ring
coordinates of OpenSim (``exo_<cuff>_ring_rz/rx/ry/tx/ty/tz``, Z-X-Y body-fixed)
are converted to the ring's bushing joints (X-Y-Z); bushing bodies are put where
their weld wants them.
"""
import numpy as np
import mujoco
from scipy.optimize import least_squares

from ..analysis import side_sign
from ..geometry import body_xyz_angles
from ..ir import STRAP_SUFFIX
from .emitter import BUSHING_DOFS, BUSHING_SUFFIX, bushing_q
from .human import W_R_G, axis_rotation

WELD_WEIGHT = (1e5, 1e7)  # as opensim_backend.kinematics
RING_OPENSIM = ("rz", "rx", "ry", "tx", "ty", "tz")  # OpenSim ring joint coordinates, in axis order


def _name(model, obj, i):
    return mujoco.mj_id2name(model, obj, i)


def couplings(model):
    """{coupling: {"body", "joints", "dofs", "qpos", "frame2" (site id or None), "ring" (bool)}}."""
    out = {}
    for jid in range(model.njnt):
        name = _name(model, mujoco.mjtObj.mjOBJ_JOINT, jid) or ""
        if not name.endswith("_tx"):
            continue
        c = name[:-3]
        ids = [mujoco.mj_name2id(model, mujoco.mjtObj.mjOBJ_JOINT, f"{c}_{s}") for s in BUSHING_DOFS]
        body = model.jnt_bodyid[jid]
        bname = _name(model, mujoco.mjtObj.mjOBJ_BODY, body) or ""
        if min(ids) < 0 or any(model.jnt_bodyid[i] != body for i in ids) or \
                bname not in (f"{c}{BUSHING_SUFFIX}", f"exo_{c}_ring"):
            continue
        frame2 = None
        eq = mujoco.mj_name2id(model, mujoco.mjtObj.mjOBJ_EQUALITY, f"{c}_link")
        if eq >= 0:
            frame2 = int(model.eq_obj2id[eq])
        out[c] = {"body": int(body), "joints": ids, "dofs": [int(model.jnt_dofadr[i]) for i in ids],
                  "qpos": [int(model.jnt_qposadr[i]) for i in ids], "frame2": frame2,
                  "ring": not bname.endswith(BUSHING_SUFFIX)}
    return out


def find_couplings(model):
    """Coupling names in creation order (= the OpenSim force order), strap bushings left out."""
    def order(c):
        for name in (f"{c}_link", f"{c}{STRAP_SUFFIX}_link"):
            e = mujoco.mj_name2id(model, mujoco.mjtObj.mjOBJ_EQUALITY, name)
            if e >= 0:
                return e
        return model.neq
    return sorted((c for c in couplings(model) if not c.endswith(STRAP_SUFFIX)), key=order)


def frame1(model, data, body):
    """(R, p) in the world of a bushing body's frame at zero joint values (its human-side frame)."""
    parent = model.body_parentid[body]
    Rp, pp = data.xmat[parent].reshape(3, 3), data.xpos[parent]
    R0 = np.zeros(9)
    mujoco.mju_quat2Mat(R0, model.body_quat[body])
    return Rp @ R0.reshape(3, 3), pp + Rp @ model.body_pos[body]


def deflection(model, data, c):
    """[tx, ty, tz, rx, ry, rz] that the bushing ``c`` needs (from the frame poses)."""
    R1, p1 = frame1(model, data, c["body"])
    if c["frame2"] is None:  # ring: the body itself is frame2
        return bushing_q(R1, p1, data.xmat[c["body"]].reshape(3, 3), data.xpos[c["body"]])
    s = c["frame2"]
    return bushing_q(R1, p1, data.site_xmat[s].reshape(3, 3), data.site_xpos[s])


def set_bushing_q(model, data, parts=None):
    mujoco.mj_kinematics(model, data)
    for c in (parts or couplings(model)).values():
        if c["frame2"] is not None:
            data.qpos[c["qpos"]] = deflection(model, data, c)
    mujoco.mj_kinematics(model, data)


def coupling_loads(model, data, names=None, ground="opensim"):
    """Loads of each coupling at the state in ``data`` (positions and velocities). Returns
    {name: dict} with LOAD_KEYS plus ``F_ground``, ``origin``, ``axes`` (rows = frame axes) and
    ``deflection`` [theta_x, theta_y, theta_z, dx, dy, dz] (OpenSim order). ``ground``:
    "opensim" gives the vectors in the OpenSim ground (Y up), "mujoco" in the MuJoCo world."""
    mujoco.mj_forward(model, data)
    G = W_R_G.T if ground == "opensim" else np.eye(3)
    out = {}
    parts = couplings(model)
    jacp, jacr = np.zeros((3, model.nv)), np.zeros((3, model.nv))
    for name in names or find_couplings(model):
        c = parts[name]
        R1, p1 = frame1(model, data, c["body"])
        mujoco.mj_jac(model, data, jacp, jacr, p1, c["body"])
        J = np.vstack([jacp[:, c["dofs"]], jacr[:, c["dofs"]]])
        tau = data.qfrc_passive[c["dofs"]]
        W = np.linalg.solve(J.T, tau)  # wrench on the exo side, world axes, about p1
        F_w, M_w = -W[:3], -W[3:]      # on the human
        F, M = R1.T @ F_w, R1.T @ M_w
        q = data.qpos[c["qpos"]]
        out[name] = {"F_ap": F[0], "F_axial": F[1], "F_ml": F[2], "M_ap": M[0], "M_axial": M[1],
                     "M_ml": M[2], "F_lat": side_sign(name) * F[2], "F_radial": float(np.hypot(F[0], F[2])),
                     "F_total": float(np.linalg.norm(F)), "F_ground": G @ F_w, "origin": G @ p1,
                     "axes": (G @ R1).T, "deflection": np.concatenate([q[3:], q[:3]])}
    return out


# ---------------------------------------------------------------- poses
def human_dependents(model, data):
    """Joints tied to a driver by a joint equality follow it (polynomial about qpos0)."""
    for e in range(model.neq):
        if model.eq_type[e] != mujoco.mjtEq.mjEQ_JOINT:
            continue
        j1, j2 = model.eq_obj1id[e], model.eq_obj2id[e]
        a1 = model.jnt_qposadr[j1]
        x = data.qpos[model.jnt_qposadr[j2]] - model.qpos0[model.jnt_qposadr[j2]] if j2 >= 0 else 0.0
        data.qpos[a1] = model.qpos0[a1] + np.polynomial.polynomial.polyval(x, model.eq_data[e, :5])


def ring_coordinates_to_q(values):
    """OpenSim ring coordinates {rz, rx, ry, tx, ty, tz} -> ring bushing joints [tx..rz]."""
    R = np.eye(3)
    for k, axis in (("rz", (0, 0, 1)), ("rx", (1, 0, 0)), ("ry", (0, 1, 0))):
        R = R @ axis_rotation(axis, values.get(k, 0.0))
    return np.concatenate([[values.get(k, 0.0) for k in ("tx", "ty", "tz")], body_xyz_angles(R)])


def set_pose(model, data, coords, keyframe="default"):
    """Start from ``keyframe`` and set the coordinates ``coords`` ({OpenSim name: value}); then the
    dependent joints and the bushing bodies follow. Unknown names are ignored. Returns data."""
    k = mujoco.mj_name2id(model, mujoco.mjtObj.mjOBJ_KEY, keyframe) if keyframe else -1
    if k >= 0:
        mujoco.mj_resetDataKeyframe(model, data, k)
    else:
        mujoco.mj_resetData(model, data)
    rings = {}
    for name, v in coords.items():
        jid = mujoco.mj_name2id(model, mujoco.mjtObj.mjOBJ_JOINT, name)
        if jid >= 0:
            data.qpos[model.jnt_qposadr[jid]] = v
            continue
        for sfx in RING_OPENSIM:
            if name.endswith(f"_ring_{sfx}"):
                rings.setdefault(name[: -len(sfx) - 1], {})[sfx] = v
    parts = couplings(model)
    for body, values in rings.items():  # exo_<cuff>_ring -> coupling <cuff>
        c = parts.get(body[4:-5] if body.startswith("exo_") and body.endswith("_ring") else body)
        if c is not None and c["ring"]:
            data.qpos[c["qpos"]] = ring_coordinates_to_q(values)
    data.qvel[:] = 0
    human_dependents(model, data)
    set_bushing_q(model, data, parts)
    return data


# ------------------------------------------------------------------ fit
def exo_joints(model):
    """Joints that move an exo body (body name starts with 'exo_'), ring bushing joints included."""
    return [j for j in range(model.njnt)
            if (_name(model, mujoco.mjtObj.mjOBJ_BODY, model.jnt_bodyid[j]) or "").startswith("exo_")]


class ExoFitter:
    """MuJoCo twin of opensim_backend.kinematics.ExoFitter: with the human fixed, the exo joints
    minimise the elastic energy of the couplings (bushing stiffness incl. the cubic term) plus
    heavily weighted welds. ``fit(data)`` changes data.qpos in place."""

    def __init__(self, model):
        self.model = model
        self.joints = exo_joints(model)
        self.adr = np.array([model.jnt_qposadr[j] for j in self.joints], dtype=int)
        lo = [model.jnt_range[j, 0] if model.jnt_limited[j] else -np.inf for j in self.joints]
        hi = [model.jnt_range[j, 1] if model.jnt_limited[j] else np.inf for j in self.joints]
        self.bounds = (np.array(lo), np.array(hi))
        self.parts = couplings(model)
        self.k = {n: (np.maximum(model.jnt_stiffness[c["joints"]], 1e-9),
                      np.maximum(model.jnt_stiffnesspoly[c["joints"], 1], 0.0)) for n, c in self.parts.items()}
        links = {mujoco.mj_name2id(model, mujoco.mjtObj.mjOBJ_EQUALITY, f"{n}_link") for n in self.parts}
        self.welds = [e for e in range(model.neq) if model.eq_type[e] == mujoco.mjtEq.mjEQ_WELD and e not in links]

    def residual(self, data):
        m = self.model
        out = []
        for n, c in self.parts.items():
            d = deflection(m, data, c)
            k1, k3 = self.k[n]
            out.append(d * np.sqrt(k1 + 0.5 * k3 * d * d))
        w = np.sqrt(np.array([WELD_WEIGHT[0]] * 3 + [WELD_WEIGHT[1]] * 3))
        for e in self.welds:
            s1, s2 = m.eq_obj1id[e], m.eq_obj2id[e]
            R1, R2 = data.site_xmat[s1].reshape(3, 3), data.site_xmat[s2].reshape(3, 3)
            R = R1.T @ R2
            ang = 0.5 * np.array([R[2, 1] - R[1, 2], R[0, 2] - R[2, 0], R[1, 0] - R[0, 1]])
            out.append(w * np.concatenate([ang, R1.T @ (data.site_xpos[s2] - data.site_xpos[s1])]))
        return np.concatenate(out) if out else np.zeros(0)

    def _fun(self, x, data):
        data.qpos[self.adr] = x
        mujoco.mj_kinematics(self.model, data)
        return self.residual(data)

    def fit(self, data, x0=None):
        x0 = data.qpos[self.adr].copy() if x0 is None else np.asarray(x0, float)
        x0 = np.clip(x0, self.bounds[0] + 1e-9, self.bounds[1] - 1e-9)
        if not len(self.adr) or not (self.parts or self.welds):
            return x0, 0.0
        sol = least_squares(self._fun, x0, args=(data,), bounds=self.bounds, method="trf",
                            x_scale=1.0, xtol=1e-10, ftol=1e-10, max_nfev=200)
        data.qpos[self.adr] = sol.x
        data.qvel[:] = 0
        set_bushing_q(self.model, data, self.parts)
        return sol.x, float(0.5 * np.sum(sol.fun ** 2))


# ------------------------------------------------------------- motions
def finite_difference_qvel(model, Q, t, parts=None, eps=1e-6):
    """Speeds of a posed sequence (rows of ``Q`` at times ``t``), like OpenSim's iterate_states:
    central differences of the human and exo joints, then the bushing joints get the rate of
    their deflection at that state (not a difference of deflections, which is less accurate
    for coarse steps). Returns an array (len(Q), nv)."""
    parts = couplings(model) if parts is None else parts
    links = [c["dofs"] for c in parts.values() if c["frame2"] is not None]
    links = np.concatenate(links) if links else np.zeros(0, int)
    data = mujoco.MjData(model)
    out = np.zeros((len(Q), model.nv))
    for k in range(len(Q)):
        a, b = max(k - 1, 0), min(k + 1, len(Q) - 1)
        if b == a:
            continue
        v = out[k]
        mujoco.mj_differentiatePos(model, v, t[b] - t[a], Q[a], Q[b])
        v[links] = 0
        q = []
        for sign in (1, -1):  # deflection rate along v
            data.qpos[:] = Q[k]
            mujoco.mj_integratePos(model, data.qpos, v, sign * eps)
            set_bushing_q(model, data, parts)
            q.append(data.qpos.copy())
        rate = np.zeros(model.nv)
        mujoco.mj_differentiatePos(model, rate, 2 * eps, q[1], q[0])
        v[links] = rate[links]
    return out


def read_motion(path):
    """(time, {column: values}) of an OpenSim .mot/.sto file; angles of rotational columns are
    returned in degrees if the file says inDegrees=yes (convert with the model, see loads_over_motion)."""
    with open(path) as fh:
        lines = fh.read().splitlines()
    end = next(i for i, ln in enumerate(lines) if ln.strip().lower() == "endheader")
    header = {ln.split("=")[0].strip(): ln.split("=", 1)[1].strip() for ln in lines[:end] if "=" in ln}
    cols = lines[end + 1].split()
    data = np.array([[float(v) for v in ln.split()] for ln in lines[end + 2:] if ln.strip()])
    table = {c: data[:, i] for i, c in enumerate(cols)}
    return table.pop("time"), table, header.get("inDegrees", "no").lower() == "yes"


def loads_over_motion(model, path, step=1, fit=True, speeds=True):
    """Fit the exo to every ``step``-th frame of a human motion and return (time, {coupling:
    {key: array}}), like opensim_backend.analysis.coupling_loads_over_motion. ``speeds``: the
    loads include the coupling damping, with finite-difference speeds of the used frames
    (finite_difference_qvel; they depend on ``step``, use 1 for the closest match to OpenSim);
    False: elastic loads of the static fit only (= OpenSim ``speeds=False``)."""
    time, table, degrees = read_motion(path)
    data = mujoco.MjData(model)
    fitter = ExoFitter(model) if fit else None
    rows = list(range(0, len(time), step))
    Q, x = [], None
    for i in rows:
        coords = {}
        for name, v in table.items():
            jid = mujoco.mj_name2id(model, mujoco.mjtObj.mjOBJ_JOINT, name.split("/")[-2] if "/" in name else name)
            if jid < 0:
                continue
            rot = model.jnt_type[jid] == mujoco.mjtJoint.mjJNT_HINGE
            coords[_name(model, mujoco.mjtObj.mjOBJ_JOINT, jid)] = np.radians(v[i]) if degrees and rot else v[i]
        set_pose(model, data, coords)
        if fitter is not None:
            x, _ = fitter.fit(data, x)
        Q.append(data.qpos.copy())
    t = np.asarray(time)[rows]
    V = finite_difference_qvel(model, Q, t) if speeds else np.zeros((len(Q), model.nv))
    loads = {}
    for q, v in zip(Q, V):
        data.qpos[:], data.qvel[:] = q, v
        for n, d in coupling_loads(model, data).items():
            for k, val in d.items():
                if np.ndim(val) == 0:
                    loads.setdefault(n, {}).setdefault(k, []).append(float(val))
    return t, {n: {k: np.array(v) for k, v in d.items()} for n, d in loads.items()}
