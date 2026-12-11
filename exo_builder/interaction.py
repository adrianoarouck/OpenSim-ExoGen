"""Human <-> exo interaction elements in the IR: cuffs, belt, foot binding and foot contact.

No simulator imports: these functions add specs to the layout's
:class:`~exo_builder.ir.ExoIR`; the emitters turn them into forces.

Every coupling is a pair of frames that coincide at the default pose (zero
preload): ``<name>_human`` on the human body (frame1) and ``<name>_exo`` on
the exo body (frame2). Frame axes: X = anterior (ap), Y = along the segment /
up (longitudinal), Z = X x Y (mediolateral, points right).

Cuff models (``config.MODEL_DOCS`` has the explanation and references):

* ``linear`` / ``nonlinear``: one bushing ``<name>`` between the two frames.
* ``ring``: body ``exo_<name>_ring`` on a 6-DOF joint from ``<name>_human``;
  tissue bushing ``<name>`` (human -> ring) in series with the strap bushing
  ``<name>_strap`` (ring -> exo).
* ``sliding``: the ring slides (``<name>_slide``) and twists (``<name>_twist``)
  on the limb axis against smooth Coulomb friction; tissue bushing ``<name>``
  (ring -> exo), so the force point is fixed on the exo and moves on the limb.
* ``contact``: spheres ``<name>_pad<row>_<k>`` on the exo press on half-spaces
  tangent to the skin (compression only).

The analysis modules find these elements by the names above.
"""
import re

import numpy as np

from .geometry import ring_inertia
from .ir import (AXES, PAD_PATTERN, RING_MODELS, SLIDING_SUFFIXES, STRAP_SUFFIX, BodySpec, BushingSpec,  # noqa: F401
                 ContactForceSpec, DofSpec, FrameSpec, FrictionSpec, HalfSpaceSpec, JointSpec, Preload, Ref,
                 RetargetContact, SphereSpec, TransformAxis, WeldSpec)

PAD_RE = re.compile(PAD_PATTERN)
PAD_PARAMS = ("dissipation", "static_friction", "dynamic_friction", "viscous_friction", "transition_velocity")


def __getattr__(name):  # backwards compatible: the contact law is OpenSim's
    if name in ("contact_curve", "contact_depth"):
        from .opensim_backend import contact
        return getattr(contact, name)
    raise AttributeError(f"module {__name__!r} has no attribute {name!r}")


def coupling_frames(layout, name, center_g, R_g, human_body, exo_body):
    """Frames on both bodies, coincident with (center_g, R_g) at the default pose."""
    R_h, p_h = layout.L.body_pose[human_body]
    R_e, p_e = layout.exo_pose[exo_body]
    f_h = FrameSpec(f"{name}_human", human_body, R_h.T @ (center_g - p_h), R_h.T @ R_g)
    f_e = FrameSpec(f"{name}_exo", exo_body, R_e.T @ (center_g - p_e), R_e.T @ R_g)
    layout.ir.attachments += [f_h, f_e]
    return f_h, f_e


def _xyz(d):
    return tuple(float(d[k]) for k in AXES)


def coupling_spec(name, ref1, ref2, spec):
    """Bushing or weld linking the two frames according to ``spec['model']``."""
    model = spec.get("model", "linear")
    if model == "weld":
        return WeldSpec(name, ref1, ref2)
    if model not in ("linear", "bushing", "nonlinear"):
        raise ValueError(f"unknown coupling model {model!r}")
    nonlinear = model == "nonlinear"
    cubic = spec.get("stiffness_cubic", {}) if nonlinear else {}
    return BushingSpec(name, ref1, ref2, "nonlinear" if nonlinear else "linear",
                       _xyz(spec["stiffness_translational"]), _xyz(spec["stiffness_rotational"]),
                       _xyz(spec["damping_translational"]), _xyz(spec["damping_rotational"]),
                       tuple(float(cubic.get(ax, 0.0)) for ax in AXES),
                       {k: str(v) for k, v in (spec.get("expressions") or {}).items()} if nonlinear else {})


def _add(layout, elem):
    (layout.ir.constraints if isinstance(elem, WeldSpec) else layout.ir.forces).append(elem)


def _register(layout, name, kind, side, segment, human_body, exo_body, center_g, spec):
    layout.info["couplings"].append({
        "name": name, "kind": kind, "side": side, "segment": segment,
        "model": spec.get("model", "linear"),
        "human_body": human_body, "exo_body": exo_body,
        "center": [float(x) for x in center_g]})


def add_coupling(layout, name, kind, side, segment, human_body, exo_body, center_g, R_g, spec):
    """Frames + bushing/weld, registered in ``layout.info``."""
    f_h, f_e = coupling_frames(layout, name, center_g, R_g, human_body, exo_body)
    _add(layout, coupling_spec(name, Ref(human_body, f_h.name), Ref(exo_body, f_e.name), spec))
    _register(layout, name, kind, side, segment, human_body, exo_body, center_g, spec)
    return f_h, f_e


# ------------------------------------------------------------------- cuffs
def _tissue_spec(spec):
    """Soft-tissue bushing of the ring/sliding models: cubic terms make it nonlinear."""
    nonlinear = any(spec.get("stiffness_cubic", {}).values()) or spec.get("expressions")
    return dict(spec, model="nonlinear" if nonlinear else "linear")


def add_cuff(layout, name, side, segment, human_body, exo_body, center_g, R_g, spec, radius, ring_mass):
    """Cuff with the model chosen in ``spec['model']``. Returns the body that carries the cuff shell."""
    model = spec.get("model", "linear")
    if model not in RING_MODELS + ("contact",):
        add_coupling(layout, name, "cuff", side, segment, human_body, exo_body, center_g, R_g, spec)
        return exo_body
    f_h, f_e = coupling_frames(layout, name, center_g, R_g, human_body, exo_body)
    shell_body = exo_body
    if model in RING_MODELS:
        mass = ring_mass if spec["ring"]["mass"] == "auto" else float(spec["ring"]["mass"])
        ring = _ring_body(layout, name, human_body, f_h, center_g, R_g, mass, radius, spec["width"],
                          sliding=model == "sliding")
        if model == "ring":
            _add(layout, coupling_spec(name, Ref(human_body, f_h.name), Ref(ring), _tissue_spec(spec)))
            _add(layout, coupling_spec(name + STRAP_SUFFIX, Ref(ring), Ref(exo_body, f_e.name),
                                       dict(spec["ring"]["strap"], model="linear")))
        else:
            _add(layout, coupling_spec(name, Ref(ring), Ref(exo_body, f_e.name), _tissue_spec(spec)))
            _add_friction(layout, name, spec["sliding"], radius)
        shell_body = ring
    else:
        _add_contact_pads(layout, name, side, human_body, exo_body, center_g, R_g, spec, radius)
    _register(layout, name, "cuff", side, segment, human_body, exo_body, center_g, spec)
    return shell_body


def _ring_body(layout, name, human_body, f_h, center_g, R_g, mass, radius, width, sliding):
    """Cuff ring on a joint whose parent frame is ``<name>_human`` (ring frame = cuff frame at rest)."""
    body = layout.add_body(BodySpec(f"exo_{name}_ring", mass, np.zeros(3),
                                    ring_inertia(mass, radius, width, np.array([0.0, 1.0, 0.0])),
                                    R_g, np.asarray(center_g, dtype=float))).name
    if sliding:
        # rotation about the limb axis (Y) + translation along it; other axes frozen
        dofs = {0: (f"{name}_twist", (0, 1, 0)), 4: (f"{name}_slide", (0, 1, 0))}
        axes = {1: (1, 0, 0), 2: (0, 0, 1), 3: (1, 0, 0), 5: (0, 0, 1)}
    else:
        dofs = {i: (f"exo_{name}_ring_{sfx}", ax) for i, (sfx, ax) in
                enumerate((("rz", (0, 0, 1)), ("rx", (1, 0, 0)), ("ry", (0, 1, 0)),
                           ("tx", (1, 0, 0)), ("ty", (0, 1, 0)), ("tz", (0, 0, 1))))}
        axes = {}
    transform = [TransformAxis(dofs[i][1], dofs[i][0]) if i in dofs else TransformAxis(axes[i]) for i in range(6)]
    coords = []
    for i in sorted(dofs):  # coordinate order = axis order
        lim = np.pi if i < 3 else 0.5
        coords.append(DofSpec(dofs[i][0], i < 3, (-lim, lim), clamped=False))
        layout.info["coordinates"].append(dofs[i][0])
    layout.add_joint(JointSpec(f"{name}_ring_joint", "custom", human_body, body, f_h.pos, f_h.R, transform, coords))
    return body


def _add_friction(layout, name, sl, radius):
    """Smooth Coulomb friction (+ viscous term) on the slide and twist coordinates."""
    Fc, vt, c = sl["friction_coefficient"] * sl["normal_force"], sl["transition_velocity"], sl["viscous_damping"]
    r = float(radius)
    for coord, peak, v_t, visc in ((f"{name}_slide", Fc, vt, c), (f"{name}_twist", Fc * r, vt / r, c * r * r)):
        layout.ir.forces.append(FrictionSpec(f"{coord}_friction", coord, peak, v_t, visc))


def _add_contact_pads(layout, name, side, human_body, exo_body, center_g, R_g, spec, radius):
    """Rows of pads around the limb: sphere on the exo, tangent half-space on the human.

    Each sphere is placed so that it presses on the skin with the preload force; the
    indentation that takes depends on the backend's contact law (see ir.Preload).
    """
    L = layout.L
    ct = spec["contact"]
    R_h, p_h = L.body_pose[human_body]
    lat = R_g.T @ L.lateral(side)  # lateral (bar side) direction in the cuff frame
    lat_angle = np.arctan2(lat[2], lat[0])
    n_around, rows, rp = int(ct["pads_around"]), int(ct["rows"]), float(ct["pad_radius"])
    half_arc = np.radians(ct["shell_arc"]) / 2
    y_axis = R_g[:, 1]
    pads = []
    for row in range(rows):
        y = spec["width"] * ((row + 0.5) / rows - 0.5)
        for k in range(n_around):
            phi = lat_angle + 2 * np.pi * k / n_around
            gap = abs((phi - lat_angle + np.pi) % (2 * np.pi) - np.pi)
            shell = gap <= half_arc + 1e-9
            E = float(ct["stiffness_shell"] if shell else ct["stiffness_strap"])
            n_g = R_g @ np.array([np.cos(phi), 0.0, np.sin(phi)])  # outward normal of the skin
            skin_g = center_g + y * y_axis + radius * n_g
            pname = f"{name}_pad{row}_{k}"
            # Half-space frame: X points into the limb (solid side).
            R_hs = np.column_stack([-n_g, y_axis, np.cross(-n_g, y_axis)])
            layout.ir.contact_geometry += [
                HalfSpaceSpec(f"{pname}_skin", human_body, R_h.T @ (skin_g - p_h), R=R_h.T @ R_hs),
                SphereSpec(f"{pname}_sphere", exo_body, rp,
                           preload=Preload(skin_g, n_g, float(ct["preload_force"]), E))]
            layout.ir.forces.append(ContactForceSpec(pname, f"{pname}_sphere", f"{pname}_skin",
                                                     {"stiffness": E, **{p: float(ct[p]) for p in PAD_PARAMS}}))
            pads.append({"name": pname, "shell": bool(shell), "depth": None})  # depth: set by the emitter
    layout.info["contacts"].append({"cuff": name, "pads": pads})


# ------------------------------------------------------------- foot contact
def add_plate_contact(layout, view, side, exo_foot, plate_top_center_g, thickness):
    """plate_contact mode: human spheres push on the plate, plate spheres push on the floor."""
    L = layout.L
    R_e, p_e = layout.exo_pose[exo_foot]
    floor_name = view["human"]["floor"]
    if floor_name not in L.snapshot.contact_geometry:
        raise KeyError(f"floor contact geometry '{floor_name}' not found")

    hs_name = f"exo_foot_{side}_plate"
    layout.ir.contact_geometry.append(HalfSpaceSpec(hs_name, exo_foot, R_e.T @ (plate_top_center_g - p_e),
                                                    normal=np.array([0.0, 1.0, 0.0])))  # plate top = +Y

    spheres = {s["name"]: s for s in L.foot_contacts(view)}
    sole = L.foot_footprint(view, side)["sole"]
    human_forces = [f for f in L.snapshot.contact_forces if f.sphere in spheres]
    if not human_forces:
        raise RuntimeError(f"plate_contact: no sphere/half-space contact force found on the {side} foot")
    moved, added = [], []
    for f in human_forces:
        s = spheres[f.sphere]
        layout.ir.human_edits.append(RetargetContact(f.name, hs_name))
        moved.append(f.name)
        # Copy of the sphere under the plate, touching the plate bottom.
        c = s["center"] + (sole - thickness + s["radius"] - np.dot(s["center"], L.up)) * L.up
        layout.ir.contact_geometry.append(SphereSpec(f"exo_{f.sphere}", exo_foot, s["radius"], R_e.T @ (c - p_e)))
        layout.ir.forces.append(ContactForceSpec(f"exo_{f.name}", f"exo_{f.sphere}", floor_name, dict(f.params)))
        added.append(f"exo_{f.name}")
    layout.info["contacts"].append({"side": side, "plate": hs_name, "human_forces_on_plate": moved,
                                    "plate_forces_on_floor": added})
