"""Landmarks of the human model needed to place the exoskeleton (no simulator imports).

A backend's human adapter (opensim_backend/human.py) takes a
:class:`~exo_builder.ir.HumanSnapshot` of the model at its default pose
*before* the exo is added; every method below works on that snapshot. (In
OpenSim the System is invalid as soon as a component is added, so no
transform can be queried afterwards; the legacy script re-ran initSystem()
~15 times because of this.)

Directions given in the config ("pelvis frame, right side") are mapped to
the world with ``dir_from_cfg`` / ``point_from_cfg`` so nothing assumes the
model faces +X.
"""
import numpy as np

from .config import fill_side, side_view
from .geometry import unit
from .markers import MarkerConventions

SIDE_SIGN = {"r": 1.0, "l": -1.0}

# Greater trochanter (~ hip joint) height / stature, from Drillis & Contini's segment
# proportions as given by Winter, Biomechanics and Motor Control of Human Movement.
HIP_HEIGHT_RATIO = 0.530


class Landmarks:
    def __init__(self, snapshot, cfg):
        self.snapshot = snapshot
        self.cfg = cfg
        self.markers = MarkerConventions(names=snapshot.markers) if cfg["human"].get("use_markers", True) else None
        self.body_pose = snapshot.body_pose
        self.body_mass = snapshot.body_mass
        self.joint_center_g = snapshot.joint_center
        self.coord_axis = snapshot.coordinate_axis
        self.marker_g = snapshot.markers
        self.spheres = [{"name": s.name, "body": s.body, "center": s.center, "radius": s.radius}
                        for s in snapshot.contact_spheres]

        self.R0, self.p_pelvis = self.body_pose[self.body_name(cfg["human"]["pelvis"])]
        self.anterior = self.R0[:, 0]
        self.up = self.R0[:, 1]
        self.right = self.R0[:, 2]

    # ------------------------------------------------------------ lookups
    def body_name(self, name):
        """``name`` if the human model has that body, else KeyError listing the bodies."""
        if name not in self.body_pose:
            raise KeyError(f"human body '{name}' not found; bodies: {list(self.body_pose)}")
        return name

    def body(self, name):
        return self.body_name(name)

    def has_coordinate(self, name):
        return bool(name) and self.coord_axis.get(name) is not None

    def coordinate_axis(self, name):
        axis = self.coord_axis.get(name)
        if axis is None:
            raise ValueError(f"cannot infer a rotation axis for coordinate {name!r}; give 'axis' explicitly")
        return axis

    def joint_center(self, joint_name):
        if joint_name not in self.joint_center_g:
            raise KeyError(f"human joint '{joint_name}' not found")
        return self.joint_center_g[joint_name]

    # ------------------------------------------------------- config frames
    def lateral(self, side):
        return SIDE_SIGN[side] * self.right

    def point_from_cfg(self, v, side=None):
        """Offset given in the pelvis frame (right-side convention) -> world vector."""
        v = np.asarray(v, dtype=float)
        if side == "l":
            v = v * np.array([1.0, 1.0, -1.0])
        return self.R0 @ v

    def dir_from_cfg(self, axis, side):
        """Rotation axis (pseudo-vector) in pelvis frame, right side -> world, mirrored for left."""
        a = np.asarray(axis, dtype=float)
        if side == "l":
            a = a * np.array([-1.0, -1.0, 1.0])
        return unit(self.R0 @ a)

    # ----------------------------------------------------------- landmarks
    def segment_ends(self, view, segment):
        """Proximal and distal joint centres (world) of a human thigh/shank."""
        j = view["human"]["joints"]
        if segment == "thigh":
            return self.joint_center(j["hip"]), self.joint_center(j["knee"])
        if segment == "shank":
            return self.joint_center(j["knee"]), self.joint_center(j["ankle"])
        raise ValueError(segment)

    def _marker_ml_distance(self, side, key, center):
        if self.markers is None:
            return None
        name = self.markers.side(side, key)
        if name is None:
            return None
        d = abs(np.dot(self.marker_g[name] - center, self.right))
        return d if 0.02 < d < 0.15 else None

    def limb_radius(self, view, side, segment, at):
        """Limb radius (m) at fraction ``at`` along the segment."""
        prox, dist = self.segment_ends(view, segment)
        length = np.linalg.norm(dist - prox)
        r_prox, r_dist = [length * k for k in view["human"]["radius_ratio"][segment]]
        if segment == "thigh":
            r_dist = self._marker_ml_distance(side, "knee", dist) or r_dist
        elif segment == "shank":
            r_prox = self._marker_ml_distance(side, "knee", prox) or r_prox
            r_dist = self._marker_ml_distance(side, "ankle", dist) or r_dist
        return (1 - at) * r_prox + at * r_dist

    def foot_contacts(self, view):
        """Contact spheres on the human foot/toes bodies of this side."""
        bodies = {view["human"]["bodies"]["foot"], view["human"]["bodies"].get("toes")}
        return [s for s in self.spheres if s["body"] in bodies]

    def foot_footprint(self, view, side):
        """Sole box of the human foot (world): centre on the sole, length/width, sole height."""
        spheres = self.foot_contacts(view)
        if spheres:
            sole = min(np.dot(s["center"], self.up) - s["radius"] for s in spheres)
            r = max(s["radius"] for s in spheres)
            xs = [np.dot(s["center"], self.anterior) for s in spheres]
            zs = [np.dot(s["center"], self.right) for s in spheres]
            x0, x1, z0, z1 = min(xs) - r, max(xs) + r, min(zs) - r, max(zs) + r
        else:
            ankle = self.joint_center(view["human"]["joints"]["ankle"])
            _, pf = self.body_pose[view["human"]["bodies"]["foot"]]
            sole = np.dot(pf, self.up) - 0.02
            xa, za = np.dot(ankle, self.anterior), np.dot(ankle, self.right)
            x0, x1, z0, z1 = xa - 0.07, xa + 0.19, za - 0.045, za + 0.045
        center = self.anterior * (x0 + x1) / 2 + self.right * (z0 + z1) / 2 + self.up * sole
        return {"center": center, "length": x1 - x0, "width": z1 - z0, "sole": sole}


def reference_size(L, cfg):
    """Size of the model as it is: stature estimated from the hip height above the sole,
    hip width = distance between the hip centres + the two proximal thigh radii, total mass."""
    views = {s: side_view(cfg, s) for s in ("r", "l")}
    hip = {s: L.joint_center(views[s]["human"]["joints"]["hip"]) for s in views}
    sole = min(L.foot_footprint(views[s], s)["sole"] for s in views)
    hip_height = np.mean([np.dot(hip[s], L.up) for s in views]) - sole
    hip_width = abs(np.dot(hip["r"] - hip["l"], L.right)) + \
        sum(L.limb_radius(views[s], s, "thigh", 0.0) for s in views)
    mass = sum(L.body_mass.values())
    return {"height": float(hip_height / HIP_HEIGHT_RATIO), "hip_width": float(hip_width), "mass": float(mass)}


def size_factors(L, cfg):
    """Scale factors that take the model to ``cfg['human']['size']`` (height, hip_width,
    mass; None = keep). Returns ({"reference", "size", "factors"}, changed)."""
    ref = reference_size(L, cfg)
    want = cfg["human"].get("size") or {}
    size = {k: float(want[k]) if want.get(k) is not None else ref[k] for k in ref}
    s_h, s_w = size["height"] / ref["height"], size["hip_width"] / ref["hip_width"]
    out = {"reference": ref, "size": size, "factors": {"height": s_h, "width": s_w}}
    changed = not (abs(s_h - 1) < 1e-9 and abs(s_w - 1) < 1e-9 and abs(size["mass"] - ref["mass"]) < 1e-9)
    return out, changed


def body_scale_factors(cfg, body_names, factors):
    """Per-body (x, y, z) scale factors: height along Y (along the segments in
    Rajagopal-type models), hip width along X and Z (girth); the feet use the height
    factor for their length (X) too."""
    s_h, s_w = factors["height"], factors["width"]
    feet = {fill_side(cfg["human"]["bodies"][k], s) for k in ("foot", "toes") if cfg["human"]["bodies"].get(k)
            for s in ("r", "l")}
    return {b: (s_h if b in feet else s_w, s_h, s_w) for b in body_names}
