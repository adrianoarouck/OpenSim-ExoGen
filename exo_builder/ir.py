"""Simulator-agnostic intermediate representation (IR) of an exoskeleton.

The layout solver (layout.py) turns a configuration plus a snapshot of the
human model (landmarks.py) into an :class:`ExoIR`; each simulator backend then
has an emitter that writes the IR into its own model format
(opensim_backend/emitter.py today, MuJoCo next). Nothing here imports a
simulator.

Conventions
-----------
* World frame: the ground frame of the human model at its default pose
  (OpenSim models are Y-up). ``ExoIR.up`` / ``anterior`` / ``right`` give the
  pelvis axes in that frame, so an emitter for a Z-up simulator knows how to
  rotate. Everything that is not a root placement is expressed in body frames,
  which do not depend on the world convention.
* Units: SI (m, kg, rad, N, N.m) unless a field name says otherwise
  (``LimitForceSpec`` keeps the degrees of the configuration).
* Rotations are 3x3 matrices whose columns are the child axes in the parent
  frame. ``None`` means "same axes as the parent" (identity).
* Coupling frames: X = anteroposterior, Y = longitudinal (along the segment,
  towards the proximal joint), Z = mediolateral (+ right), as in config.py.
* Lists keep creation order. Emitters write them in that order, which is what
  makes the OpenSim output reproducible file-for-file.
* Physical parameters come from the configuration. Backend-only parameters
  (e.g. MuJoCo's solref) are not stored here.
"""
from dataclasses import dataclass, field
from typing import Dict, List, Optional, Tuple

import numpy as np

GROUND = "ground"

# Names shared by the layout, the emitters and the analysis (see interaction.py).
AXES = ("anteroposterior", "longitudinal", "mediolateral")  # coupling frame X, Y, Z
RING_MODELS = ("ring", "sliding")
STRAP_SUFFIX = "_strap"
SLIDING_SUFFIXES = ("_slide", "_twist")  # sliding-cuff coordinates: friction-held, not fitted
PAD_PATTERN = r"^(?P<cuff>.+)_pad\d+_\d+$"


# ---------------------------------------------------------------- human
@dataclass
class ContactSphereInfo:
    """A contact sphere of the human model (ground position at the default pose)."""
    name: str
    body: str
    center: np.ndarray
    radius: float


@dataclass
class ContactForceInfo:
    """A sphere/half-space contact force of the human model (e.g. foot-floor)."""
    name: str
    sphere: str
    half_space: str
    params: Dict[str, float]  # stiffness, dissipation, friction... (backend parameter names)


@dataclass
class HumanSnapshot:
    """Everything the layout needs from the human model, at its default pose, in the world frame.

    Built by a backend's human adapter (opensim_backend/human.py) before the
    exo is added.
    """
    body_pose: Dict[str, Tuple[np.ndarray, np.ndarray]]  # name -> (R, origin)
    body_mass: Dict[str, float]
    joint_center: Dict[str, np.ndarray]                  # joint name -> child frame origin
    coordinate_axis: Dict[str, Optional[np.ndarray]]     # rotational coordinate -> world axis (None: unknown)
    markers: Dict[str, np.ndarray]                       # marker name -> world position
    contact_geometry: List[str] = field(default_factory=list)  # names of all contact shapes
    contact_spheres: List[ContactSphereInfo] = field(default_factory=list)
    contact_forces: List[ContactForceInfo] = field(default_factory=list)


# ---------------------------------------------------------------- exo
@dataclass
class BodySpec:
    name: str
    mass: float
    com: np.ndarray       # body frame
    inertia: np.ndarray   # 3x3 about the COM, body axes
    R: np.ndarray         # world orientation at the default pose
    origin: np.ndarray    # world position at the default pose
    color: Tuple[float, float, float] = (1.0, 1.0, 0.0)


@dataclass
class FrameSpec:
    """Fixed frame on a body (coupling frames ``<name>_human`` / ``<name>_exo``)."""
    name: str
    body: str
    pos: np.ndarray
    R: Optional[np.ndarray] = None


@dataclass
class GeomSpec:
    """Visual shape. ``pos`` None: attached at the body frame itself (no offset frame);
    otherwise on a fixed frame named ``<body>_<name>_geom``.

    shape / size: cylinder (radius, half_height along Y) | brick (half lengths x, y, z) |
    ellipsoid (radii x, y, z).
    """
    name: str
    body: str
    shape: str
    size: Tuple[float, ...]
    pos: Optional[np.ndarray] = None
    R: Optional[np.ndarray] = None
    color: Tuple[float, float, float] = (1.0, 1.0, 0.0)
    opacity: float = 1.0

    @property
    def frame_name(self):
        return None if self.pos is None else f"{self.body}_{self.name}_geom"


@dataclass
class TransformAxis:
    """One axis of a general joint: index 0-2 rotate, 3-5 translate (OpenSim SpatialTransform
    order). ``coordinate`` None = a fixed axis that only completes the basis."""
    axis: Tuple[float, float, float]
    coordinate: Optional[str] = None


@dataclass
class DofSpec:
    """Generalized coordinate of a joint (rad for rotations, m for translations)."""
    name: str
    rotational: bool
    range: Tuple[float, float]
    default: Optional[float] = None  # None: the simulator's default (0)
    clamped: bool = False


@dataclass
class JointSpec:
    """kind 'weld' (no DOF) or 'custom' (up to 6 axes, rotations applied in axis order, then
    translations). The joint frame on the parent is (pos, R); on the child it is the body frame."""
    name: str
    kind: str
    parent: str           # body name or GROUND
    child: str
    pos: np.ndarray       # in the parent frame
    R: Optional[np.ndarray] = None
    axes: List[Optional[TransformAxis]] = field(default_factory=list)  # 6 entries for 'custom'
    dofs: List[DofSpec] = field(default_factory=list)                  # in coordinate order


@dataclass
class Ref:
    """A frame: a body (``frame`` None) or a FrameSpec on it."""
    body: str
    frame: Optional[str] = None


@dataclass
class ActuatorSpec:
    """Ideal torque actuator on a coordinate, control in [-1, 1] times ``optimal_force``."""
    name: str
    coordinate: str
    optimal_force: float


@dataclass
class SpringSpec:
    """Linear spring-damper on a coordinate: -k (q - rest) - c qdot."""
    name: str
    coordinate: str
    stiffness: float
    damping: float
    rest: float


@dataclass
class LimitForceSpec:
    """Soft range limit on a rotational coordinate; degrees as in the configuration
    (stiffness in N.m/deg, transition in deg)."""
    name: str
    coordinate: str
    upper_deg: float
    lower_deg: float
    stiffness: float
    damping: float
    transition_deg: float = 2.0


@dataclass
class FrictionSpec:
    """Smooth Coulomb + viscous friction on a coordinate:
    -peak * tanh(qdot / transition_velocity) - viscous * qdot."""
    name: str
    coordinate: str
    peak: float
    transition_velocity: float
    viscous: float


@dataclass
class BushingSpec:
    """6-DOF spring-damper between two frames (frame1 = human side).

    linear: F = k d, M = k_rot theta. nonlinear: adds k_cubic d^3 on the translations and,
    in ``expressions``, optional custom laws (OpenSim expression syntax, variables
    theta_x..z / delta_x..z) that replace the default ones. Vectors are (X, Y, Z) of the
    coupling frame.
    """
    name: str
    frame1: Ref
    frame2: Ref
    model: str  # linear | nonlinear
    stiffness_translational: Tuple[float, float, float]
    stiffness_rotational: Tuple[float, float, float]
    damping_translational: Tuple[float, float, float]
    damping_rotational: Tuple[float, float, float]
    stiffness_cubic: Tuple[float, float, float] = (0.0, 0.0, 0.0)
    expressions: Dict[str, str] = field(default_factory=dict)


@dataclass
class WeldSpec:
    """Rigid constraint between two frames."""
    name: str
    frame1: Ref
    frame2: Ref


@dataclass
class HalfSpaceSpec:
    """Contact half-space on a body. Orientation: either ``R`` (frame whose X axis points
    into the solid) or ``normal`` (outward normal, body frame; any rotation about it)."""
    name: str
    body: str
    pos: np.ndarray
    R: Optional[np.ndarray] = None
    normal: Optional[np.ndarray] = None


@dataclass
class Preload:
    """Place a sphere along the outward ``normal`` of ``surface`` (world points) so that it
    presses on that surface with ``force``. The indentation depends on the backend's contact
    law, so the emitter computes it."""
    surface: np.ndarray
    normal: np.ndarray
    force: float
    stiffness: float


@dataclass
class SphereSpec:
    """Contact sphere on a body: at ``pos`` (body frame) or placed by ``preload``."""
    name: str
    body: str
    radius: float
    pos: Optional[np.ndarray] = None
    preload: Optional[Preload] = None


@dataclass
class ContactForceSpec:
    """Compliant sphere/half-space contact (Hunt-Crossley + friction).

    ``params`` keeps the backend-neutral names of config.py (stiffness, dissipation,
    static_friction, dynamic_friction, viscous_friction, transition_velocity, ...);
    only the keys present are set, the rest keep the simulator defaults.
    """
    name: str
    sphere: str
    half_space: str
    params: Dict[str, float]


@dataclass
class RetargetContact:
    """Edit of the human model: contact force ``force`` now pushes on ``half_space``."""
    force: str
    half_space: str


@dataclass
class ExoIR:
    """The whole exo, ready to emit. ``info`` is the build summary returned to users."""
    name: str
    up: np.ndarray
    anterior: np.ndarray
    right: np.ndarray
    human_body_pose: Dict[str, Tuple[np.ndarray, np.ndarray]]
    bodies: List[BodySpec] = field(default_factory=list)
    attachments: List[object] = field(default_factory=list)       # FrameSpec / GeomSpec, in order
    joints: List[JointSpec] = field(default_factory=list)
    contact_geometry: List[object] = field(default_factory=list)  # HalfSpaceSpec / SphereSpec
    forces: List[object] = field(default_factory=list)            # *Spec forces, in order
    constraints: List[WeldSpec] = field(default_factory=list)
    human_edits: List[RetargetContact] = field(default_factory=list)
    info: dict = field(default_factory=dict)

    def body(self, name):
        for b in self.bodies:
            if b.name == name:
                return b
        raise KeyError(name)

    def pose(self, body):
        """(R, origin) in the world of an exo or human body at the default pose."""
        if body in self.human_body_pose:
            return self.human_body_pose[body]
        b = self.body(body)
        return b.R, b.origin

    @property
    def mass(self):
        return float(sum(b.mass for b in self.bodies))
