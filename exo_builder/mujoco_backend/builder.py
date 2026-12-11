"""Build the exo around the MuJoCo human (same pipeline as exo_builder.builder, other backend).

    skeleton JSON --scale_human--> HumanSpec (mjSpec) --snapshot--> HumanSnapshot -> Landmarks
    config + Landmarks --layout--> ExoIR --MuJoCoEmitter--> mjSpec with the exo -> MJCF
"""
from pathlib import Path

import mujoco

from .. import config as C
from ..landmarks import Landmarks
from ..layout import solve_layout
from .emitter import MuJoCoEmitter, check_config
from .human import load_skeleton, posed_snapshot, scale_human

PACKAGE_ROOT = Path(__file__).resolve().parents[2]
DEFAULT_SKELETON = PACKAGE_ROOT / "models" / "mujoco" / "subject_walk_contact.skeleton.json"


class MjcfBuild:
    """Result of :func:`build_mjcf`: ``spec`` (mjSpec), ``model`` (compiled), ``info`` (build summary),
    ``human`` (HumanSpec), ``ir`` (ExoIR) and ``bushings`` ({coupling: bushing body})."""

    def __init__(self, spec, model, info, human, ir, bushings):
        self.spec, self.model, self.info, self.human, self.ir, self.bushings = spec, model, info, human, ir, bushings

    def to_xml(self):
        return self.spec.to_xml()

    def save(self, path):
        path = Path(path)
        path.parent.mkdir(parents=True, exist_ok=True)
        path.write_text(self.to_xml())
        return path


def build_mjcf(skeleton=None, cfg=None):
    """Build the exo of ``cfg`` (path, preset name or dict) on the MuJoCo human described by
    ``skeleton`` (skeleton JSON path or dict; default: the converted Rajagopal model).
    Returns an :class:`MjcfBuild`."""
    cfg = C.load_config(cfg)
    check_config(cfg)
    if skeleton is None and not DEFAULT_SKELETON.exists():
        raise FileNotFoundError(f"{DEFAULT_SKELETON} not found (it is in the repository, not in the wheel): "
                                "pass the skeleton JSON written by 'convert-human'")
    desc = skeleton if isinstance(skeleton, dict) else load_skeleton(skeleton or DEFAULT_SKELETON)
    desc, human_size = scale_human(desc, cfg)
    # Snapshot of the scaled human at its default pose; the exo is then added to the same spec.
    human, snap = posed_snapshot(desc)
    human.spec.modelname = cfg["name"]
    ir = solve_layout(Landmarks(snap, cfg), cfg)
    info = ir.info
    info["human_size"] = human_size
    em = MuJoCoEmitter(human, ir, cfg.get("mujoco"))
    spec = em.emit()
    info["exo_mass"] = ir.mass
    info["mujoco"] = {"bushing_bodies": {k: v["body"] for k, v in em.bushings.items()},
                      "keyframe": "default"}
    model = spec.compile()
    return MjcfBuild(spec, model, info, human, ir, em.bushings)


def load_model(path):
    """Compiled MjModel of a saved MJCF."""
    return mujoco.MjModel.from_xml_path(str(path))
