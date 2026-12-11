"""Build an exoskeleton around a human OpenSim model from a configuration.

Pipeline (see README "Architecture"):

    human .osim --opensim_backend.human--> HumanSnapshot -> Landmarks   (scaled first if human.size is set)
    config + Landmarks --layout--> ExoIR                                (simulator-agnostic, ir.py)
    ExoIR --opensim_backend.emitter--> the same osim.Model with the exo added

The kinematic layout itself (segments, joints, cuffs) is described in layout.py.
"""
from pathlib import Path

import opensim as osim  # before numpy (see exo_builder/__init__.py)

from . import config as C
from .landmarks import Landmarks
from .layout import solve_layout
from .opensim_backend.emitter import emit
from .opensim_backend.human import scale_human, snapshot_human


class ExoBuilder:
    def __init__(self, model, cfg=None):
        self.model = osim.Model(str(model)) if isinstance(model, (str, Path)) else model
        self.cfg = C.load_config(cfg)
        self.info = {"name": self.cfg["name"], "bodies": [], "joints": [], "coordinates": [],
                     "actuators": [], "couplings": [], "contacts": [], "warnings": []}
        self.ir = None

    def build(self):
        human_size = scale_human(self.model, self.cfg)
        # Snapshot of the human at its default pose; the System is invalid once the exo is added.
        self.L = Landmarks(snapshot_human(self.model), self.cfg)
        self.ir = solve_layout(self.L, self.cfg)
        self.info = self.ir.info
        self.info["human_size"] = human_size
        emit(self.ir, self.model)
        self.info["exo_mass"] = self.ir.mass
        return self.model


def build_exo(model, cfg=None):
    """Return (model_with_exo, info). ``model``: path or osim.Model; ``cfg``: path, preset name or dict."""
    b = ExoBuilder(model, cfg)
    return b.build(), b.info
