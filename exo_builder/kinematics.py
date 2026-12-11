"""Backwards-compatible names: the exo fit is OpenSim's, see opensim_backend/kinematics.py."""
from .opensim_backend.kinematics import *  # noqa: F401,F403
from .opensim_backend.kinematics import ExoFitter, exo_coordinates, fit_exo_to_motion  # noqa: F401
