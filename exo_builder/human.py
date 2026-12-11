"""Backwards-compatible names: the human landmarks now live in landmarks.py (no simulator
imports) and the OpenSim human adapter in opensim_backend/human.py."""
from .landmarks import HIP_HEIGHT_RATIO, SIDE_SIGN, Landmarks, reference_size  # noqa: F401
from .opensim_backend.human import HumanLandmarks, scale_human, snapshot_human  # noqa: F401
