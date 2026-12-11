"""Simulator-agnostic IR: the layout runs without OpenSim and the OpenSim emitter writes exactly the IR."""
import dataclasses
import pickle
import subprocess
import sys
from pathlib import Path

import numpy as np
import opensim as osim
import pytest

from exo_builder import config as C
from exo_builder.geometry import rot_from_xyz
from exo_builder.ir import GROUND, BushingSpec, ContactForceSpec, FrameSpec, GeomSpec, Ref, WeldSpec
from exo_builder.landmarks import Landmarks
from exo_builder.layout import solve_layout
from exo_builder.opensim_backend.emitter import emit, half_space_orientation
from exo_builder.opensim_backend.human import scale_human, snapshot_human

PKG = Path(__file__).resolve().parents[1] / "exo_builder"
# Modules a MuJoCo-only install must be able to import (no opensim, directly or not).
PURE = ("ir", "geometry", "markers", "config", "landmarks", "interaction", "layout", "analysis",
        "viewer.session", "viewer.server")
CASES = {**{p: p for p in C.list_presets()},
         "ring": {"cuff_defaults": {"model": "ring"}},
         "sliding": {"cuff_defaults": {"model": "sliding"}},
         "contact": {"cuff_defaults": {"model": "contact"}},
         "nonlinear_weld": {"cuff_defaults": {"model": "nonlinear", "stiffness_cubic": {"anteroposterior": 2.0e+6}},
                            "pelvis_unit": {"attach": {"model": "weld"}}, "segments": {"foot": {"mode": "weld"}}},
         "scaled": {"human": {"size": {"height": 1.87, "hip_width": 0.387, "mass": 110.7}}}}

# Runs in a fresh interpreter where "import opensim" fails: the package itself, the pure
# modules and (if mujoco is installed) the MuJoCo backend must import; the OpenSim entry
# points must fail with a clear message.
NO_OPENSIM = """
import importlib, importlib.util, pickle, sys
sys.modules["opensim"] = None
sys.path.insert(0, {root!r})
import exo_builder
for name in {modules!r}:
    importlib.import_module("exo_builder." + name)
if importlib.util.find_spec("mujoco") is not None:
    for name in ("builder", "emitter", "human", "analysis"):
        importlib.import_module("exo_builder.mujoco_backend." + name)
try:
    exo_builder.build_exo
except ImportError as e:
    assert "MuJoCo backend" in str(e), e
else:
    raise AssertionError("build_exo without opensim should raise ImportError")
assert not any(m == "opensim" or m.startswith("opensim.") for m, v in sys.modules.items() if v is not None)
"""


def _run_without_opensim(code, tmp_path):
    script = tmp_path / "no_opensim.py"
    script.write_text(NO_OPENSIM.format(root=str(PKG.parent), modules=PURE) + code)
    r = subprocess.run([sys.executable, str(script)], capture_output=True, text=True, cwd=tmp_path)
    assert r.returncode == 0, r.stderr


def _plain(x):
    """Dataclasses / arrays -> nested builtins, for exact comparisons."""
    if dataclasses.is_dataclass(x):
        return {type(x).__name__: {f.name: _plain(getattr(x, f.name)) for f in dataclasses.fields(x)}}
    if isinstance(x, np.ndarray):
        return x.tolist()
    if isinstance(x, dict):
        return {k: _plain(v) for k, v in x.items()}
    if isinstance(x, (list, tuple)):
        return [_plain(v) for v in x]
    return float(x) if isinstance(x, np.floating) else x


def _layout(model_path, case):
    model = osim.Model(model_path)
    cfg = C.load_config(CASES[case])
    scale_human(model, cfg)
    snap = snapshot_human(model)
    return model, cfg, snap, solve_layout(Landmarks(snap, cfg), cfg)


def test_pure_modules_do_not_import_opensim(tmp_path):
    _run_without_opensim("print('ok')", tmp_path)


def test_cli_and_viewer_say_opensim_is_missing(tmp_path):
    """Without OpenSim, the OpenSim commands stop with a hint instead of a traceback."""
    _run_without_opensim("""
from exo_builder.cli import main
from exo_builder.viewer.server import main as viewer
for run, args, hint in ((main, ["build", "hip_bilateral", "-o", "x.osim"], "--backend mujoco"),
                        (viewer, ["--no-browser"], "--backend mujoco")):
    try:
        run(args)
    except SystemExit as e:
        assert "OpenSim" in str(e) or "opensim" in str(e), e
        assert hint in str(e), e
    else:
        raise AssertionError(args)
""", tmp_path)


def test_layout_runs_without_opensim(model_path, tmp_path):
    """Same snapshot + config -> the same IR, with or without OpenSim in the process."""
    inputs = {}
    for case in ("full_bilateral", "contact", "full_plate_contact", "knee_right"):
        _, cfg, snap, ir = _layout(model_path, case)
        inputs[case] = (snap, cfg, _plain(ir))
    (tmp_path / "in.pkl").write_bytes(pickle.dumps({k: v[:2] for k, v in inputs.items()}))
    _run_without_opensim("""
from exo_builder.landmarks import Landmarks
from exo_builder.layout import solve_layout
cases = pickle.load(open("in.pkl", "rb"))
pickle.dump({k: solve_layout(Landmarks(s, c), c) for k, (s, c) in cases.items()}, open("out.pkl", "wb"))
""", tmp_path)
    out = pickle.loads((tmp_path / "out.pkl").read_bytes())
    for case, (_, _, expected) in inputs.items():
        assert _plain(out[case]) == expected, case


@pytest.mark.parametrize("case", sorted(CASES))
def test_ir_is_consistent(model_path, case):
    _, _, snap, ir = _layout(model_path, case)
    bodies = {b.name for b in ir.bodies}
    known = bodies | set(snap.body_pose) | {GROUND}
    assert len(bodies) == len(ir.bodies)
    assert all(b.mass > 0 and np.all(np.linalg.eigvalsh(b.inertia) > 0) for b in ir.bodies)
    frames = {(a.body, a.name) for a in ir.attachments if isinstance(a, FrameSpec)}
    assert all(a.body in known for a in ir.attachments)
    for j in ir.joints:
        assert j.parent in known and j.child in bodies
        if j.kind == "custom":
            assert len(j.axes) == 6
            assert [d.name for d in j.dofs] == [a.coordinate for a in j.axes if a and a.coordinate]
            assert all(d.range[0] < d.range[1] for d in j.dofs)
    # Every exo body has exactly one joint (a tree), so the IR is a valid multibody model.
    assert sorted(j.child for j in ir.joints) == sorted(bodies)

    def ok(ref):
        return ref.body in known and (ref.frame is None or (ref.body, ref.frame) in frames)
    for f in ir.forces + ir.constraints:
        if isinstance(f, (BushingSpec, WeldSpec)):
            assert ok(f.frame1) and ok(f.frame2), f.name
            assert f.frame1.body in snap.body_pose or f.frame1.body.endswith("_ring"), f.name  # human side first
    contact = {g.name for g in ir.contact_geometry} | set(snap.contact_geometry)
    for f in ir.forces:
        if isinstance(f, ContactForceSpec):
            assert f.sphere in contact and f.half_space in contact
    # info mirrors the IR
    assert ir.info["bodies"] == [b.name for b in ir.bodies]
    assert ir.info["joints"] == [j.name for j in ir.joints]
    assert ir.info["coordinates"] == [d.name for j in ir.joints for d in j.dofs]


@pytest.mark.parametrize("case", ["full_bilateral", "contact", "full_plate_contact", "ring"])
def test_emitter_writes_the_ir(model_path, case):
    model, _, _, ir = _layout(model_path, case)
    emit(ir, model)
    bs, js = model.getBodySet(), model.getJointSet()
    for b in ir.bodies:
        assert bs.get(b.name).getMass() == b.mass
    for j in ir.joints:
        joint = js.get(j.name)
        assert joint.getChildFrame().findBaseFrame().getName() == j.child
        assert [joint.get_coordinates(k).getName() for k in range(joint.numCoordinates())] == [d.name for d in j.dofs]
    for a in ir.attachments:
        name = a.name if isinstance(a, FrameSpec) else a.frame_name
        if name is not None:
            model.getComponent(f"/bodyset/{a.body}/{name}")  # raises if missing
    fs = model.getForceSet()
    assert all(fs.contains(f.name) for f in ir.forces)
    assert all(model.getConstraintSet().contains(c.name) for c in ir.constraints)
    model.initSystem()
    if case == "contact":
        depths = [p["depth"] for c in ir.info["contacts"] for p in c["pads"]]
        assert depths and all(0 < d < 0.03 for d in depths)


def test_geometry_of_the_ir(model_path):
    _, _, _, ir = _layout(model_path, "full_bilateral")
    geoms = [a for a in ir.attachments if isinstance(a, GeomSpec)]
    assert {g.shape for g in geoms} == {"cylinder", "brick", "ellipsoid"}
    assert all(g.body in {b.name for b in ir.bodies} for g in geoms)
    assert all(isinstance(r, Ref) for f in ir.forces if isinstance(f, BushingSpec) for r in (f.frame1, f.frame2))


@pytest.mark.parametrize("normal", [(0, 1, 0), (0, -1, 0), (1, 0, 0), (0, 0, -1), (0.3, -0.5, 0.8)])
def test_half_space_orientation(normal):
    n = np.asarray(normal, float) / np.linalg.norm(normal)
    a = half_space_orientation(n)
    R = rot_from_xyz([a.get(i) for i in range(3)])
    assert np.allclose(R[:, 0], -n, atol=1e-12)  # OpenSim: X points into the solid
