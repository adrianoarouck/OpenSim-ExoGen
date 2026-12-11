"""MuJoCo backend: the MJCF reproduces the OpenSim model (structure, kinematics, scaling, cuff forces).

Cross-checks between the two simulators (both must be installed; skipped without mujoco):
level 0  the converted human gives the same IR (bodies, frames, joints, forces) as OpenSim;
level 1  body poses along random poses and the scaled presets match OpenSim;
level 2  cuff forces at the viewer's named poses match OpenSim (same exo pose, and each
         simulator's own fit), for the size presets and the cuff models;
level 3  the MJCF itself: hanging exo in static equilibrium, dynamic settle == static fit;
level 5  loads along walking1.mot match the OpenSim fit + forces pipeline.
"""
import json
import subprocess
import sys

import numpy as np
import opensim as osim
import pytest

mujoco = pytest.importorskip("mujoco")

from exo_builder import config as C  # noqa: E402
from exo_builder.builder import ExoBuilder  # noqa: E402
from exo_builder.mujoco_backend import analysis as MA  # noqa: E402
from exo_builder.mujoco_backend.builder import DEFAULT_SKELETON, build_mjcf  # noqa: E402
from exo_builder.mujoco_backend.emitter import UnsupportedFeature  # noqa: E402
from exo_builder.mujoco_backend.human import HumanSpec, W_R_G, load_skeleton, posed_snapshot, scale_human  # noqa: E402
from exo_builder.opensim_backend.analysis import coupling_loads as osim_loads  # noqa: E402
from exo_builder.opensim_backend.geometry import rot_to_np, to_np  # noqa: E402
from exo_builder.opensim_backend.human import scale_human as osim_scale_human, snapshot_human  # noqa: E402
from exo_builder.opensim_backend.kinematics import ExoFitter as OsimFitter, exo_coordinates  # noqa: E402
from exo_builder.opensim_backend.skeleton import export_skeleton  # noqa: E402
from exo_builder.viewer.session import POSES  # noqa: E402

KEYS = ("F_ap", "F_axial", "F_ml", "M_ap", "M_axial", "M_ml")
FIT_ERROR = {"patella_r", "patella_l"}  # patella path: quartic fit of a spline, ~1.5 deg (no exo on it)
CUFF_CASES = {"linear": "full_bilateral",
              "ring": {"cuff_defaults": {"model": "ring"}},
              "nonlinear": {"cuff_defaults": {"model": "nonlinear", "stiffness_cubic": {
                  "anteroposterior": 2.0e+6, "mediolateral": 1.0e+6}},
                  "pelvis_unit": {"attach": {"model": "nonlinear"}}}}


@pytest.fixture(scope="module")
def skeleton():
    return load_skeleton(DEFAULT_SKELETON)


def _rot_err_deg(R1, R2):
    return np.degrees(np.arccos(np.clip((np.trace(R1.T @ R2) - 1) / 2, -1, 1)))


# ------------------------------------------------------------- level 0/1
def test_bundled_skeleton_is_the_converted_model(model_path, skeleton):
    """models/mujoco/*.skeleton.json is exactly what convert-human writes for the bundled .osim."""
    desc = json.loads(json.dumps(export_skeleton(osim.Model(model_path), source="subject_walk_contact.osim")))
    assert desc == skeleton
    assert skeleton["dropped"] == ["Millard2012EquilibriumMuscle"]


def test_kinematics_match_opensim(model_path, skeleton):
    model = osim.Model(model_path)
    state = model.initSystem()
    human = HumanSpec(skeleton)
    m = human.spec.compile()
    d = mujoco.MjData(m)
    rng = np.random.default_rng(1)
    cs = model.getCoordinateSet()
    for trial in range(6):
        coords = {}
        for c in cs:
            if c.getName() not in skeleton["coordinates"]:
                continue
            lo, hi = max(c.getRangeMin(), -1.5), min(c.getRangeMax(), 1.5)
            coords[c.getName()] = c.getDefaultValue() if trial == 0 else rng.uniform(lo, hi)
            c.setValue(state, coords[c.getName()], False)
        model.assemble(state)
        model.realizePosition(state)
        coords = {n: cs.get(n).getValue(state) for n in coords}
        human.human_qpos(m, d.qpos, coords)
        mujoco.mj_kinematics(m, d)
        for b in model.getBodySet():
            T = b.getTransformInGround(state)
            p = W_R_G.T @ d.body(b.getName()).xpos
            R = W_R_G.T @ d.body(b.getName()).xmat.reshape(3, 3)
            assert np.linalg.norm(p - to_np(T.p())) < 2e-4, (trial, b.getName())
            tol = 3.0 if b.getName() in FIT_ERROR else 0.05
            assert _rot_err_deg(rot_to_np(T.R()), R) < tol, (trial, b.getName())


@pytest.mark.parametrize("preset", [None, "5%", "50%", "95%"])
def test_scaling_matches_opensim(model_path, skeleton, preset):
    cfg = C.load_config({"human": {"size": C.HUMAN_SIZE_PRESETS[preset]}} if preset else None)
    model = osim.Model(model_path)
    out_o = osim_scale_human(model, cfg)
    snap_o = snapshot_human(model)
    desc, out_m = scale_human(skeleton, cfg)
    _, snap_m = posed_snapshot(desc)
    for k in ("height", "width"):
        assert out_m["factors"][k] == pytest.approx(out_o["factors"][k], rel=1e-6)
    for b, (R, p) in snap_o.body_pose.items():
        assert np.linalg.norm(snap_m.body_pose[b][1] - p) < 1e-4, b
        assert snap_m.body_mass[b] == pytest.approx(snap_o.body_mass[b], rel=1e-12)
    for j, p in snap_o.joint_center.items():
        assert np.linalg.norm(snap_m.joint_center[j] - p) < 1e-4, j
    for mk, p in snap_o.markers.items():
        assert np.linalg.norm(snap_m.markers[mk] - p) < 1e-4, mk
    for b in model.getBodySet():
        I = b.getInertia()
        mo, pr = I.getMoments(), I.getProducts()
        I_o = np.array([[mo.get(0), pr.get(0), pr.get(1)], [pr.get(0), mo.get(1), pr.get(2)],
                        [pr.get(1), pr.get(2), mo.get(2)]])
        I_m = np.array(next(x for x in desc["bodies"] if x["name"] == b.getName())["inertia"])
        assert np.abs(I_m - I_o).max() < 1e-5 * max(np.abs(I_o).max(), 1e-3), b.getName()


def _numeric_diffs(a, b, path=""):
    """Max abs difference of every numeric leaf of two IR objects (structure must be equal)."""
    import dataclasses
    if dataclasses.is_dataclass(a):
        assert type(a) is type(b), path
        return max([_numeric_diffs(getattr(a, f.name), getattr(b, f.name), f"{path}.{f.name}")
                    for f in dataclasses.fields(a)] or [0.0])
    if isinstance(a, dict):
        assert set(a) == set(b), path
        return max([_numeric_diffs(a[k], b[k], f"{path}[{k}]") for k in a] or [0.0])
    if a is None or isinstance(a, (str, bool)):
        assert a == b, (path, a, b)
        return 0.0
    if isinstance(a, (list, tuple)) and a and not isinstance(a[0], (int, float, np.floating)):
        assert len(a) == len(b), path
        return max(_numeric_diffs(x, y, f"{path}[{i}]") for i, (x, y) in enumerate(zip(a, b)))
    return float(np.max(np.abs(np.asarray(a, float) - np.asarray(b, float)), initial=0.0))


@pytest.mark.parametrize("case", ["full_bilateral", "knee_right", "ring", "size95"])
def test_ir_matches_opensim(model_path, case):
    """Same config on the OpenSim human and on the converted MuJoCo human -> the same exo layout."""
    cfg = {"ring": {"cuff_defaults": {"model": "ring"}},
           "size95": {"human": {"size": C.HUMAN_SIZE_PRESETS["95%"]}}}.get(case, case)
    ob = ExoBuilder(model_path, cfg)
    ob.build()
    mb = build_mjcf(None, cfg)
    for field in ("bodies", "attachments", "joints", "forces", "constraints"):
        assert _numeric_diffs(getattr(ob.ir, field), getattr(mb.ir, field), field) < 1e-4, field
    assert _numeric_diffs(ob.info["couplings"], mb.info["couplings"], "couplings") < 1e-4


# ----------------------------------------------------------- structure
def test_mjcf_structure_and_reload(tmp_path):
    b = build_mjcf(None, "full_bilateral")
    m = b.model
    path = b.save(tmp_path / "exo.xml")
    m2 = mujoco.MjModel.from_xml_path(str(path))
    assert (m2.nbody, m2.nq, m2.neq, m2.nu, m2.nkey) == (m.nbody, m.nq, m.neq, m.nu, 1)
    names = [mujoco.mj_id2name(m, mujoco.mjtObj.mjOBJ_BODY, i) for i in range(m.nbody)]
    exo_mass = sum(m.body_mass[i] for i, n in enumerate(names) if n.startswith("exo_") or n.endswith("_bushing"))
    assert exo_mass == pytest.approx(b.info["exo_mass"], rel=1e-12)  # bushing bodies are slices of the exo
    assert MA.find_couplings(m) == [c["name"] for c in b.info["couplings"]]
    for a in b.info["actuators"]:
        i = mujoco.mj_name2id(m, mujoco.mjtObj.mjOBJ_ACTUATOR, a)
        assert m.actuator_ctrlrange[i].tolist() == [-1.0, 1.0] and m.actuator_gear[i, 0] > 0
    for j in ("hip_r", "walker_knee_r", "ankle_r"):  # human.joints of the config are sites
        assert mujoco.mj_name2id(m, mujoco.mjtObj.mjOBJ_SITE, j) >= 0
    d = mujoco.MjData(m)
    MA.set_pose(m, d, {})
    loads = MA.coupling_loads(m, d)
    assert max(abs(v["F_total"]) for v in loads.values()) < 1e-6  # default pose = couplings at rest


@pytest.mark.parametrize("cfg, what", [
    ({"cuff_defaults": {"model": "sliding"}}, "sliding"),
    ({"cuff_defaults": {"model": "contact"}}, "contact"),
    ("full_plate_contact", "plate_contact"),
    ({"cuff_defaults": {"model": "nonlinear", "expressions": {"Fy": "1000*delta_y"}}}, "expressions")])
def test_unsupported_features_are_refused(cfg, what):
    with pytest.raises(UnsupportedFeature, match=what):
        build_mjcf(None, cfg)


def test_mujoco_config_validation():
    with pytest.raises(C.ConfigError, match="2 x mujoco.timestep"):
        C.load_config({"mujoco": {"weld_solref": [0.0005, 1.0]}})
    with pytest.raises(C.ConfigError, match="unknown keys"):
        C.load_config({"mujoco": {"time_step": 0.001}})


# --------------------------------------------------------- level 2: forces
def _osim_named_pose(model, pose):
    """Like the viewer: named pose on the human, patella couplers, exo fitted; returns
    (human coordinates, exo coordinates, loads)."""
    s = model.initSystem()
    cs = model.getCoordinateSet()
    names = [c.getName() for c in cs]
    human = {}
    for key, v in pose.items():
        for n in ([key] if key in names else [f"{key}_{x}" for x in "rl"]):
            if n in names:
                c = cs.get(n)
                human[n] = float(np.radians(v) if c.getMotionType() == 1 else v)
                c.setValue(s, human[n], False)
    for con in model.getConstraintSet():
        cc = osim.CoordinateCouplerConstraint.safeDownCast(con)
        if cc is None:
            continue
        ind = cc.getIndependentCoordinateNames()
        x = osim.Vector([cs.get(ind.get(i)).getValue(s) for i in range(ind.getSize())])
        k = osim.PropertyHelper.getValueDouble(cc.getPropertyByName("scale_factor"))
        cs.get(cc.getDependentCoordinateName()).setValue(s, cc.getFunction().calcValue(x) * k, False)
    OsimFitter(model, s).fit(s)
    model.realizeVelocity(s)
    return human, {n: cs.get(n).getValue(s) for n in exo_coordinates(model)}, osim_loads(model, s)


def _assert_loads_close(ref, got, where):
    for c in ref:
        r = np.array([ref[c][k] for k in KEYS])
        g = np.array([got[c][k] for k in KEYS])
        f_tol = max(0.5, 0.01 * np.abs(r[:3]).max())
        m_tol = max(0.05, 0.01 * np.abs(r[3:]).max())
        assert np.abs(g[:3] - r[:3]).max() < f_tol, (where, c, r, g)
        assert np.abs(g[3:] - r[3:]).max() < m_tol, (where, c, r, g)


def _compare_named_poses(model_path, cfg):
    ob = ExoBuilder(model_path, cfg)
    om = ob.build()
    mb = build_mjcf(None, cfg)
    m, d = mb.model, mujoco.MjData(mb.model)
    fitter = MA.ExoFitter(m)
    for name, pose in POSES.items():
        human, exo, ref = _osim_named_pose(om, pose)
        MA.set_pose(m, d, {**human, **exo})  # the same exo pose: the force laws
        _assert_loads_close(ref, MA.coupling_loads(m, d), (name, "same pose"))
        MA.set_pose(m, d, human)              # MuJoCo's own fit from the default pose
        fitter.fit(d)
        _assert_loads_close(ref, MA.coupling_loads(m, d), (name, "own fit"))


@pytest.mark.parametrize("preset", ["5%", "50%", "95%"])
def test_cuff_forces_at_named_poses_per_preset(model_path, preset):
    _compare_named_poses(model_path, {"human": {"size": C.HUMAN_SIZE_PRESETS[preset]}})


@pytest.mark.parametrize("case", list(CUFF_CASES))
def test_cuff_forces_at_named_poses_per_cuff_model(model_path, case):
    _compare_named_poses(model_path, CUFF_CASES[case])


# --------------------------------------------------- level 3: the MJCF itself
def _settle(m, d, seconds, gravity):
    """Simulate with the human locked (huge armature, pose reset every step)."""
    ex = set(MA.exo_joints(m)) | {j for c in MA.couplings(m).values() for j in c["joints"]}
    human = [j for j in range(m.njnt) if j not in ex]
    qa = np.array([m.jnt_qposadr[j] for j in human])
    va = np.array([m.jnt_dofadr[j] for j in human])
    m.dof_armature[va] = 1e7
    if not gravity:
        m.opt.gravity[:] = 0
    q_h = d.qpos[qa].copy()
    for _ in range(int(seconds / m.opt.timestep)):
        d.qpos[qa], d.qvel[va] = q_h, 0
        mujoco.mj_step(m, d)
    d.qpos[qa], d.qvel[va] = q_h, 0
    assert np.isfinite(d.qpos).all()


@pytest.mark.parametrize("cfg", ["full_bilateral", "hip_bilateral", {"cuff_defaults": {"model": "ring"}}])
def test_hanging_exo_is_in_equilibrium(cfg):
    m = build_mjcf(None, cfg).model
    d = mujoco.MjData(m)
    MA.set_pose(m, d, {})
    _settle(m, d, 4.0, gravity=True)
    assert np.abs(d.qvel).max() < 0.05
    names = [mujoco.mj_id2name(m, mujoco.mjtObj.mjOBJ_BODY, i) or "" for i in range(m.nbody)]
    weight = 9.81 * sum(m.body_mass[i] for i, n in enumerate(names) if n.startswith("exo_") or n.endswith("_bushing"))
    total = sum(v["F_ground"] for v in MA.coupling_loads(m, d, ground="mujoco").values())
    assert total[2] == pytest.approx(-weight, rel=0.01)       # the couplings carry the exo weight
    assert np.abs(total[:2]).max() < 0.01 * weight
    eq = d.efc_type == mujoco.mjtConstraint.mjCNSTR_EQUALITY
    assert np.abs(d.efc_pos[eq]).max() < 1e-4                 # welds hold (micrometres)


def test_dynamic_settle_matches_static_fit():
    m = build_mjcf(None, "full_bilateral").model
    d = mujoco.MjData(m)
    pose = {f"{k}_{s}": np.radians(v) for k, v in POSES["half_squat"].items() for s in "rl"
            if mujoco.mj_name2id(m, mujoco.mjtObj.mjOBJ_JOINT, f"{k}_{s}") >= 0}
    pose["pelvis_tilt"] = np.radians(POSES["half_squat"]["pelvis_tilt"])
    MA.set_pose(m, d, pose)
    MA.ExoFitter(m).fit(d)
    ref = MA.coupling_loads(m, d)
    _settle(m, d, 3.0, gravity=False)
    got = MA.coupling_loads(m, d)
    for c in ref:
        r, g = np.array([ref[c][k] for k in KEYS[:3]]), np.array([got[c][k] for k in KEYS[:3]])
        assert np.abs(g - r).max() < max(1.0, 0.02 * np.abs(r).max()), (c, r, g)


# --------------------------------------------------------- level 5: motion
def test_walking_loads_match_opensim(model_path, motion_path, tmp_path):
    from exo_builder.opensim_backend.analysis import coupling_loads_over_motion
    from exo_builder.opensim_backend.kinematics import fit_exo_to_motion
    om, _ = ExoBuilder(model_path, "full_bilateral").build(), None
    om.initSystem()
    out = tmp_path / "exo.mot"
    fit_exo_to_motion(om, motion_path, str(out), step=20)
    t_o, ref = coupling_loads_over_motion(om, str(out), speeds=False)
    m = build_mjcf(None, "full_bilateral").model
    t_m, got = MA.loads_over_motion(m, motion_path, step=20, speeds=False)
    assert np.allclose(t_o, t_m)
    for c in ref:
        for k in KEYS[:3]:
            scale = max(np.abs(ref[c][k]).max(), 1.0)
            assert np.abs(got[c][k] - ref[c][k]).max() < max(0.5, 0.01 * scale), (c, k)


def test_walking_loads_with_damping_match_opensim(model_path, motion_path, tmp_path):
    """Default forces (elastic + damping, finite-difference speeds) at full frame rate."""
    from exo_builder.opensim_backend.analysis import coupling_loads_over_motion
    from exo_builder.opensim_backend.kinematics import fit_exo_to_motion
    om = ExoBuilder(model_path, "full_bilateral").build()
    om.initSystem()
    out = tmp_path / "exo.mot"
    fit_exo_to_motion(om, motion_path, str(out), step=1)
    t_o, ref = coupling_loads_over_motion(om, str(out))
    _, elastic = coupling_loads_over_motion(om, str(out), speeds=False)
    t_m, got = MA.loads_over_motion(build_mjcf(None, "full_bilateral").model, motion_path)
    assert np.allclose(t_o, t_m)
    peak = max(np.abs(ref[c][k]).max() for c in ref for k in KEYS)
    damping = max(np.abs(ref[c][k] - elastic[c][k]).max() for c in ref for k in KEYS)
    err = max(np.abs(got[c][k] - ref[c][k]).max() for c in ref for k in KEYS)
    assert damping > 10 and err < 0.03 * peak, (damping, err, peak)


def test_cli_mujoco(tmp_path, motion_path):
    root = str(DEFAULT_SKELETON.parents[2])
    xml = tmp_path / "knee.xml"
    r = subprocess.run([sys.executable, "-m", "exo_builder", "build", "knee_right", "--backend", "mujoco",
                        "-o", str(xml), "--info", str(tmp_path / "info.json")],
                       capture_output=True, text=True, cwd=root)
    assert r.returncode == 0, r.stderr
    assert mujoco.MjModel.from_xml_path(str(xml)).nkey == 1
    assert (tmp_path / "knee.exo.yaml").exists()
    r = subprocess.run([sys.executable, "-m", "exo_builder", "forces", str(xml), motion_path, "-o",
                        str(tmp_path / "loads.sto"), "--step", "30"], capture_output=True, text=True, cwd=root)
    assert r.returncode == 0, r.stderr
    header = (tmp_path / "loads.sto").read_text().splitlines()
    columns = header[header.index("endheader") + 1].split("\t")
    assert columns[0] == "time" and "shank_cuff_r/F_ap" in columns and len(header) > header.index("endheader") + 2


def test_foot_contacts_are_declared():
    """Foot spheres and floor take mujoco.foot_contact_* and OpenSim's static friction; only they collide."""
    cfg = C.load_config("hip_bilateral")
    cfg["mujoco"].update(foot_contact_solref=[0.05, 0.8], foot_contact_solimp=[0.8, 0.9, 0.004])
    m = build_mjcf(None, cfg).model
    desc = load_skeleton(DEFAULT_SKELETON)
    names = {s["name"] for s in desc["contact_spheres"]} | {desc["floor"]["name"]}
    colliding = {m.geom(i).name for i in range(m.ngeom) if m.geom_contype[i] or m.geom_conaffinity[i]}
    assert colliding == names
    for n in names:
        g = m.geom(n)
        assert np.allclose(g.solref, [0.05, 0.8]) and np.allclose(g.solimp[:3], [0.8, 0.9, 0.004])
        assert g.friction[0] == pytest.approx(0.8)
    cfg["mujoco"]["foot_contact_solref"] = [0.0001, 1.0]
    with pytest.raises(C.ConfigError, match="foot_contact_solref"):
        C.load_config(cfg)
