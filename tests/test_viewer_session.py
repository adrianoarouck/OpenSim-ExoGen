"""Viewer Session interface and its OpenSim and MuJoCo implementations (no HTTP, no browser)."""
import json
from pathlib import Path

import numpy as np
import pytest

from exo_builder import build_exo
from exo_builder import config as C
from exo_builder.viewer.session import BACKENDS, POSES, Session, session_class


@pytest.fixture(scope="module")
def session(model_path):
    return session_class("opensim")(model_path, "hip_bilateral")


def test_backend_registry():
    assert list(BACKENDS) == ["opensim", "mujoco"]
    with pytest.raises(ValueError, match="unknown viewer backend"):
        session_class("bullet")
    with pytest.raises(TypeError):
        Session("x.osim", None)  # abstract


def test_scene_follows_the_contract(session):
    scene = json.loads(json.dumps(session.scene(), default=float))
    assert set(scene) == {"frames", "coordinates", "info", "config", "pose"}
    assert any(f["exo"] for f in scene["frames"]) and any(not f["exo"] for f in scene["frames"])
    for f in scene["frames"]:
        assert f["geoms"] and all(g["type"] in {"mesh", "cylinder", "brick", "ellipsoid", "sphere"} for g in f["geoms"])
        assert len(scene["pose"]["transforms"][f["path"]]) == 7
    assert {ld["name"] for ld in scene["pose"]["loads"]} == {c["name"] for c in scene["info"]["couplings"]}
    assert set(scene["pose"]["exo_coordinates"]) >= {"exo_hip_flexion_r", "exo_hip_flexion_l"}


def test_named_pose_and_reset(session):
    pose = session.update_pose(named="sitting")
    values = {c["name"]: c["value"] for c in pose["coordinates"]}
    assert values["hip_flexion_r"] == pytest.approx(POSES["sitting"]["hip_flexion"])
    assert values["knee_angle_l"] == pytest.approx(POSES["sitting"]["knee_angle"])
    # autofit: the exo hip follows the human hip
    assert pose["exo_coordinates"]["exo_hip_flexion_r"] == pytest.approx(90, abs=5)
    pose = session.update_pose(pose={"hip_flexion_r": 20}, reset=True)
    values = {c["name"]: c["value"] for c in pose["coordinates"]}
    assert values["hip_flexion_r"] == pytest.approx(0, abs=1e-9)
    assert max(abs(ld["F_total"]) for ld in pose["loads"]) < 1e-6  # default pose: no preload


def test_export_is_the_full_model(session, model_path, tmp_path):
    out = tmp_path / "exported.osim"
    res = session.export(out)
    assert res["written"] == str(out.resolve())
    assert (tmp_path / "exported.exo.yaml").exists()
    ref = tmp_path / "reference.osim"
    build_exo(model_path, session.cfg)[0].printToXML(str(ref))
    assert out.read_bytes() == ref.read_bytes()


def test_rebuild_with_other_config(session):
    session.build({"name": "t", "segments": {"shank": {"enabled": False}, "foot": {"enabled": False}},
                           "cuff_defaults": {"model": "ring"}})
    scene = session.scene()
    assert "exo_thigh_cuff_r_ring" in scene["info"]["bodies"]
    assert np.isfinite([ld["F_total"] for ld in scene["pose"]["loads"]]).all()


# ------------------------------------------------------------------ MuJoCo backend
LOAD_KEYS = ("F_ap", "F_axial", "F_ml", "M_ap", "M_axial", "M_ml")


def _loads(pose):
    return {ld["name"]: ld for ld in pose["loads"]}


@pytest.fixture(scope="module")
def pair(model_path):
    """Same config in both viewer backends."""
    pytest.importorskip("mujoco")
    return (session_class("mujoco")(None, "full_bilateral"),
            session_class("opensim")(model_path, "full_bilateral"))


def test_mujoco_scene_matches_opensim(pair):
    mj, os_ = pair
    scene = json.loads(json.dumps(mj.scene(), default=float))
    assert set(scene) == {"frames", "coordinates", "info", "config", "pose"}
    ref = {f["path"]: [(g["type"], g.get("file")) for g in f["geoms"]] for f in os_.scene()["frames"]}
    assert {f["path"]: [(g["type"], g.get("file")) for g in f["geoms"]] for f in scene["frames"]} == ref
    assert [c["name"] for c in scene["coordinates"]] == [c["name"] for c in os_.coordinates()]


@pytest.mark.parametrize("named", ["standing", "sitting", "step_up"])
def test_mujoco_named_pose_matches_opensim(pair, named):
    mj, os_ = pair
    a, b = mj.update_pose(named=named), os_.update_pose(named=named)
    assert mj.pose_deg["pelvis_ty"] == pytest.approx(os_.pose_deg["pelvis_ty"], abs=1e-5)  # feet on the floor
    for path, t in b["transforms"].items():
        if "patella" in path:  # quartic fit of the patella path (~1.5 deg)
            continue
        q1, q2 = np.array(a["transforms"][path][3:]), np.array(t[3:])
        assert np.allclose(a["transforms"][path][:3], t[:3], atol=1e-4), path
        assert min(np.abs(q1 - q2).max(), np.abs(q1 + q2).max()) < 1e-4, path
    ref = _loads(b)
    for name, ld in _loads(a).items():
        for k in LOAD_KEYS:
            assert ld[k] == pytest.approx(ref[name][k], abs=0.05), (name, k)
    for n, v in b["exo_coordinates"].items():
        assert a["exo_coordinates"][n] == pytest.approx(v, abs=0.05), n


def test_mujoco_motion_includes_damping_like_opensim(pair, motion_path):
    """Finite-difference speeds: the loads (elastic + damping) converge to OpenSim's."""
    mj, os_ = pair
    a, b = mj.motion(motion_path, 1), os_.motion(motion_path, 1)
    assert len(a["frames"]) == len(b["frames"])
    assert np.allclose(a["energy"], b["energy"], rtol=1e-3, atol=1e-4)
    peak = max(abs(ld[k]) for f in b["frames"] for ld in f["loads"] for k in LOAD_KEYS)
    err = max(abs(ld[k] - _loads(fb)[ld["name"]][k])
              for fa, fb in zip(a["frames"], b["frames"]) for ld in fa["loads"] for k in LOAD_KEYS)
    assert peak > 50 and err < 0.03 * peak
    static = mj.update_pose(reset=True)  # the session is back to a static pose
    assert max(abs(ld["F_total"]) for ld in static["loads"]) < 1e-6


def test_exports_are_the_same_from_both_backends(pair, model_path, tmp_path):
    from exo_builder.mujoco_backend.builder import build_mjcf
    mj, os_ = pair
    mj.build("full_bilateral")
    os_.build("full_bilateral")
    assert mj.export_formats() == [".xml", ".osim"] and os_.export_formats() == [".osim", ".xml"]
    for fmt in (".xml", ".osim"):
        a, b = mj.export(tmp_path / f"mj{fmt}"), os_.export(tmp_path / f"os{fmt}")
        assert (tmp_path / f"mj{fmt}").read_bytes() == (tmp_path / f"os{fmt}").read_bytes(), fmt
        assert a["warnings"] == b["warnings"]
    assert (tmp_path / "mj.xml").read_text() == build_mjcf(None, mj.cfg).to_xml()
    ref = tmp_path / "reference.osim"
    build_exo(model_path, mj.cfg)[0].printToXML(str(ref))
    assert (tmp_path / "mj.osim").read_bytes() == ref.read_bytes()


def test_mujoco_refuses_unsupported_config_and_keeps_model(pair):
    from exo_builder.mujoco_backend.emitter import UnsupportedFeature
    mj, _ = pair
    before = mj.info
    with pytest.raises(UnsupportedFeature, match="contact"):
        mj.build({"name": "t", "cuff_defaults": {"model": "contact"}})
    assert mj.info is before


def test_server_meta_per_backend(pair):
    from exo_builder.viewer.server import meta
    mj, os_ = pair
    m, o = meta(mj), meta(os_)
    assert m["backend"] == "mujoco" and o["backend"] == "opensim"
    assert "contact" not in m["enums"]["cuff_model"] and "plate_contact" not in m["enums"]["mode"]
    assert "contact" in o["enums"]["cuff_model"] and o["unsupported"] == {}
    assert m["enums"]["integrator"] == list(C.MUJOCO_INTEGRATORS)
    assert [f["suffix"] for f in m["export_formats"]] == [".xml", ".osim"]


def test_mujoco_human_from_osim_path(model_path):
    pytest.importorskip("mujoco")
    from exo_builder.mujoco_backend.builder import DEFAULT_SKELETON
    from exo_builder.viewer.mujoco_session import resolve_human
    assert resolve_human(model_path) == (DEFAULT_SKELETON, Path(model_path))  # converted copy next to it
    assert resolve_human(DEFAULT_SKELETON)[1] == Path(model_path)            # .osim found from the JSON
