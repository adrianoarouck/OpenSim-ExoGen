"""Viewer Session interface and its OpenSim implementation (no HTTP, no browser)."""
import json

import numpy as np
import pytest

from exo_builder import build_exo
from exo_builder.viewer.session import BACKENDS, POSES, Session, session_class


@pytest.fixture(scope="module")
def session(model_path):
    return session_class("opensim")(model_path, "hip_bilateral")


def test_backend_registry():
    assert list(BACKENDS) == ["opensim"]
    with pytest.raises(ValueError, match="unknown viewer backend"):
        session_class("mujoco")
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
