"""G1 plugin: presets (walking / fixed base), Dex1 only (dexterous hands rejected), kinematic URDF + reach, kin.resolve of
the plugin's robot files (also the bmkgen:robots/... refs of cards written before the split). Run from create_bmk:
    .venv/bin/python -m pytest -q robots/unitree_g1/tests"""
import pytest
import yaml

from bmkgen import kin, robot_api, robot_presets as R
from bmkgen import pipeline as P
from bmkgen.schema import RobotCard


def test_presets_and_backend():
    p = robot_api.get("unitree_g1")
    g1 = R.expand({"preset": "g1"})
    assert R.kind(g1) == "g1" and R.sim_backend(g1) == "g1_isaac" and g1["base"] == "floating"
    assert g1["usd"].endswith("g1_29dof_with_dex1_rev_1_0.usd") and g1["loco"] == "{g1_loco}"
    assert "base_fix" in R.expand({"preset": "g1", "base": "fixed"})["usd"]
    assert R.expand({"preset": "g1", "base": "fixed", "usd": "/x.usd"})["usd"] == "/x.usd"      # own keys win
    assert robot_api.stage_plugin(g1) is p and R.builds_here(g1, "s6_build") and not R.builds_here(g1, "s8_oracle")
    assert robot_api.stance_geom("g1")["ITEM_X"] == (0.33, 0.42)


def test_dexterous_hand_is_rejected(tmp_path):
    for h in ("dex3", "sharpa"):
        with pytest.raises((ValueError, LookupError)):
            R.expand({"preset": "g1", "hand": h})
    assert R.expand({"preset": "g1", "hand": "dex1"})["kind"] == "g1"
    f = tmp_path / "p.yaml"
    f.write_text(yaml.safe_dump({"name": "t", "out": str(tmp_path / "out"), "scene": {}, "assets": [], "robot": {"preset": "g1"}}))
    pr = P.Project.load(str(f))
    assert pr.robot["kind"] == "g1" and "{" not in pr.robot["usd"] and "{" not in pr.robot["loco"]


def test_robot_files_resolve():
    from bmk_robot_unitree_g1 import g1 as G1
    assert kin.resolve(G1.URDF_REF) == str(G1.URDF) and kin.resolve(G1.PHYSICS_LAYER_REF) == str(G1.PHYSICS_LAYER)
    assert kin.resolve("bmkgen:robots/g1_dex1.urdf") == str(G1.URDF)          # cards written before the split


def test_g1_profile_reaches_a_counter():
    from bmkgen import kin
    from bmk_robot_unitree_g1 import g1 as G1
    from bmkgen.schema import ArmChain, RobotCard
    u = kin.URDF(str(G1.URDF))
    prof = G1.profile(u)
    assert [a["joints"][:3] for a in prof["arms"]] == [G1.WAIST, G1.WAIST] and all(len(a["joints"]) == 10 for a in prof["arms"])
    c = RobotCard(robot_id="g1_dex1", usd="", urdf=str(G1.URDF), base_height_m=G1.PELVIS_Z)
    for a in prof["arms"]:
        c.arms.append(ArmChain(a["name"], a["base_link"], a["joints"], a["ee_link"], a["ee_offset"], a["tuck"]))
        c.reach[a["name"]] = {"ik": a["ik"]}
    counter = 0.86 - G1.PELVIS_Z                       # a 0.86 m counter in the pelvis frame
    assert kin.reachable(c, "right", [0.40, -0.18, counter], "top")[0]
    assert kin.reachable(c, "left", [0.40, 0.18, counter], "side")[0]
    assert not kin.reachable(c, "right", [0.75, -0.18, counter], "top")[0]      # G1 arm: no 0.75 m reach (G2: 1.2 m)


