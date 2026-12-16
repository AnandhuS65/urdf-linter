"""Tests for the MuJoCo target (static rules, live test and export)."""

# zipfile opens the exported archive
import zipfile

# pytest gives us skipping and "raises"
import pytest
# trimesh creates test mesh files
import trimesh

# The whole file needs MuJoCo; without it all tests are skipped
mujoco = pytest.importorskip("mujoco")

# Shared test helpers
from helpers import BROKEN_ARM, GOOD_ARM, REAL_ROBOTS, messages, model_from, real_robots_available
# The functions under test
from urdf_linter.cli import main
from urdf_linter.core.loader import load_robot
from urdf_linter.runner import lint_file
from urdf_linter.targets import mujoco_target as mt

# Building blocks for small test robots
BOX = '<geometry><box size="0.1 0.1 0.1"/></geometry>'
INERTIAL = ('<inertial><mass value="1"/><inertia ixx="0.01" ixy="0" ixz="0" '
            'iyy="0.01" iyz="0" izz="0.01"/></inertial>')


def joint(name, parent, child, joint_type="revolute", limit='lower="-1" upper="1"', extra=""):
    """Build the XML of one joint."""
    return (
        f'<joint name="{name}" type="{joint_type}"><parent link="{parent}"/><child link="{child}"/>'
        f'<axis xyz="0 0 1"/><limit {limit} effort="5" velocity="1"/>{extra}</joint>'
    )


def run(model):
    """Run the MuJoCo checks and return (dict id -> result, extras)."""
    extras = {}
    results = {r.check_id: r for r in mt.run_mujoco_checks(model, extras)}
    return results, extras


# ---------------------------------------------------------------------------
# Live test on the example robots
# ---------------------------------------------------------------------------

def test_good_arm_loads_and_steps():
    # The healthy arm loads, has three moving bodies and simulates cleanly
    results, extras = run(load_robot(GOOD_ARM))
    assert results["mujoco.load"].status() == "PASS"
    assert results["mujoco.step"].status() == "PASS"
    assert extras["mujoco"]["loaded"] is True
    assert extras["mujoco"]["bodies"] == ["link1", "link2", "link3"]
    # world and base_link (welded to the ground) and tool0 (fixed frame) are merged away
    assert extras["mujoco"]["merged_links"] == ["world", "base_link", "tool0"]
    # The good arm is clean in MuJoCo: no warning at all
    assert all(result.status() == "PASS" for result in results.values())


def test_good_arm_base_mass_is_reported_as_lost():
    # The 5 kg base is welded to the world: 9.5 kg in the URDF, 4.5 in MuJoCo
    results, extras = run(load_robot(GOOD_ARM))
    assert "9.50 kg in the URDF, 4.50 kg in MuJoCo (the difference is the welded base)" in messages(results["mujoco.mass"])
    # A welded base is normal for a bolted-down arm: information, not a warning
    assert results["mujoco.mass"].status() == "PASS"
    rows = {row["body"]: row for row in extras["mujoco"]["mass_table"]}
    assert rows["world"]["note"] == "welded to world"
    assert rows["world"]["links"] == ["world", "base_link"]
    assert rows["link1"]["mujoco"] == pytest.approx(2.0)


def test_broken_arm_is_refused_with_mujocos_own_message():
    # MuJoCo names the link with the impossible inertia
    results, extras = run(load_robot(BROKEN_ARM))
    assert results["mujoco.load"].status() == "FAIL"
    assert "positive eigenvalues" in messages(results["mujoco.load"])
    # The remaining live checks cannot run
    assert results["mujoco.contacts"].status() == "SKIP"
    assert extras["mujoco"]["loaded"] is False


# ---------------------------------------------------------------------------
# Static rules, each confirmed by the live test
# ---------------------------------------------------------------------------

def test_massless_link_with_shape_gets_an_invented_mass():
    # b has no <inertial> but a 10 cm cube: MuJoCo makes it 1 kg of water
    model = model_from(f'<link name="a">{INERTIAL}</link><link name="b"><collision>{BOX}</collision></link>'
                       + joint("j", "a", "b"))
    results, extras = run(model)
    assert "invents one" in messages(results["mujoco.mass"])
    assert "about 1.0 kg" in messages(results["mujoco.mass"])
    # The live model confirms the prediction
    rows = {row["body"]: row for row in extras["mujoco"]["mass_table"]}
    assert rows["b"]["mujoco"] == pytest.approx(1.0)


def test_massless_link_without_shape_is_refused():
    # No mass and nothing to compute it from: static error and load error
    model = model_from(f'<link name="a">{INERTIAL}</link><link name="b"/>' + joint("j", "a", "b"))
    results, _ = run(model)
    assert results["mujoco.mass"].status() == "FAIL"
    assert results["mujoco.load"].status() == "FAIL"
    assert "mjMINVAL" in messages(results["mujoco.load"])


def test_dae_collision_mesh_is_an_error():
    # MuJoCo has no reader for COLLADA files
    model = model_from('<link name="a"><collision><geometry><mesh filename="shape.dae"/></geometry></collision></link>')
    assert "cannot read .dae" in messages(mt.check_files(model))
    assert mt.check_files(model).status() == "FAIL"


def test_dae_visual_mesh_is_only_information():
    # Visual shapes are dropped by MuJoCo, so a .dae visual does no harm
    model = model_from('<link name="a"><visual><geometry><mesh filename="shape.dae"/></geometry></visual></link>')
    assert "collision shapes instead of the visual ones" in messages(mt.check_files(model))


def test_package_path_warns():
    # MuJoCo does not know ROS packages
    model = model_from('<link name="a"><collision><geometry><mesh filename="package://p/m.stl"/></geometry></collision></link>')
    result = mt.check_files(model)
    assert result.status() == "WARN"
    assert "does not load in MuJoCo as it is" in messages(result)


def test_inverted_limits_lose_the_limit():
    # MuJoCo keeps the joint but without any limit
    model = model_from(f'<link name="a">{INERTIAL}</link><link name="b">{INERTIAL}</link>'
                       + joint("j", "a", "b", limit='lower="1" upper="-1"'))
    assert "silently removes the limit" in messages(mt.check_joints(model))
    # Confirm with the live model: jnt_limited is 0
    mj_model, _ = mt.load_in_mujoco(model)
    assert not mj_model.jnt_limited[0]


def test_mimic_joint_becomes_an_equality_constraint():
    # One mimic joint gives one equality constraint in MuJoCo
    model = model_from(
        f'<link name="a">{INERTIAL}</link><link name="b">{INERTIAL}</link><link name="c">{INERTIAL}</link>'
        + joint("j", "a", "b") + joint("m", "a", "c", extra='<mimic joint="j" multiplier="2"/>')
    )
    assert "equality constraint" in messages(mt.check_joints(model))
    mj_model, _ = mt.load_in_mujoco(model)
    assert mj_model.neq == 1


def test_contact_between_base_and_first_link_is_explained():
    # Base and first link overlap; the base becomes part of the world
    model = model_from(
        f'<link name="base">{INERTIAL}<collision>{BOX}</collision></link>'
        f'<link name="arm">{INERTIAL}<collision>{BOX}</collision></link>'
        + joint("j", "base", "arm")
    )
    results, extras = run(model)
    assert results["mujoco.contacts"].status() == "WARN"
    assert "NOT when the parent is the world" in messages(results["mujoco.contacts"])
    assert extras["mujoco"]["contacts"][0]["a"] == "arm"


def test_live_checks_are_skipped_for_a_broken_tree(tmp_path):
    # Two root links: the live test must be skipped, not crash
    path = tmp_path / "split.urdf"
    path.write_text('<robot name="r"><link name="a"/><link name="b"/></robot>')
    report = lint_file(str(path), targets=["mujoco"])
    statuses = {check.check_id: check.status() for check in report.checks}
    assert statuses["mujoco.load"] == "SKIP"


def test_cli_target_option(capsys):
    # --target mujoco adds the MuJoCo section to the output
    assert main([GOOD_ARM, "--target", "mujoco"]) == 0
    assert "MuJoCo: the robot loads (live test)" in capsys.readouterr().out


# ---------------------------------------------------------------------------
# Export
# ---------------------------------------------------------------------------

def test_export_contains_model_meshes_and_notes(tmp_path):
    # A robot with one mesh file next to the URDF
    trimesh.creation.box(extents=[0.1, 0.1, 0.1]).export(tmp_path / "cube.stl")
    model = model_from(
        f'<link name="a">{INERTIAL}</link>'
        f'<link name="b">{INERTIAL}<collision><geometry><mesh filename="cube.stl"/></geometry></collision></link>'
        + joint("j", "a", "b"),
        path=str(tmp_path / "r.urdf"),
    )
    archive_path = mt.export_mjcf(model, str(tmp_path / "out.zip"), notes="hello")
    with zipfile.ZipFile(archive_path) as archive:
        assert sorted(archive.namelist()) == ["CONVERSION_NOTES.txt", "assets/cube.stl", "test.xml"]
        assert archive.read("CONVERSION_NOTES.txt") == b"hello"
        # Unpack somewhere else and load the model again: it must be portable
        archive.extractall(tmp_path / "unpacked")
    reloaded = mujoco.MjModel.from_xml_path(str(tmp_path / "unpacked" / "test.xml"))
    assert reloaded.nbody == 2 and reloaded.nmesh == 1
    # The model file must not contain the path of this machine
    assert str(tmp_path) not in (tmp_path / "unpacked" / "test.xml").read_text()


def test_export_of_a_robot_mujoco_refuses_raises():
    # The broken arm cannot be exported, and the reason is passed on
    with pytest.raises(mt.TargetError, match="positive eigenvalues"):
        mt.export_mjcf(load_robot(BROKEN_ARM), "/tmp/never_written.zip")


# ---------------------------------------------------------------------------
# Real robots
# ---------------------------------------------------------------------------

needs_robots = pytest.mark.skipif(not real_robots_available(), reason="run scripts/fetch_robots.py first")


@pytest.mark.robots
@needs_robots
def test_ur5e_in_mujoco():
    results, extras = run(load_robot(REAL_ROBOTS["ur5e"]))
    # It loads once the package:// paths are resolved, with six bodies
    assert extras["mujoco"]["loaded"] is True
    assert len(extras["mujoco"]["bodies"]) == 6
    # The 4 kg base is welded to the world: 21.7 kg -> 17.7 kg
    assert "21.70 kg in the URDF, 17.70 kg in MuJoCo" in messages(results["mujoco.mass"])
    # The base and the shoulder are in contact at the start
    assert "shoulder_link <-> world" in messages(results["mujoco.contacts"])
    # The original file would not load because of package:// paths
    assert results["mujoco.files"].status() == "WARN"


@pytest.mark.robots
@needs_robots
def test_fanuc_gets_invented_masses_in_mujoco():
    results, extras = run(load_robot(REAL_ROBOTS["fanuc_m710ic"]))
    # Six links without mass: six warnings and more than 200 kg of "water"
    invented = [f for f in results["mujoco.mass"].findings if "invents one" in f.message]
    assert len(invented) == 6
    assert sum(row["mujoco"] or 0 for row in extras["mujoco"]["mass_table"]) > 200


@pytest.mark.robots
@needs_robots
@pytest.mark.parametrize("name", sorted(REAL_ROBOTS))
def test_every_real_robot_exports_and_reloads(name, tmp_path):
    # The export itself checks that the written file loads again
    archive_path = mt.export_mjcf(load_robot(REAL_ROBOTS[name]), str(tmp_path / "out.zip"))
    with zipfile.ZipFile(archive_path) as archive:
        assert any(entry.startswith("assets/") for entry in archive.namelist())
