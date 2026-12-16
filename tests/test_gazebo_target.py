"""Tests for the Gazebo target (static rules, live test and export)."""

# zipfile opens the exported archive
import zipfile

# pytest gives us skipping and "raises"
import pytest

# Shared test helpers
from helpers import BROKEN_ARM, GOOD_ARM, REAL_ROBOTS, messages, model_from, real_robots_available
# The functions under test
from urdf_linter.core.loader import load_robot
from urdf_linter.runner import lint_file
from urdf_linter.targets import gazebo_target as gt

# Live tests need a working "gz sdf"; they are skipped on machines without Gazebo
needs_gazebo = pytest.mark.skipif(bool(gt.gazebo_tools_problem()), reason="Gazebo (gz sdf) is not available")
# Real robot tests need the downloaded files
needs_robots = pytest.mark.skipif(not real_robots_available(), reason="run scripts/fetch_robots.py first")

# Building blocks for small test robots
INERTIAL = ('<inertial><mass value="1"/><inertia ixx="0.01" ixy="0" ixz="0" '
            'iyy="0.01" iyz="0" izz="0.01"/></inertial>')


def joint(name, parent, child, joint_type="revolute", limit='lower="-1" upper="1" effort="5" velocity="1"'):
    """Build the XML of one joint."""
    return (
        f'<joint name="{name}" type="{joint_type}"><parent link="{parent}"/><child link="{child}"/>'
        f'<axis xyz="0 0 1"/><limit {limit}/></joint>'
    )


def run(model):
    """Run the Gazebo checks and return (dict id -> result, extras)."""
    extras = {}
    results = {r.check_id: r for r in gt.run_gazebo_checks(model, extras)}
    return results, extras


# ---------------------------------------------------------------------------
# Static rules (need no Gazebo)
# ---------------------------------------------------------------------------

def test_root_not_called_world_is_a_free_body():
    # Gazebo does not bolt the robot down, MuJoCo does
    result = gt.check_base(model_from(f'<link name="base_link">{INERTIAL}</link><link name="b">{INERTIAL}</link>' + joint("j", "base_link", "b")))
    assert result.status() == "WARN"
    assert "not bolted down" in messages(result)


def test_root_called_world_is_fixed():
    model = model_from(f'<link name="world"/><link name="a">{INERTIAL}</link>' + joint("f", "world", "a", "fixed"))
    assert gt.check_base(model).status() == "PASS"


def test_massless_moving_link_is_deleted_with_everything_below():
    # b has no mass: b, its joint and c below it disappear
    model = model_from(
        f'<link name="a">{INERTIAL}</link><link name="b"/><link name="c">{INERTIAL}</link>'
        + joint("j1", "a", "b") + joint("j2", "b", "c")
    )
    result = gt.check_links(model)
    assert result.status() == "FAIL"
    assert len(result.findings) == 1
    assert "'j1' and the 1 link(s) below it" in messages(result)


def test_massless_root_empties_the_model():
    model = model_from(f'<link name="base"/><link name="b">{INERTIAL}</link>' + joint("j", "base", "b"))
    assert "the model arrives EMPTY" in messages(gt.check_links(model))


def test_massless_frame_on_a_fixed_joint_is_fine():
    # tool0 has no mass but is welded to a link with mass
    model = model_from(f'<link name="a">{INERTIAL}</link><link name="tool0"/>' + joint("f", "a", "tool0", "fixed"))
    assert gt.check_links(model).status() == "PASS"


def test_zero_effort_and_velocity_warn():
    model = model_from(
        f'<link name="a">{INERTIAL}</link><link name="b">{INERTIAL}</link>'
        + joint("j", "a", "b", limit='lower="-1" upper="1" effort="0" velocity="0"')
    )
    text = messages(gt.check_joints(model))
    assert "not allowed to apply any force" in text and "not allowed to move" in text


def test_inverted_limits_are_swapped():
    assert "Gazebo swaps the two numbers" in messages(gt.check_joints(load_robot(BROKEN_ARM)))


def test_gazebo_classic_plugin_is_detected():
    model = model_from(
        f'<link name="a">{INERTIAL}</link><link name="b">{INERTIAL}</link>' + joint("j", "a", "b")
        + '<gazebo><plugin name="c" filename="libgazebo_ros_control.so"/></gazebo>'
    )
    result = gt.check_joints(model)
    assert result.status() == "WARN"
    assert "old Gazebo Classic" in messages(result)


def test_no_control_plugin_is_information():
    assert "joints are passive" in messages(gt.check_joints(load_robot(GOOD_ARM)))


def test_ros2_control_tag_counts_as_control():
    model = model_from(
        f'<link name="a">{INERTIAL}</link><link name="b">{INERTIAL}</link>' + joint("j", "a", "b")
        + '<ros2_control name="x" type="system"/>'
    )
    assert "joints are passive" not in messages(gt.check_joints(model))


def test_relative_and_package_mesh_paths():
    mesh = '<collision><geometry><mesh filename="{}"/></geometry></collision>'
    model = model_from(f'<link name="a">{mesh.format("meshes/a.stl")}{mesh.format("package://nowhere/b.stl")}</link>')
    text = messages(gt.check_files(model))
    assert "1 mesh path(s) are relative" in text
    assert "the package folder was not found" in text


def test_live_checks_skip_without_gazebo(monkeypatch):
    # Pretend the gz program does not exist
    monkeypatch.setattr(gt.shutil, "which", lambda name: None)
    results, _ = run(load_robot(GOOD_ARM))
    assert results["gazebo.convert"].status() == "SKIP"
    assert "gz" in results["gazebo.convert"].skip_reason
    # The static rules still ran (the good arm is bolted to "world")
    assert results["gazebo.base"].status() == "PASS"
    assert "bolts the robot down" in messages(results["gazebo.base"])
    # And an export is refused with the same reason
    with pytest.raises(gt.TargetError):
        gt.export_sdf(load_robot(GOOD_ARM), "/tmp/never_written.zip")


# ---------------------------------------------------------------------------
# Live test (needs Gazebo)
# ---------------------------------------------------------------------------

@needs_gazebo
def test_good_arm_converts_validates_and_simulates():
    results, extras = run(load_robot(GOOD_ARM))
    assert results["gazebo.convert"].status() == "PASS"
    assert results["gazebo.valid"].status() == "PASS"
    assert results["gazebo.sim"].status() in ("PASS", "SKIP")
    # The good arm is clean in Gazebo: no warning at all
    assert all(result.status() in ("PASS", "SKIP") for result in results.values())
    # tool0 hangs on a fixed joint and becomes a frame
    assert extras["gazebo"]["frames"] == ["tool0"]
    assert extras["gazebo"]["links"] == ["base_link", "link1", "link2", "link3"]
    # Gazebo keeps the base mass, unlike MuJoCo
    assert extras["gazebo"]["mass_sdf"] == pytest.approx(9.5)


@needs_gazebo
def test_broken_arm_shows_gazebos_own_messages():
    results, _ = run(load_robot(BROKEN_ARM))
    text = messages(results["gazebo.convert"])
    assert "switching the two" in text
    assert "link1 has invalid inertia" in text
    assert results["gazebo.valid"].status() == "FAIL"
    assert results["gazebo.sim"].status() == "SKIP"
    # A model the validator rejects is not exported
    with pytest.raises(gt.TargetError, match="validator rejects"):
        gt.export_sdf(load_robot(BROKEN_ARM), "/tmp/never_written.zip")


@needs_gazebo
def test_massless_link_is_really_dropped_by_gazebo():
    # The static prediction and the live result must agree
    model = model_from(
        f'<link name="a">{INERTIAL}</link><link name="b"/><link name="c">{INERTIAL}</link>'
        + joint("j1", "a", "b") + joint("j2", "b", "c")
    )
    results, extras = run(model)
    assert extras["gazebo"]["dropped"] == ["b", "c"]
    assert results["gazebo.convert"].status() == "FAIL"


@needs_gazebo
def test_massless_root_really_gives_an_empty_model():
    model = model_from(f'<link name="base"/><link name="b">{INERTIAL}</link>' + joint("j", "base", "b"))
    results, extras = run(model)
    assert extras["gazebo"]["links"] == []
    assert "NO links at all" in messages(results["gazebo.convert"])
    with pytest.raises(gt.TargetError, match="no links"):
        gt.export_sdf(model, "/tmp/never_written.zip")


@needs_gazebo
def test_lint_file_with_both_targets():
    report = lint_file(GOOD_ARM, targets=["mujoco", "gazebo"])
    ids = [check.check_id for check in report.checks]
    assert "gazebo.convert" in ids and "mujoco.files" in ids


@needs_gazebo
def test_export_contains_a_valid_sdf(tmp_path):
    archive_path = gt.export_sdf(load_robot(GOOD_ARM), str(tmp_path / "out.zip"), notes="hello")
    with zipfile.ZipFile(archive_path) as archive:
        assert sorted(archive.namelist()) == ["CONVERSION_NOTES.txt", "model.sdf"]
        archive.extractall(tmp_path)
    # Independent confirmation by Gazebo's validator
    code, output, _ = gt.run_gz(["sdf", "-k", str(tmp_path / "model.sdf")])
    assert code == 0 and "Valid" in output


# ---------------------------------------------------------------------------
# Real robots
# ---------------------------------------------------------------------------

@pytest.mark.robots
@needs_robots
@needs_gazebo
def test_ur5e_in_gazebo():
    results, extras = run(load_robot(REAL_ROBOTS["ur5e"]))
    # Root is "world": fixed, nothing dropped, full mass kept
    assert results["gazebo.base"].status() == "PASS"
    assert extras["gazebo"]["dropped"] == []
    assert extras["gazebo"]["mass_sdf"] == pytest.approx(21.7)
    assert len(extras["gazebo"]["links"]) == 7
    assert results["gazebo.sim"].status() in ("PASS", "SKIP")


@pytest.mark.robots
@needs_robots
@needs_gazebo
def test_fanuc_arrives_empty_in_gazebo():
    results, extras = run(load_robot(REAL_ROBOTS["fanuc_m710ic"]))
    # No link has mass: predicted by the static rule, confirmed by Gazebo
    assert "the model arrives EMPTY" in messages(results["gazebo.links"])
    assert extras["gazebo"]["links"] == []
    assert results["gazebo.valid"].status() == "FAIL"


@pytest.mark.robots
@needs_robots
def test_iiwa7_uses_a_gazebo_classic_plugin():
    assert "old Gazebo Classic" in messages(gt.check_joints(load_robot(REAL_ROBOTS["iiwa7"])))


@needs_gazebo
def test_simulation_is_skipped_when_only_the_converter_is_installed(monkeypatch):
    # Pretend "gz sim" is missing, as in the Docker image
    monkeypatch.setattr(gt, "gazebo_has_simulator", lambda: False)
    results, _ = run(load_robot(GOOD_ARM))
    assert results["gazebo.convert"].status() == "PASS"
    assert results["gazebo.sim"].status() == "SKIP"
    assert "not installed" in results["gazebo.sim"].skip_reason
