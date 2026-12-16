"""Tests for loading files and for the tree structure checks."""

# pytest gives us "raises" to test for expected errors
import pytest

# Shared test helpers
from helpers import BROKEN_ARM, GOOD_ARM, XACRO_ARM, messages, model_from
# The functions under test
from urdf_linter.core import loader
from urdf_linter.checks.structure import check_names, check_tree
from urdf_linter.cli import main
from urdf_linter.runner import lint_file


# ---------------------------------------------------------------------------
# Loading
# ---------------------------------------------------------------------------

def test_load_plain_urdf():
    # The good arm has 6 links (with "world") and 5 joints
    model = loader.load_robot(GOOD_ARM)
    assert model.robot.name == "good_arm"
    assert len(model.links()) == 6
    assert len(model.joints()) == 5


def test_load_xacro_expands_macros():
    # The xacro file creates two links through a macro
    model = loader.load_robot(XACRO_ARM)
    assert model.link_names() == ["world", "base_link", "arm_link", "tool0"]
    # The macro calculated the mass from a property
    assert model.get_link("arm_link").inertial.mass == 1.0


def test_missing_file_raises_load_error():
    # A file that does not exist must give a clear error
    with pytest.raises(loader.LoadError):
        loader.load_robot("/does/not/exist.urdf")


def test_bad_xml_raises_load_error():
    # Text that is not XML must give a clear error, not a crash
    with pytest.raises(loader.LoadError):
        loader.load_robot_from_text("<robot><link name='a'>")


def test_macro_library_is_not_a_robot(tmp_path):
    # A xacro file with only a macro has no links
    path = tmp_path / "macros.xacro"
    path.write_text(
        '<robot xmlns:xacro="http://www.ros.org/wiki/xacro">'
        '<xacro:macro name="m" params="n"><link name="${n}"/></xacro:macro>'
        "</robot>"
    )
    with pytest.raises(loader.NotARobot):
        loader.load_robot(str(path))


def test_find_robot_files_walks_folders(tmp_path):
    # Create a small folder tree with robot files and other files
    (tmp_path / "sub").mkdir()
    (tmp_path / "a.urdf").write_text("x")
    (tmp_path / "sub" / "b.xacro").write_text("x")
    (tmp_path / "notes.txt").write_text("x")
    # Only the two robot files must be found
    found = loader.find_robot_files([str(tmp_path)])
    assert [f.split("/")[-1] for f in found] == ["a.urdf", "b.xacro"]


def test_resolve_mesh_path_styles(tmp_path):
    # Build a fake ROS package: folder with package.xml and a mesh
    package = tmp_path / "my_robot"
    (package / "urdf").mkdir(parents=True)
    (package / "meshes").mkdir()
    (package / "package.xml").write_text("<package><name>my_robot</name></package>")
    # package:// paths are resolved by walking up to the package.xml
    resolved = loader.resolve_mesh_path(
        "package://my_robot/meshes/a.stl", str(package / "urdf")
    )
    assert resolved == str(package / "meshes" / "a.stl")
    # Relative paths are relative to the URDF folder
    assert loader.resolve_mesh_path("b.stl", "/x") == "/x/b.stl"
    # file:// paths lose their prefix
    assert loader.resolve_mesh_path("file:///m/c.stl", "/x") == "/m/c.stl"
    # Unknown packages cannot be resolved
    assert loader.resolve_mesh_path("package://nope_xyz/a.stl", str(tmp_path)) is None


# ---------------------------------------------------------------------------
# Structure checks
# ---------------------------------------------------------------------------

def test_good_arm_structure_passes():
    # Both structure checks pass on the healthy arm
    model = loader.load_robot(GOOD_ARM)
    assert check_names(model).status() == "PASS"
    assert check_tree(model).status() == "PASS"


def test_duplicate_link_name_fails():
    # Two links called "a"
    model = model_from('<link name="a"/><link name="a"/>')
    result = check_names(model)
    assert result.status() == "FAIL"
    assert "used 2 times" in messages(result)


def test_joint_to_unknown_link_fails():
    # The joint points at a link that does not exist
    model = model_from(
        '<link name="a"/>'
        '<joint name="j" type="fixed"><parent link="a"/><child link="ghost"/></joint>'
    )
    result = check_tree(model)
    assert result.status() == "FAIL"
    assert "'ghost' does not exist" in messages(result)


def test_two_roots_fail():
    # Two links without any joint are two separate robots
    model = model_from('<link name="a"/><link name="b"/>')
    result = check_tree(model)
    assert "2 root links" in messages(result)


def test_loop_fails():
    # a -> b -> a is a loop, so there is no root
    model = model_from(
        '<link name="a"/><link name="b"/>'
        '<joint name="j1" type="fixed"><parent link="a"/><child link="b"/></joint>'
        '<joint name="j2" type="fixed"><parent link="b"/><child link="a"/></joint>'
    )
    assert "no root link" in messages(check_tree(model))


def test_link_with_two_parents_fails():
    # Link c is the child of two joints
    model = model_from(
        '<link name="a"/><link name="b"/><link name="c"/>'
        '<joint name="j1" type="fixed"><parent link="a"/><child link="b"/></joint>'
        '<joint name="j2" type="fixed"><parent link="a"/><child link="c"/></joint>'
        '<joint name="j3" type="fixed"><parent link="b"/><child link="c"/></joint>'
    )
    assert "child of 2 joints" in messages(check_tree(model))


# ---------------------------------------------------------------------------
# Command line
# ---------------------------------------------------------------------------

def test_cli_returns_zero_for_good_file(capsys):
    # Exit code 0 and a summary line for the healthy arm
    assert main([GOOD_ARM]) == 0
    assert "1 of 1 file(s) passed" in capsys.readouterr().out


def test_cli_returns_one_for_unreadable_file(tmp_path, capsys):
    # A file with broken XML must fail the run
    bad = tmp_path / "bad.urdf"
    bad.write_text("<robot><link")
    assert main([str(bad)]) == 1
    assert "FAIL" in capsys.readouterr().out


def test_cli_with_no_files_is_ok(tmp_path):
    # An empty folder is not an error (needed for pre-commit)
    assert main([str(tmp_path)]) == 0


def test_lint_file_skips_macro_library(tmp_path):
    # A macro-only xacro file gives an INFO, not an error
    path = tmp_path / "macros.xacro"
    path.write_text('<robot xmlns:xacro="http://www.ros.org/wiki/xacro"/>')
    report = lint_file(str(path))
    assert report.passed()
    assert "skipped" in report.checks[0].findings[0].message


def test_robot_without_name_gives_warning():
    # A missing robot name must not crash the loader, only warn
    model = loader.load_robot_from_text('<robot><link name="a"/></robot>')
    result = check_names(model)
    assert result.status() == "WARN"
    assert "no name" in messages(result)
