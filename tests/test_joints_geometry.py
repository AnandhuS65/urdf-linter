"""Tests for the joint checks and the geometry / mesh checks."""

# trimesh creates the test mesh files
import trimesh

# Shared test helpers
from helpers import BROKEN_ARM, GOOD_ARM, XACRO_ARM, messages, model_from
# The functions under test
from urdf_linter.checks import geometry as cg
from urdf_linter.checks import joints as cj
from urdf_linter.core.loader import load_robot


def joint_xml(axis="0 0 1", limit='<limit lower="-1" upper="1" effort="5" velocity="1"/>',
              joint_type="revolute"):
    """Build two links "a" and "b" with one joint "j" between them."""
    return (
        '<link name="a"/><link name="b"/>'
        f'<joint name="j" type="{joint_type}"><parent link="a"/><child link="b"/>'
        f'<axis xyz="{axis}"/>{limit}</joint>'
    )


def mesh_link_xml(filename, kind="collision", scale=""):
    """Build one link "a" whose visual or collision shape is a mesh file."""
    # Optional scale attribute
    scale_attribute = f' scale="{scale}"' if scale else ""
    return (
        f'<link name="a"><{kind}><geometry>'
        f'<mesh filename="{filename}"{scale_attribute}/>'
        f"</geometry></{kind}></link>"
    )


# ---------------------------------------------------------------------------
# Joints
# ---------------------------------------------------------------------------

def test_good_examples_pass_joint_and_geometry_checks():
    # Both healthy example robots must pass every check of this step
    for path in (GOOD_ARM, XACRO_ARM):
        model = load_robot(path)
        for result in cj.run_joint_checks(model) + cg.run_geometry_checks(model):
            assert result.status() == "PASS", f"{path}: {messages(result)}"


def test_zero_axis_fails():
    # "0 0 0" has no direction
    assert "zero vector" in messages(cj.check_axes(model_from(joint_xml(axis="0 0 0"))))


def test_non_unit_axis_warns():
    # Length 2 instead of 1
    result = cj.check_axes(model_from(joint_xml(axis="0 0 2")))
    assert result.status() == "WARN"
    assert "length 2.0000" in messages(result)


def test_slightly_tilted_axis_warns():
    # About 0.6 degrees away from the z axis
    result = cj.check_axes(model_from(joint_xml(axis="0 0.01 0.99995")))
    assert "tilted" in messages(result)


def test_diagonal_axis_is_allowed():
    # 45 degrees is clearly on purpose, no warning
    result = cj.check_axes(model_from(joint_xml(axis="0.70710678 0.70710678 0")))
    assert result.status() == "PASS"


def test_fixed_joint_axis_is_ignored():
    # Fixed joints do not use their axis at all
    result = cj.check_axes(model_from(joint_xml(axis="0 0 0", joint_type="fixed", limit="")))
    assert result.status() == "PASS"


def test_revolute_without_limit_fails():
    # The URDF standard requires <limit> for revolute joints
    assert "no <limit>" in messages(cj.check_limits(model_from(joint_xml(limit=""))))


def test_continuous_without_limit_is_fine():
    # Continuous joints turn forever and need no limit
    model = model_from(joint_xml(limit="", joint_type="continuous"))
    assert cj.check_limits(model).status() == "PASS"


def test_inverted_limits_fail():
    # lower 1 is above upper -1
    limit = '<limit lower="1" upper="-1" effort="5" velocity="1"/>'
    assert "above upper" in messages(cj.check_limits(model_from(joint_xml(limit=limit))))


def test_zero_velocity_and_effort_warn():
    # Both values are zero: two warnings
    limit = '<limit lower="-1" upper="1" effort="0" velocity="0"/>'
    result = cj.check_limits(model_from(joint_xml(limit=limit)))
    assert result.status() == "WARN"
    assert len(result.findings) == 2


def test_mimic_unknown_joint_fails():
    # The joint copies a joint that does not exist
    limit = '<limit lower="-1" upper="1" effort="5" velocity="1"/><mimic joint="ghost"/>'
    assert "unknown joint 'ghost'" in messages(cj.check_limits(model_from(joint_xml(limit=limit))))


# ---------------------------------------------------------------------------
# Geometry
# ---------------------------------------------------------------------------

def test_visual_without_collision_warns():
    # A visible box with no collision shape
    model = model_from('<link name="a"><visual><geometry><box size="1 1 1"/></geometry></visual></link>')
    assert cg.check_collision_present(model).status() == "WARN"


def test_negative_box_size_fails():
    # A box cannot have a negative side
    model = model_from('<link name="a"><collision><geometry><box size="1 -1 1"/></geometry></collision></link>')
    assert cg.check_primitive_sizes(model).status() == "FAIL"


def test_watertight_mesh_passes(tmp_path):
    # A closed box mesh saved as STL
    trimesh.creation.box(extents=[0.1, 0.2, 0.3]).export(tmp_path / "box.stl")
    model = model_from(mesh_link_xml("box.stl"), path=str(tmp_path / "r.urdf"))
    assert cg.check_meshes(model).status() == "PASS"


def test_missing_mesh_file_fails(tmp_path):
    # The file named in the URDF does not exist
    model = model_from(mesh_link_xml("nope.stl"), path=str(tmp_path / "r.urdf"))
    assert "missing" in messages(cg.check_meshes(model))


def test_unknown_package_only_warns(tmp_path):
    # The ROS package cannot be found: warn, because ROS may not be sourced
    model = model_from(mesh_link_xml("package://no_such_pkg_xyz/a.stl"), path=str(tmp_path / "r.urdf"))
    result = cg.check_meshes(model)
    assert result.status() == "WARN"
    assert "package not found" in messages(result)


def test_package_path_is_resolved(tmp_path):
    # Fake ROS package with package.xml, urdf folder and meshes folder
    package = tmp_path / "my_bot"
    (package / "urdf").mkdir(parents=True)
    (package / "meshes").mkdir()
    (package / "package.xml").write_text("<package><name>my_bot</name></package>")
    trimesh.creation.box(extents=[0.1, 0.1, 0.1]).export(package / "meshes" / "b.stl")
    model = model_from(mesh_link_xml("package://my_bot/meshes/b.stl"),
                       path=str(package / "urdf" / "r.urdf"))
    assert cg.check_meshes(model).status() == "PASS"


def test_open_mesh_is_not_watertight(tmp_path):
    # Remove two triangles from a box, which leaves a hole
    box = trimesh.creation.box(extents=[0.1, 0.1, 0.1])
    box.update_faces([i >= 2 for i in range(len(box.faces))])
    box.export(tmp_path / "open.stl")
    model = model_from(mesh_link_xml("open.stl"), path=str(tmp_path / "r.urdf"))
    assert "not watertight" in messages(cg.check_meshes(model))


def test_open_visual_mesh_is_fine(tmp_path):
    # Holes do not matter for meshes that are only drawn
    box = trimesh.creation.box(extents=[0.1, 0.1, 0.1])
    box.update_faces([i >= 2 for i in range(len(box.faces))])
    box.export(tmp_path / "open.stl")
    model = model_from(mesh_link_xml("open.stl", kind="visual"), path=str(tmp_path / "r.urdf"))
    assert cg.check_meshes(model).status() == "PASS"


def test_millimetre_mesh_warns_and_scale_fixes_it(tmp_path):
    # A 300 "metre" box is really a 300 mm box
    trimesh.creation.box(extents=[100, 200, 300]).export(tmp_path / "mm.stl")
    model = model_from(mesh_link_xml("mm.stl"), path=str(tmp_path / "r.urdf"))
    assert "millimetres" in messages(cg.check_meshes(model))
    # With the right scale the warning disappears
    model = model_from(mesh_link_xml("mm.stl", scale="0.001 0.001 0.001"), path=str(tmp_path / "r.urdf"))
    assert cg.check_meshes(model).status() == "PASS"


def test_garbage_mesh_file_fails(tmp_path):
    # A file that is not a mesh at all
    (tmp_path / "junk.stl").write_text("this is not a mesh")
    model = model_from(mesh_link_xml("junk.stl"), path=str(tmp_path / "r.urdf"))
    assert cg.check_meshes(model).status() == "FAIL"


def test_broken_arm_is_caught():
    # The broken example must trip the axis, limit and collision checks
    model = load_robot(BROKEN_ARM)
    assert cj.check_axes(model).status() == "WARN"
    assert cj.check_limits(model).status() == "FAIL"
    assert cg.check_collision_present(model).status() == "WARN"


def test_mesh_found_in_parent_folder_warns(tmp_path):
    # Layout:  robot/urdf/r.urdf  and  robot/meshes/b.stl
    (tmp_path / "urdf").mkdir()
    (tmp_path / "meshes").mkdir()
    trimesh.creation.box(extents=[0.1, 0.1, 0.1]).export(tmp_path / "meshes" / "b.stl")
    # The URDF says "meshes/b.stl", which is relative to the folder above it
    model = model_from(mesh_link_xml("meshes/b.stl"), path=str(tmp_path / "urdf" / "r.urdf"))
    result = cg.check_meshes(model)
    assert result.status() == "WARN"
    assert "not found next to the URDF" in messages(result)
