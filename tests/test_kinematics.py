"""Tests for forward / inverse kinematics and the kinematic checks."""

# math for pi
import math

# numpy for comparing arrays
import numpy as np

# Shared test helpers
from helpers import BROKEN_ARM, GOOD_ARM, XACRO_ARM, messages, model_from
# The functions under test
from urdf_linter.checks import kinematics as ck
from urdf_linter.core.kinematics import Kinematics, rotation_about_axis
from urdf_linter.core.loader import load_robot
from urdf_linter.runner import lint_file

# A box link used to build small test robots
BOX = '<collision><geometry><box size="0.1 0.1 0.1"/></geometry></collision>'


def good_arm():
    """Return the kinematics object of the healthy example arm."""
    return Kinematics(load_robot(GOOD_ARM))


# ---------------------------------------------------------------------------
# Forward kinematics
# ---------------------------------------------------------------------------

def test_rotation_about_z_by_90_degrees():
    # Rotating the x axis by 90 degrees around z gives the y axis
    rotated = rotation_about_axis(np.array([0.0, 0.0, 1.0]), math.pi / 2) @ [1, 0, 0, 1]
    assert np.allclose(rotated[:3], [0, 1, 0])


def test_home_pose_of_good_arm():
    # At home the arm points straight up: 0.1 + 0.3 + 0.4 + 0.3 = 1.1 m
    kin = good_arm()
    tool = kin.forward(kin.home_config())["tool0"][:3, 3]
    assert np.allclose(tool, [0, 0, 1.1])


def test_shoulder_bent_by_90_degrees():
    # Bending joint2 by +90 deg around y tips the upper arm onto the +x axis:
    # the shoulder is at z = 0.4 and 0.7 m of arm now point along x
    kin = good_arm()
    tool = kin.forward(np.array([0.0, math.pi / 2, 0.0]))["tool0"][:3, 3]
    assert np.allclose(tool, [0.7, 0, 0.4])


def test_prismatic_joint_slides_along_axis():
    # A sliding joint along x moved by 0.25 m
    model = model_from(
        '<link name="a"/><link name="b"/>'
        '<joint name="j" type="prismatic"><parent link="a"/><child link="b"/>'
        '<axis xyz="1 0 0"/><limit lower="0" upper="1" effort="1" velocity="1"/></joint>'
    )
    pose = Kinematics(model).forward(np.array([0.25]))["b"]
    assert np.allclose(pose[:3, 3], [0.25, 0, 0])


def test_mimic_joint_follows_its_leader():
    # Joint m copies joint j with multiplier 2
    model = model_from(
        '<link name="a"/><link name="b"/><link name="c"/>'
        '<joint name="j" type="prismatic"><parent link="a"/><child link="b"/>'
        '<axis xyz="1 0 0"/><limit lower="0" upper="1" effort="1" velocity="1"/></joint>'
        '<joint name="m" type="prismatic"><parent link="a"/><child link="c"/>'
        '<axis xyz="1 0 0"/><limit lower="0" upper="2" effort="1" velocity="1"/>'
        '<mimic joint="j" multiplier="2"/></joint>'
    )
    kin = Kinematics(model)
    # Only j is a free joint, m is driven by it
    assert kin.movable_names == ["j"]
    assert np.allclose(kin.forward(np.array([0.3]))["c"][:3, 3], [0.6, 0, 0])


def test_home_config_respects_limits():
    # Limits 0.5 .. 1.0 do not contain 0, so home becomes 0.5
    model = model_from(
        '<link name="a"/><link name="b"/>'
        '<joint name="j" type="revolute"><parent link="a"/><child link="b"/>'
        '<axis xyz="0 0 1"/><limit lower="0.5" upper="1.0" effort="1" velocity="1"/></joint>'
    )
    assert np.allclose(Kinematics(model).home_config(), [0.5])


def test_random_configs_are_inside_limits_and_repeatable():
    # All samples are inside the limits and the same seed gives the same result
    kin = good_arm()
    configs = kin.random_configs(200)
    for column, (lower, upper) in enumerate(kin.ranges):
        assert configs[:, column].min() >= lower
        assert configs[:, column].max() <= upper
    assert np.array_equal(configs, kin.random_configs(200))


# ---------------------------------------------------------------------------
# Jacobian and inverse kinematics
# ---------------------------------------------------------------------------

def test_jacobian_matches_finite_differences():
    # Compare the formula with "move each joint a tiny bit and look"
    kin = good_arm()
    config = np.array([0.3, -0.7, 1.1])
    jacobian = kin.position_jacobian(config, "tool0")
    step = 1e-6
    for column in range(3):
        # Move one joint by a tiny step
        moved = config.copy()
        moved[column] += step
        # Tip velocity = change of position / step
        numeric = (kin.forward(moved)["tool0"][:3, 3] - kin.forward(config)["tool0"][:3, 3]) / step
        assert np.allclose(jacobian[:, column], numeric, atol=1e-5)


def test_ik_finds_a_known_reachable_point():
    # The target comes from FK, so a solution exists
    kin = good_arm()
    target = kin.forward(np.array([0.5, 0.8, -0.6]))["tool0"][:3, 3]
    config, success = kin.solve_ik(target, "tool0", np.array([0.1, 0.1, 0.1]))
    assert success
    # The solution really puts the tool at the target (within 1 mm)
    assert np.linalg.norm(kin.forward(config)["tool0"][:3, 3] - target) < 1e-3


def test_ik_reports_failure_for_unreachable_point():
    # 10 m away is far outside the 1.1 m reach of the arm
    kin = good_arm()
    _, success = kin.solve_ik(np.array([10.0, 0, 0]), "tool0", kin.home_config())
    assert not success


def test_main_tip_is_the_tool():
    # The leaf with the longest chain is the tool frame
    assert good_arm().main_tip() == "tool0"


# ---------------------------------------------------------------------------
# Kinematic checks
# ---------------------------------------------------------------------------

def test_good_examples_pass_kinematic_checks():
    # Both healthy example robots must pass all kinematic checks
    for path in (GOOD_ARM, XACRO_ARM):
        extras = {}
        for result in ck.run_kinematic_checks(load_robot(path), extras):
            assert result.status() == "PASS", f"{path}: {messages(result)}"
        # The reach data for the picture was stored
        assert extras["reach"]["points"].shape == (ck.REACH_SAMPLES, 3)
        assert extras["ik_success_rate"] == 1.0


def test_good_arm_reach_is_the_arm_length():
    # The reach can never be more than the 1.1 m of the stretched arm
    extras = {}
    ck.run_kinematic_checks(load_robot(GOOD_ARM), extras)
    assert 1.0 < extras["reach"]["max_reach"] <= 1.1 + 1e-9


def test_broken_arm_collides_with_itself():
    # The camera sits inside the base
    model = load_robot(BROKEN_ARM)
    result = ck.check_self_collision(model, Kinematics(model))
    assert result.status() == "FAIL"
    assert "base_link <-> camera" in messages(result)


def test_rigid_groups_merge_fixed_joints():
    # link3 and tool0 are welded together, link2 is separate
    groups = ck.rigid_groups(load_robot(GOOD_ARM))
    assert groups["link3"] == groups["tool0"]
    assert groups["link2"] != groups["link3"]


def test_overlap_of_neighbours_and_welded_links_is_ignored():
    # a-b overlap through a revolute joint, b-c overlap through a fixed joint
    model = model_from(
        f'<link name="a">{BOX}</link><link name="b">{BOX}</link><link name="c">{BOX}</link>'
        '<joint name="j1" type="continuous"><parent link="a"/><child link="b"/><axis xyz="0 0 1"/></joint>'
        '<joint name="j2" type="fixed"><parent link="b"/><child link="c"/></joint>'
    )
    # c is welded to b, and b is a neighbour of a, so nothing is reported
    assert ck.check_self_collision(model, Kinematics(model)).status() == "PASS"


def test_overlap_two_joints_apart_is_reported():
    # a and c sit at the same place but are separated by two moving joints
    model = model_from(
        f'<link name="a">{BOX}</link><link name="b"/><link name="c">{BOX}</link>'
        '<joint name="j1" type="continuous"><parent link="a"/><child link="b"/><axis xyz="0 0 1"/></joint>'
        '<joint name="j2" type="continuous"><parent link="b"/><child link="c"/><axis xyz="0 1 0"/></joint>'
    )
    result = ck.check_self_collision(model, Kinematics(model))
    assert "a <-> c" in messages(result)
    # Two identical 10 cm cubes share 1000 cm^3
    assert "1000.0 cm^3" in messages(result)


def test_touching_boxes_are_not_a_collision():
    # c sits exactly on top of a (faces touch, no shared volume)
    model = model_from(
        f'<link name="a">{BOX}</link><link name="b"/><link name="c">{BOX}</link>'
        '<joint name="j1" type="continuous"><parent link="a"/><child link="b"/><axis xyz="0 0 1"/></joint>'
        '<joint name="j2" type="continuous"><parent link="b"/><child link="c"/>'
        '<origin xyz="0 0 0.1"/><axis xyz="0 1 0"/></joint>'
    )
    assert ck.check_self_collision(model, Kinematics(model)).status() == "PASS"


def test_robot_without_joints_gives_info_only():
    # A single link has no workspace, but that is not an error
    model = model_from(f'<link name="a">{BOX}</link>')
    for result in ck.run_kinematic_checks(model, {}):
        assert result.status() == "PASS"


def test_kinematics_skipped_for_broken_tree(tmp_path):
    # Two root links: the kinematic checks must be skipped, not crash
    path = tmp_path / "split.urdf"
    path.write_text('<robot name="r"><link name="a"/><link name="b"/></robot>')
    report = lint_file(str(path))
    statuses = {check.check_id: check.status() for check in report.checks}
    assert statuses["structure.tree"] == "FAIL"
    assert statuses["kinematics.self_collision"] == "SKIP"


def test_tool0_is_preferred_among_equal_tips():
    # Two end frames after the same joint: "tool0" wins over "other"
    model = model_from(
        '<link name="a"/><link name="b"/><link name="other"/><link name="tool0"/>'
        '<joint name="j" type="continuous"><parent link="a"/><child link="b"/><axis xyz="0 0 1"/></joint>'
        '<joint name="f1" type="fixed"><parent link="b"/><child link="other"/></joint>'
        '<joint name="f2" type="fixed"><parent link="b"/><child link="tool0"/></joint>'
    )
    assert Kinematics(model).main_tip() == "tool0"
