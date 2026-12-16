"""Tests for the mass and inertia checks."""

# Shared test helpers
from helpers import BROKEN_ARM, GOOD_ARM, XACRO_ARM, messages, model_from
# The functions under test
from urdf_linter.checks import inertia as ci
from urdf_linter.core.loader import load_robot


def link_xml(mass="1.0", inertia='ixx="0.01" ixy="0" ixz="0" iyy="0.01" iyz="0" izz="0.01"',
             shape='<box size="0.2 0.2 0.2"/>'):
    """Build the XML of one link called "a" with the given values."""
    return (
        f'<link name="a"><inertial><mass value="{mass}"/><inertia {inertia}/></inertial>'
        f"<collision><geometry>{shape}</geometry></collision></link>"
    )


def test_good_examples_pass_all_inertia_checks():
    # Both healthy example robots must pass every inertia check
    for path in (GOOD_ARM, XACRO_ARM):
        for result in ci.run_inertia_checks(load_robot(path)):
            assert result.status() == "PASS", f"{path}: {messages(result)}"


def test_zero_and_negative_mass_fail():
    # Mass 0 and mass -1 are both impossible
    for mass in ("0", "-1"):
        result = ci.check_mass(model_from(link_xml(mass=mass)))
        assert result.status() == "FAIL"


def test_massless_link_on_moving_joint_warns():
    # Link b has no inertial but sits on a revolute joint
    model = model_from(
        link_xml() + '<link name="b"/>'
        '<joint name="j" type="revolute"><parent link="a"/><child link="b"/>'
        '<limit lower="0" upper="1" effort="1" velocity="1"/></joint>'
    )
    assert ci.check_mass(model).status() == "WARN"


def test_massless_link_on_fixed_joint_is_fine():
    # Frames such as tool0 are massless on purpose
    model = model_from(
        link_xml() + '<link name="b"/>'
        '<joint name="j" type="fixed"><parent link="a"/><child link="b"/></joint>'
    )
    assert ci.check_mass(model).status() == "PASS"


def test_negative_diagonal_is_not_positive_definite():
    # A negative moment of inertia is impossible
    inertia = 'ixx="-0.01" ixy="0" ixz="0" iyy="0.01" iyz="0" izz="0.01"'
    result = ci.check_positive_definite(model_from(link_xml(inertia=inertia)))
    assert "not positive definite" in messages(result)


def test_large_off_diagonal_is_not_positive_definite():
    # All diagonal values are positive, but ixy is bigger than them
    inertia = 'ixx="0.01" ixy="0.05" ixz="0" iyy="0.01" iyz="0" izz="0.01"'
    result = ci.check_positive_definite(model_from(link_xml(inertia=inertia)))
    assert result.status() == "FAIL"


def test_triangle_inequality_violation_fails():
    # 0.001 + 0.001 < 1.0, no real body has such moments
    inertia = 'ixx="0.001" ixy="0" ixz="0" iyy="0.001" iyz="0" izz="1.0"'
    result = ci.check_positive_definite(model_from(link_xml(inertia=inertia)))
    assert "triangle inequality" in messages(result)


def test_thin_plate_is_allowed():
    # A flat plate has Ixx + Iyy == Izz exactly, this must not be an error
    inertia = 'ixx="0.01" ixy="0" ixz="0" iyy="0.01" iyz="0" izz="0.02"'
    result = ci.check_positive_definite(model_from(link_xml(inertia=inertia)))
    assert result.status() == "PASS"


def test_inertia_in_wrong_units_warns():
    # 100 kg*m^2 for a 1 kg cube of 20 cm is far too much
    inertia = 'ixx="100" ixy="0" ixz="0" iyy="100" iyz="0" izz="100"'
    result = ci.check_inertia_plausible(model_from(link_xml(inertia=inertia)))
    assert "too large" in messages(result)


def test_placeholder_inertia_warns():
    # 1e-9 is a typical "I will fill this in later" value
    inertia = 'ixx="1e-9" ixy="0" ixz="0" iyy="1e-9" iyz="0" izz="1e-9"'
    result = ci.check_inertia_plausible(model_from(link_xml(inertia=inertia)))
    assert "too small" in messages(result)


def test_mass_ratio_warns():
    # 500 kg next to 1 kg is a ratio of 500:1
    model = model_from(
        link_xml(mass="500").replace('name="a"', 'name="heavy"') + link_xml()
        + '<joint name="j" type="fixed"><parent link="heavy"/><child link="a"/></joint>'
    )
    result = ci.check_mass_ratio(model)
    assert result.status() == "WARN"
    assert "500:1" in messages(result)


def test_broken_arm_is_caught():
    # The broken example must trip three different inertia checks
    results = {r.check_id: r for r in ci.run_inertia_checks(load_robot(BROKEN_ARM))}
    assert results["inertia.positive_definite"].status() == "FAIL"
    assert results["inertia.plausible"].status() == "WARN"
    assert results["inertia.mass_ratio"].status() == "WARN"


def test_all_zero_inertial_on_fixed_frame_only_warns():
    # A frame link with mass 0 and inertia 0 on a fixed joint is harmless
    zero = 'ixx="0" ixy="0" ixz="0" iyy="0" iyz="0" izz="0"'
    model = model_from(
        link_xml()
        + f'<link name="frame"><inertial><mass value="0"/><inertia {zero}/></inertial></link>'
        '<joint name="j" type="fixed"><parent link="a"/><child link="frame"/></joint>'
    )
    # One warning from the mass check, nothing from the validity check
    assert ci.check_mass(model).status() == "WARN"
    assert ci.check_positive_definite(model).status() == "PASS"


def test_all_zero_inertial_on_moving_link_is_still_an_error():
    # The same zeros on a link that moves are a real problem
    zero = 'ixx="0" ixy="0" ixz="0" iyy="0" iyz="0" izz="0"'
    model = model_from(
        link_xml()
        + f'<link name="b"><inertial><mass value="0"/><inertia {zero}/></inertial></link>'
        '<joint name="j" type="continuous"><parent link="a"/><child link="b"/></joint>'
    )
    assert ci.check_mass(model).status() == "FAIL"
