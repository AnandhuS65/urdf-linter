"""Tests on real industrial robots (Universal Robots, Fanuc, KUKA).

The robot files are not part of this repository.  Download them once with
    ~/ros_venv/bin/python scripts/fetch_robots.py
Without them, every test in this file is skipped.
"""

# pytest gives us markers and skipping
import pytest

# Shared test helpers
from helpers import REAL_ROBOTS, real_robots_available
# Severity constants and the function under test
from urdf_linter.core.results import ERROR, WARN
from urdf_linter.runner import lint_file

# Mark every test in this file and skip them all when the files are missing
pytestmark = [
    pytest.mark.robots,
    pytest.mark.skipif(not real_robots_available(), reason="run scripts/fetch_robots.py first"),
]


def findings_of(report, check_id):
    """Return the findings of one check of a report."""
    return [f for check in report.checks if check.check_id == check_id for f in check.findings]


@pytest.mark.parametrize("name", ["ur3e", "ur5e", "ur10e"])
def test_universal_robots_are_completely_clean(name):
    # The official UR descriptions are well made: no errors and no warnings.
    # A warning here would be a false alarm of the linter.
    report = lint_file(REAL_ROBOTS[name])
    assert report.count(ERROR) == 0
    assert report.count(WARN) == 0


@pytest.mark.parametrize("name,reach", [("ur3e", 0.5), ("ur5e", 0.85), ("ur10e", 1.3)])
def test_universal_robots_reach_matches_the_data_sheet(name, reach):
    # Data sheet reach: UR3e 0.5 m, UR5e 0.85 m, UR10e 1.3 m, measured from
    # the shoulder.  Our number is measured from the base on the floor, so it
    # is somewhat bigger, but never smaller and never more than 0.3 m bigger.
    measured = lint_file(REAL_ROBOTS[name]).extras["reach"]["max_reach"]
    assert reach <= measured <= reach + 0.3


def test_universal_robot_tip_is_tool0():
    # UR has three end frames (tool0, flange, ft_frame); tool0 is the tool
    assert lint_file(REAL_ROBOTS["ur5e"]).extras["reach"]["tip"] == "tool0"


def test_fanuc_has_no_mass_and_no_effort():
    # The public Fanuc file has no <inertial> on any link and effort="0":
    # six warnings each, and no errors
    report = lint_file(REAL_ROBOTS["fanuc_m710ic"])
    assert report.count(ERROR) == 0
    assert len(findings_of(report, "inertia.mass")) == 6
    assert len(findings_of(report, "joints.limits")) == 6


def test_iiwa7_loads_its_meshes_from_the_parent_folder():
    # The iiwa7 file writes mesh paths relative to the folder above the URDF.
    # The linter must find them (warning), not report them missing (error).
    report = lint_file(REAL_ROBOTS["iiwa7"])
    assert report.count(ERROR) == 0
    messages = [f.message for f in findings_of(report, "geometry.meshes")]
    assert any("not found next to the URDF" in message for message in messages)
    # 7 joints in the chain: this is the 7-DOF robot of the test set
    assert report.extras["reach"]["dof"] == 7


@pytest.mark.parametrize("name", sorted(REAL_ROBOTS))
def test_every_real_robot_is_solved_by_ik(name):
    # At least 90 % of the reachable targets must be found again
    assert lint_file(REAL_ROBOTS[name]).extras["ik_success_rate"] >= 0.9
