"""Runs all checks on one file and collects the results in a FileReport."""

# Loading functions and their error types
from urdf_linter.core.loader import LoadError, NotARobot, load_robot
# Result classes and severity constants
from urdf_linter.core.results import ERROR, INFO, CheckResult, FileReport, Finding
# The structure checks (tree, names)
from urdf_linter.checks.structure import run_structure_checks
# The mass and inertia checks
from urdf_linter.checks.inertia import run_inertia_checks
# The joint axis and joint limit checks
from urdf_linter.checks.joints import run_joint_checks
# The collision shape and mesh file checks
from urdf_linter.checks.geometry import run_geometry_checks
# The kinematic checks (self-collision, reach, IK)
from urdf_linter.checks.kinematics import run_kinematic_checks, skipped_kinematic_checks


def lint_file(path):
    """Load one file, run every check and return a FileReport."""
    # Empty report for this file
    report = FileReport(path=path)
    # The "load" check tells the user whether the file could be read at all
    load_check = CheckResult("load", "File can be loaded")
    report.checks.append(load_check)
    # Try to load the file
    try:
        model = load_robot(path)
    except NotARobot as error:
        # A xacro macro library is fine, there is just nothing to check
        load_check.findings.append(Finding(INFO, "", f"skipped: {error}"))
        return report
    except LoadError as error:
        # The file is broken, no other check can run
        load_check.findings.append(Finding(ERROR, "", str(error)))
        return report
    # Remember the robot name for the report
    report.robot_name = model.robot.name or ""
    # Run the structure checks first, the kinematic checks need a valid tree
    structure_checks = run_structure_checks(model)
    report.checks.extend(structure_checks)
    # True when the robot is one proper tree
    tree_is_valid = all(check.status() != "FAIL" for check in structure_checks)
    # Mass and inertia checks work link by link, they always run
    report.checks.extend(run_inertia_checks(model, report.extras))
    # Joint axes and limits
    report.checks.extend(run_joint_checks(model))
    # Collision shapes and mesh files
    report.checks.extend(run_geometry_checks(model))
    # Kinematic checks only make sense on a valid tree
    if tree_is_valid:
        report.checks.extend(run_kinematic_checks(model, report.extras))
    else:
        report.checks.extend(skipped_kinematic_checks("robot structure is broken"))
    # Hand the finished report back
    return report
