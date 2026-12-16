"""Runs all checks on one file and collects the results in a FileReport."""

# Loading functions and their error types
from urdf_linter.core.loader import LoadError, NotARobot, load_robot
# Result classes and severity constants
from urdf_linter.core.results import ERROR, INFO, CheckResult, FileReport, Finding
# The general checks
from urdf_linter.checks.structure import run_structure_checks
from urdf_linter.checks.scope import check_scope
from urdf_linter.checks.inertia import run_inertia_checks
from urdf_linter.checks.joints import run_joint_checks
from urdf_linter.checks.geometry import run_geometry_checks
from urdf_linter.checks.kinematics import run_kinematic_checks, skipped_kinematic_checks

# Names of the simulators the linter knows
KNOWN_TARGETS = ("mujoco", "gazebo")


def run_target_checks(target, model, extras, tree_is_valid):
    """Run the checks of one simulator and return its CheckResult list."""
    # The target modules are imported here, so a normal run without targets
    # does not need MuJoCo or Gazebo at all
    if target == "mujoco":
        from urdf_linter.targets.mujoco_target import run_mujoco_checks

        return run_mujoco_checks(model, extras, tree_is_valid)
    if target == "gazebo":
        from urdf_linter.targets.gazebo_target import run_gazebo_checks

        return run_gazebo_checks(model, extras, tree_is_valid)
    # A name we do not know is a programming mistake of the caller
    raise ValueError(f"unknown target '{target}', known targets: {', '.join(KNOWN_TARGETS)}")


def lint_model(model, report, targets=()):
    """Run every check on an already loaded robot and fill the report."""
    # Remember the robot name for the report
    report.robot_name = model.robot.name or ""
    # Run the structure checks first, the kinematic checks need a valid tree
    structure_checks = run_structure_checks(model)
    report.checks.extend(structure_checks)
    # True when the robot is one proper tree
    tree_is_valid = all(check.status() != "FAIL" for check in structure_checks)
    # Is this the kind of robot the linter is tested on? (needs a valid tree)
    if tree_is_valid:
        report.checks.append(check_scope(model, report.extras))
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
    # Finally the checks of every simulator the user asked for
    for target in targets:
        report.checks.extend(run_target_checks(target, model, report.extras, tree_is_valid))
    # Hand the finished report back
    return report


def lint_file(path, targets=()):
    """Load one file, run every check and return a FileReport.

    targets is a list of simulator names ("mujoco", "gazebo") whose special
    checks should run in addition to the general ones.
    """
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
    # Keep the loaded robot, the exports and the 3D viewer need it later
    report.extras["model"] = model
    # Run all checks
    return lint_model(model, report, targets)
