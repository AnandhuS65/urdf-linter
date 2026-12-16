"""Is this robot the kind of robot the linter was built and tested for?

The linter is tuned and tested on fixed-base industrial arms with at most
seven joints in one chain (Universal Robots, Fanuc, KUKA).  Other robots are
still checked, but the kinematic results must be read with care.
"""

# Our own kinematics helper (chains, movable joints)
from urdf_linter.core.kinematics import MOVABLE_TYPES, Kinematics
# Severity constants and result classes
from urdf_linter.core.results import INFO, WARN, CheckResult, Finding

# The tested robots have at most this many moving joints
MAX_JOINTS = 7
# Joint types that mean "the base is not bolted down" or that we do not model
UNSUPPORTED_TYPES = ("floating", "planar")


def check_scope(model, extras=None):
    """Report whether the robot is a single-chain arm with at most 7 joints."""
    # Result object for the report table
    result = CheckResult("scope.manipulator", "Robot type: fixed-base arm, 7 joints or fewer")
    # All joints that can move (mimic joints are counted too)
    moving = [joint for joint in model.joints() if joint.type in MOVABLE_TYPES]
    # Joints of a type we do not support
    unsupported = [joint.name for joint in model.joints() if joint.type in UNSUPPORTED_TYPES]
    # Links from which more than one moving joint starts (the robot branches)
    branches = [
        link_name
        for link_name in model.link_names()
        if len([j for j in model.child_joints(link_name) if j.type in MOVABLE_TYPES]) > 1
    ]
    # Mimic joints usually belong to a gripper
    mimics = [joint.name for joint in moving if joint.mimic is not None]
    # --- report everything that is outside the tested scope ----------------
    if len(moving) > MAX_JOINTS:
        result.findings.append(
            Finding(WARN, "", f"{len(moving)} moving joints; the linter is tested on arms with up to {MAX_JOINTS}")
        )
    if branches:
        result.findings.append(
            Finding(WARN, ", ".join(branches),
                    "the robot branches here (several arms, legs or fingers); reach and IK only follow one chain")
        )
    if unsupported:
        result.findings.append(
            Finding(WARN, ", ".join(unsupported),
                    "floating / planar joints are treated as fixed; mobile and legged robots are not supported")
        )
    # --- summary line -------------------------------------------------------
    in_scope = not result.findings
    summary = f"{len(moving)} moving joints in " + ("one chain" if not branches else "several chains")
    if mimics:
        summary += f", {len(mimics)} of them mimic joints (gripper?)"
    result.findings.append(Finding(INFO, "", summary))
    # Keep the answer for the reports and the front end
    if extras is not None:
        extras["scope"] = {"in_scope": in_scope, "moving_joints": len(moving)}
    # Hand the result back
    return result
