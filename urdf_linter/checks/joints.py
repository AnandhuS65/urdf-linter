"""Checks of joint axes and joint limits.

A slightly wrong joint axis or an inverted limit is easy to miss when
reading the file, but makes motion planning fail or the robot move sideways.
"""

# math for degrees and acos
import math

# numpy for vector length
import numpy as np

# Severity constants and result classes
from urdf_linter.core.results import ERROR, WARN, CheckResult, Finding

# Joint types that use the <axis> tag
AXIS_JOINT_TYPES = ("revolute", "continuous", "prismatic")
# Joint types where the URDF standard demands a <limit> tag
LIMIT_JOINT_TYPES = ("revolute", "prismatic")
# An axis tilted by less than this (but not zero) is probably a mistake
SUSPICIOUS_TILT_DEGREES = 5.0
# Tilts below this are just rounding noise and are ignored
IGNORED_TILT_DEGREES = 0.01


def tilt_from_nearest_main_axis(axis):
    """Return the angle (degrees) between a vector and the closest x/y/z axis."""
    # Make the vector unit length
    unit = axis / np.linalg.norm(axis)
    # The biggest absolute component is the cosine of the angle to that axis
    cosine = min(1.0, float(np.max(np.abs(unit))))
    # acos gives the angle in radians, convert it to degrees
    return math.degrees(math.acos(cosine))


def check_axes(model):
    """Joint axes must be non-zero, unit length and not accidentally tilted."""
    # Result object for the report table
    result = CheckResult("joints.axis", "Joint axes are normalised and aligned")
    # Look at every joint that has an axis
    for joint in model.joints():
        if joint.type not in AXIS_JOINT_TYPES:
            continue
        # The axis vector (yourdfpy gives 1 0 0 when the tag is missing)
        axis = np.asarray(joint.axis, dtype=float)
        # An axis needs exactly three finite numbers
        if axis.shape != (3,) or not np.all(np.isfinite(axis)):
            result.findings.append(Finding(ERROR, joint.name, f"axis is not three numbers: {axis}"))
            continue
        # Length of the vector
        length = float(np.linalg.norm(axis))
        # A zero vector has no direction, the joint cannot move
        if length < 1e-9:
            result.findings.append(Finding(ERROR, joint.name, "axis is the zero vector"))
            continue
        # The URDF standard asks for a unit vector, some tools do not normalise
        if abs(length - 1.0) > 1e-3:
            result.findings.append(
                Finding(WARN, joint.name,
                        f"axis {axis.tolist()} has length {length:.4f}, it should be 1 "
                        "(not every tool normalises it)")
            )
        # Angle between the axis and the closest of x, y, z
        tilt = tilt_from_nearest_main_axis(axis)
        # Almost aligned but not exactly: typical CAD export noise
        if IGNORED_TILT_DEGREES < tilt < SUSPICIOUS_TILT_DEGREES:
            result.findings.append(
                Finding(WARN, joint.name,
                        f"axis {axis.tolist()} is tilted {tilt:.2f} deg away from a main axis "
                        "(misaligned on purpose, or CAD export noise?)")
            )
    # Hand the result back
    return result


def check_limits(model):
    """Joint limits must exist, be in the right order and allow motion."""
    # Result object for the report table
    result = CheckResult("joints.limits", "Joint limits are valid")
    # Names of all joints, needed for the mimic check
    joint_names = {joint.name for joint in model.joints()}
    # Look at every joint
    for joint in model.joints():
        # --- mimic joints must copy a joint that exists ----------------------
        if joint.mimic is not None and joint.mimic.joint not in joint_names:
            result.findings.append(
                Finding(ERROR, joint.name, f"mimics unknown joint '{joint.mimic.joint}'")
            )
        # Only revolute and prismatic joints need limits
        if joint.type not in LIMIT_JOINT_TYPES:
            continue
        # The <limit> tag is missing completely
        if joint.limit is None:
            result.findings.append(
                Finding(ERROR, joint.name, f"{joint.type} joint has no <limit> tag")
            )
            continue
        # Missing lower / upper count as 0, as the URDF standard says
        lower = 0.0 if joint.limit.lower is None else joint.limit.lower
        upper = 0.0 if joint.limit.upper is None else joint.limit.upper
        # Lower above upper: the joint has no valid position at all
        if lower > upper:
            result.findings.append(
                Finding(ERROR, joint.name, f"lower limit {lower:g} is above upper limit {upper:g}")
            )
        # Lower equals upper: the joint cannot move
        elif lower == upper:
            result.findings.append(
                Finding(WARN, joint.name, f"lower and upper limit are both {lower:g}, joint cannot move")
            )
        # Effort (force / torque) of zero means the motor cannot push
        if not joint.limit.effort or joint.limit.effort <= 0.0:
            result.findings.append(
                Finding(WARN, joint.name, "effort limit is missing or 0 (the joint has no strength in simulation)")
            )
        # Velocity of zero stops MoveIt 2 from planning with this joint
        if not joint.limit.velocity or joint.limit.velocity <= 0.0:
            result.findings.append(
                Finding(WARN, joint.name, "velocity limit is missing or 0 (MoveIt 2 cannot plan for this joint)")
            )
    # Hand the result back
    return result


def run_joint_checks(model):
    """Run all joint checks and return a list of CheckResult objects."""
    return [check_axes(model), check_limits(model)]
