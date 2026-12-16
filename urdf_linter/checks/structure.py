"""Checks of the robot tree structure.

A URDF must be a tree: exactly one root link, every other link is the child
of exactly one joint, and there are no loops.  Simulators refuse to load the
robot (often with a confusing message) when this is not the case.
"""

# Counter counts how often each name appears in a list
from collections import Counter

# Severity constants and result classes
from urdf_linter.core.results import ERROR, WARN, CheckResult, Finding


def check_names(model):
    """Link names and joint names must be unique and the robot needs a name."""
    # Result object for the report table
    result = CheckResult("structure.names", "Unique link / joint names")
    # A robot without a name confuses some tools (e.g. the MoveIt setup assistant)
    if not model.robot.name:
        result.findings.append(Finding(WARN, "", "robot has no name attribute"))
    # Count how often every link name is used
    link_counts = Counter(model.link_names())
    # Report every link name that is used more than once
    for name, count in link_counts.items():
        if count > 1:
            result.findings.append(
                Finding(ERROR, name, f"link name is used {count} times")
            )
    # Count how often every joint name is used
    joint_counts = Counter(joint.name for joint in model.joints())
    # Report every joint name that is used more than once
    for name, count in joint_counts.items():
        if count > 1:
            result.findings.append(
                Finding(ERROR, name, f"joint name is used {count} times")
            )
    # Hand the result back
    return result


def check_tree(model):
    """The links and joints must form one single tree."""
    # Result object for the report table
    result = CheckResult("structure.tree", "Links and joints form one tree")
    # A set makes "does this link exist?" a fast question
    known_links = set(model.link_names())
    # --- every joint must connect two links that exist ---------------------
    for joint in model.joints():
        # The parent link must exist
        if joint.parent not in known_links:
            result.findings.append(
                Finding(ERROR, joint.name, f"parent link '{joint.parent}' does not exist")
            )
        # The child link must exist
        if joint.child not in known_links:
            result.findings.append(
                Finding(ERROR, joint.name, f"child link '{joint.child}' does not exist")
            )
        # A joint from a link to itself makes no sense
        if joint.parent == joint.child:
            result.findings.append(
                Finding(ERROR, joint.name, "parent and child are the same link")
            )
    # --- every link may have only one parent joint -------------------------
    child_counts = Counter(joint.child for joint in model.joints())
    for name, count in child_counts.items():
        if count > 1:
            result.findings.append(
                Finding(ERROR, name, f"link is the child of {count} joints (must be 1)")
            )
    # --- there must be exactly one root link -------------------------------
    roots = model.root_links()
    if len(roots) == 0:
        # No root means the joints form a loop
        result.findings.append(Finding(ERROR, "", "no root link found (joints form a loop)"))
    elif len(roots) > 1:
        # Several roots means the robot is split into disconnected pieces
        result.findings.append(
            Finding(ERROR, "", f"{len(roots)} root links found (robot is disconnected): {', '.join(roots)}")
        )
    # --- every link must be reachable from the root ------------------------
    if len(roots) == 1:
        # Walk through the tree, starting at the root
        reached = set()
        to_visit = [roots[0]]
        while to_visit:
            # Take the next link from the to-do list
            link_name = to_visit.pop()
            # Skip links we already saw (protects against loops)
            if link_name in reached:
                continue
            # Remember that we were here
            reached.add(link_name)
            # Continue with all children of this link
            for joint in model.child_joints(link_name):
                to_visit.append(joint.child)
        # Links that exist but were never reached are part of a loop
        for name in sorted(known_links - reached):
            result.findings.append(
                Finding(ERROR, name, "link is not reachable from the root link")
            )
    # Hand the result back
    return result


def run_structure_checks(model):
    """Run all structure checks and return a list of CheckResult objects."""
    return [check_names(model), check_tree(model)]
