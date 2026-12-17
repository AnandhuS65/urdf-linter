#!/usr/bin/env python3
"""Fault-injection benchmark: how many planted bugs does urdf-lint find?

Idea: take a real robot file that is known to be clean (the UR5e), plant
exactly ONE known bug in a copy of it, and run the linter on that copy.  If
the linter reports something that it did not report on the clean file, the
bug counts as "caught".  This is repeated for 30 different bugs.

The same copies are also given to "check_urdf", the checker that comes with
ROS, so there is something to compare against.

Run it (the robot files must be downloaded first):
    ~/ros_venv/bin/python scripts/fetch_robots.py
    ~/ros_venv/bin/python scripts/benchmark.py
    ~/ros_venv/bin/python scripts/benchmark.py --markdown   # table for the README

The four groups of bugs:
    format    the file breaks a rule of the URDF format
    physics   the numbers are allowed, but no real body can have them
    files     something is wrong with a mesh or a collision shape
    semantic  the file is valid and physically possible, just not THIS robot
"""

# argparse reads the command line options
import argparse
# copy makes independent copies of XML elements
import copy
# os is used for folders and paths
import os
# shutil finds programs and deletes folders
import shutil
# subprocess runs the "check_urdf" program
import subprocess
# sys lets us change the import path and exit with a code
import sys
# warnings lets us silence messages of the maths libraries
import warnings
# ElementTree reads, edits and writes the URDF (it is an XML file)
import xml.etree.ElementTree as ET

# Folder of the repository (one level above this script)
REPO_DIR = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))
# Make "import urdf_linter" work when the package is not installed
sys.path.insert(0, REPO_DIR)

# The function that runs every check on one file
from urdf_linter.runner import lint_file  # noqa: E402
# Severity names used in the findings
from urdf_linter.core.results import ERROR, WARN  # noqa: E402

# The clean robot that every bug is planted into
CLEAN_ROBOT = os.path.join(REPO_DIR, "third_party", "robots", "ur5e.urdf")
# The copies are written NEXT TO the original, so "package://" mesh paths
# are found in exactly the same way.  third_party/ is ignored by git.
WORK_DIR = os.path.join(REPO_DIR, "third_party", "robots", "_benchmark")
# The bug groups, in the order they are printed
GROUPS = ("format", "physics", "files", "semantic")
# check_urdf gets this many seconds (on a kinematic loop it never stops)
CHECK_URDF_TIMEOUT = 10


# ---------------------------------------------------------------------------
# Small helpers to find one link or joint in the XML tree
# ---------------------------------------------------------------------------

def link(robot, name):
    """Return the <link> element with this name."""
    # Look at every <link> directly below <robot> and take the matching one
    return next(element for element in robot.findall("link") if element.get("name") == name)


def joint(robot, name):
    """Return the <joint> element with this name."""
    # Same as above for <joint>
    return next(element for element in robot.findall("joint") if element.get("name") == name)


# ---------------------------------------------------------------------------
# The bugs.  Every function gets the <robot> element and changes ONE thing.
# ---------------------------------------------------------------------------

def negative_mass(robot):
    # A mass below zero
    link(robot, "forearm_link").find("inertial/mass").set("value", "-2.846")


def zero_mass(robot):
    # A mass of exactly zero
    link(robot, "forearm_link").find("inertial/mass").set("value", "0")


def no_inertial(robot):
    # A moving link without any mass information
    element = link(robot, "forearm_link")
    element.remove(element.find("inertial"))


def negative_ixx(robot):
    # A moment of inertia below zero
    link(robot, "upper_arm_link").find("inertial/inertia").set("ixx", "-0.015")


def triangle_rule(robot):
    # izz far bigger than ixx + iyy: no real body can have this
    link(robot, "upper_arm_link").find("inertial/inertia").set("izz", "5.0")


def inertia_wrong_units(robot):
    # The whole inertia matrix a million times too big (g*mm^2 instead of kg*m^2)
    inertia = link(robot, "upper_arm_link").find("inertial/inertia")
    # Multiply each of the six numbers
    for key in ("ixx", "ixy", "ixz", "iyy", "iyz", "izz"):
        inertia.set(key, str(float(inertia.get(key)) * 1e6))


def mass_in_grams(robot):
    # 1.37 kg typed as 1370 (grams)
    link(robot, "wrist_1_link").find("inertial/mass").set("value", "1370")


def axis_zero(robot):
    # A joint axis with no direction
    joint(robot, "elbow_joint").find("axis").set("xyz", "0 0 0")


def axis_not_unit(robot):
    # A joint axis that is not one unit long
    joint(robot, "elbow_joint").find("axis").set("xyz", "0 0 2")


def axis_tilted(robot):
    # A joint axis tilted about 3 degrees, as CAD exports sometimes do
    joint(robot, "elbow_joint").find("axis").set("xyz", "0.05 0 0.99875")


def limits_inverted(robot):
    # The lower limit above the upper limit
    limit = joint(robot, "elbow_joint").find("limit")
    limit.set("lower", "3.14")
    limit.set("upper", "-3.14")


def no_limit(robot):
    # A revolute joint without a <limit> tag
    element = joint(robot, "elbow_joint")
    element.remove(element.find("limit"))


def effort_zero(robot):
    # A joint that is allowed no force
    joint(robot, "elbow_joint").find("limit").set("effort", "0")


def velocity_zero(robot):
    # A joint that is allowed no speed
    joint(robot, "elbow_joint").find("limit").set("velocity", "0")


def duplicate_link(robot):
    # The same link twice
    robot.append(copy.deepcopy(link(robot, "forearm_link")))


def duplicate_joint(robot):
    # The same joint twice
    robot.append(copy.deepcopy(joint(robot, "wrist_3_joint")))


def child_misspelled(robot):
    # A joint that points at a link which does not exist (typing mistake)
    joint(robot, "elbow_joint").find("child").set("link", "forearm_lnik")


def kinematic_loop(robot):
    # An extra joint from the last link back to the first one: a closed loop
    extra = copy.deepcopy(joint(robot, "elbow_joint"))
    extra.set("name", "loop_joint")
    extra.find("parent").set("link", "wrist_3_link")
    extra.find("child").set("link", "shoulder_link")
    robot.append(extra)


def mesh_missing(robot):
    # A collision mesh file that is not there
    mesh = link(robot, "forearm_link").find("collision/geometry/mesh")
    mesh.set("filename", "package://ur_description/meshes/ur5e/collision/forearm_v2.stl")


def mesh_millimetres(robot):
    # A collision mesh a thousand times too big (millimetres read as metres)
    link(robot, "forearm_link").find("collision/geometry/mesh").set("scale", "1000 1000 1000")


def no_collision(robot):
    # A link you can see but that cannot collide
    element = link(robot, "forearm_link")
    element.remove(element.find("collision"))


def box_size_zero(robot):
    # The collision mesh replaced by a box that has no thickness
    geometry = link(robot, "forearm_link").find("collision/geometry")
    geometry.remove(geometry.find("mesh"))
    ET.SubElement(geometry, "box").set("size", "0.1 0 0.1")


def links_overlap(robot):
    # The forearm moved into the upper arm: the robot starts in collision
    joint(robot, "elbow_joint").find("origin").set("xyz", "0 0 0")


def mimic_misspelled(robot):
    # A mimic tag that names a joint which does not exist
    ET.SubElement(joint(robot, "wrist_1_joint"), "mimic").set("joint", "elbow_jiont")


def offset_in_millimetres(robot):
    # A link length of 0.425 m typed as 425 (millimetres)
    joint(robot, "elbow_joint").find("origin").set("xyz", "-425 0 0")


def rpy_in_degrees(robot):
    # A rotation of 90 degrees typed as 90 (URDF wants radians: 1.5708)
    joint(robot, "shoulder_lift_joint").find("origin").set("rpy", "90 0 0")


def limits_in_degrees(robot):
    # Joint limits of +-180 degrees typed as +-180 (radians)
    limit = joint(robot, "elbow_joint").find("limit")
    limit.set("lower", "-180")
    limit.set("upper", "180")


def centre_of_mass_far(robot):
    # The centre of mass 2.4 m outside the link (one digit shifted)
    link(robot, "forearm_link").find("inertial/origin").set("xyz", "-2.422 0 0.0265")


def link_too_short(robot):
    # The upper arm 20 % shorter than the real one
    joint(robot, "elbow_joint").find("origin").set("xyz", "-0.340 0 0")


def axis_flipped(robot):
    # The joint turns the other way round
    joint(robot, "elbow_joint").find("axis").set("xyz", "0 0 -1")


# Every bug: (description, group, function that plants it)
BUGS = [
    ("negative mass", "format", negative_mass),
    ("zero mass", "format", zero_mass),
    ("moving link without <inertial>", "format", no_inertial),
    ("axis is 0 0 0", "format", axis_zero),
    ("axis is not unit length", "format", axis_not_unit),
    ("joint limits inverted", "format", limits_inverted),
    ("revolute joint without <limit>", "format", no_limit),
    ("effort limit is 0", "format", effort_zero),
    ("velocity limit is 0", "format", velocity_zero),
    ("duplicate link name", "format", duplicate_link),
    ("duplicate joint name", "format", duplicate_joint),
    ("child link misspelled", "format", child_misspelled),
    ("kinematic loop", "format", kinematic_loop),
    ("mimic joint misspelled", "format", mimic_misspelled),
    ("negative moment of inertia", "physics", negative_ixx),
    ("inertia breaks the triangle rule", "physics", triangle_rule),
    ("inertia a million times too big", "physics", inertia_wrong_units),
    ("mass in grams", "physics", mass_in_grams),
    ("axis tilted 3 degrees", "physics", axis_tilted),
    ("links overlap at the start", "physics", links_overlap),
    ("mesh file missing", "files", mesh_missing),
    ("mesh in millimetres", "files", mesh_millimetres),
    ("collision shape removed", "files", no_collision),
    ("box with size 0", "files", box_size_zero),
    ("link offset in millimetres", "semantic", offset_in_millimetres),
    ("rotation in degrees", "semantic", rpy_in_degrees),
    ("joint limits in degrees", "semantic", limits_in_degrees),
    ("centre of mass 2.4 m away", "semantic", centre_of_mass_far),
    ("link 20 % too short", "semantic", link_too_short),
    ("axis direction flipped", "semantic", axis_flipped),
]


# ---------------------------------------------------------------------------
# Asking the two tools
# ---------------------------------------------------------------------------

def problems_found(path):
    """Run urdf-lint on one file and return its warnings and errors as a set."""
    # Run the general checks (no simulator needed)
    report = lint_file(path)
    # Collect (severity, check, subject, message) of every warning and error
    found = set()
    for check in report.checks:
        for finding in check.findings:
            # INFO lines are notes, not problems
            if finding.severity in (WARN, ERROR):
                found.add((finding.severity, check.check_id, finding.subject, finding.message))
    return found


def check_urdf_available():
    """True when the ROS program "check_urdf" is installed."""
    return shutil.which("check_urdf") is not None


def check_urdf_verdict(path):
    """Ask check_urdf about one file: "caught", "missed" or "hangs"."""
    try:
        # The output is thrown away: on a kinematic loop check_urdf prints
        # without end, so it must never be collected in memory
        result = subprocess.run(
            ["check_urdf", path],
            stdout=subprocess.DEVNULL,
            stderr=subprocess.DEVNULL,
            timeout=CHECK_URDF_TIMEOUT,
        )
    except subprocess.TimeoutExpired:
        # It did not finish in time
        return "hangs"
    # check_urdf exits with a code other than 0 when it rejects the file
    return "caught" if result.returncode != 0 else "missed"


# ---------------------------------------------------------------------------
# The benchmark itself
# ---------------------------------------------------------------------------

def run_benchmark(clean_robot=CLEAN_ROBOT, work_dir=WORK_DIR, use_check_urdf=True):
    """Plant every bug once and return one result row per bug.

    A row is a dictionary with the keys: name, group, lint ("ERROR", "WARN"
    or "missed"), check_urdf ("caught", "missed", "hangs" or None when the
    program is not used) and findings (the new messages of urdf-lint).
    """
    # Read the clean robot once
    tree = ET.parse(clean_robot)
    # Only ask check_urdf when it is wanted AND installed
    ask_check_urdf = use_check_urdf and check_urdf_available()
    # Start with an empty work folder
    shutil.rmtree(work_dir, ignore_errors=True)
    os.makedirs(work_dir)
    rows = []
    try:
        # Write the clean robot through the same XML writer as the copies,
        # so the only difference between the files is the planted bug
        clean_copy = os.path.join(work_dir, "clean.urdf")
        tree.write(clean_copy)
        # Whatever the linter says about the clean file is not a detection
        baseline = problems_found(clean_copy)
        for number, (name, group, plant) in enumerate(BUGS):
            # Fresh copy of the clean robot
            robot = copy.deepcopy(tree.getroot())
            # Plant the one bug
            plant(robot)
            # Save the copy
            path = os.path.join(work_dir, f"bug_{number:02d}.urdf")
            ET.ElementTree(robot).write(path)
            # New messages = messages on the copy minus messages on the clean file
            new = problems_found(path) - baseline
            # The strongest new message decides the verdict
            if any(finding[0] == ERROR for finding in new):
                lint = ERROR
            elif new:
                lint = WARN
            else:
                lint = "missed"
            rows.append({
                "name": name,
                "group": group,
                "lint": lint,
                "check_urdf": check_urdf_verdict(path) if ask_check_urdf else None,
                "findings": sorted(new),
            })
    finally:
        # Always remove the copies again, also after an error
        shutil.rmtree(work_dir, ignore_errors=True)
    return rows


def summarise(rows):
    """Count the caught bugs per group.

    Returns {group: (caught by urdf-lint, caught by check_urdf, bugs)} with an
    extra entry "total".  The check_urdf number is None when it was not used.
    """
    summary = {}
    for group in GROUPS + ("total",):
        # The rows of this group ("total" takes all of them)
        selected = [row for row in rows if group in (row["group"], "total")]
        # A warning or an error both count as caught
        lint_caught = sum(row["lint"] != "missed" for row in selected)
        # check_urdf was used when at least one row has a verdict
        if any(row["check_urdf"] is not None for row in selected):
            other_caught = sum(row["check_urdf"] == "caught" for row in selected)
        else:
            other_caught = None
        summary[group] = (lint_caught, other_caught, len(selected))
    return summary


# ---------------------------------------------------------------------------
# Output
# ---------------------------------------------------------------------------

def format_text(rows):
    """Return the result as plain text for the terminal."""
    lines = []
    for row in rows:
        # One line per bug
        other = row["check_urdf"] or "not installed"
        lines.append(f"{row['group']:9s} {row['name']:34s} urdf-lint: {row['lint']:7s} check_urdf: {other}")
        # Below it the first message, so you can see WHY it was caught
        if row["findings"]:
            severity, check_id, subject, message = row["findings"][0]
            lines.append(f"            [{check_id}] {subject}: {message[:100]}")
    lines.append("")
    # Then the totals per group
    for group, (lint_caught, other_caught, count) in summarise(rows).items():
        other = "not installed" if other_caught is None else f"{other_caught}/{count}"
        lines.append(f"{group:9s} urdf-lint {lint_caught}/{count}   check_urdf {other}")
    return "\n".join(lines)


def format_markdown(rows):
    """Return the totals as a Markdown table (this is what the README shows)."""
    lines = ["| Bug group | Bugs | urdf-lint | check_urdf |", "|---|---|---|---|"]
    for group, (lint_caught, other_caught, count) in summarise(rows).items():
        # The total line is printed in bold
        label = "**Total**" if group == "total" else group.capitalize()
        other = "not installed" if other_caught is None else str(other_caught)
        lines.append(f"| {label} | {count} | {lint_caught} | {other} |")
    return "\n".join(lines)


def main():
    """Entry point of the script."""
    # Describe the command line
    parser = argparse.ArgumentParser(description="Fault-injection benchmark for urdf-lint.")
    parser.add_argument("--markdown", action="store_true", help="print the summary as a Markdown table")
    args = parser.parse_args()
    # Without the robot file there is nothing to plant bugs into
    if not os.path.isfile(CLEAN_ROBOT):
        print("The UR5e file is missing. Run first: python scripts/fetch_robots.py")
        return 1
    # Tell the user when the comparison column will be empty
    if not check_urdf_available():
        print("Note: check_urdf was not found (source /opt/ros/jazzy/setup.bash), only urdf-lint is measured.")
    # The broken copies make numpy divide by zero (a zero axis, a flat box).
    # That is expected here, so its "RuntimeWarning" lines are hidden.
    warnings.filterwarnings("ignore", category=RuntimeWarning)
    rows = run_benchmark()
    # Print in the wanted format
    print(format_markdown(rows) if args.markdown else format_text(rows))
    return 0


# Run main() only when this file is started as a script
if __name__ == "__main__":
    sys.exit(main())
