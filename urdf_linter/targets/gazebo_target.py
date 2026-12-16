"""What will Gazebo do with this URDF?

Gazebo does not simulate a URDF directly.  It first converts it to its own
format, SDF, and that conversion quietly drops and merges things.  This
module has two parts:

1. Static rules: things we can tell from the file alone.
2. A live test: Gazebo's own converter ("gz sdf -p") is run, its output is
   compared with the URDF, validated ("gz sdf -k") and simulated without a
   window ("gz sim -s").

Every rule in this file was confirmed by experiment with Gazebo Harmonic
(gz sim 8, sdformat 14) on real robots.

Nothing here changes the user's file.  The export writes a NEW file made by
Gazebo's own converter.
"""

# os is used for file names and environment variables
import os
# re finds text patterns in the output of the gz program
import re
# shutil finds the gz program
import shutil
# subprocess runs the gz program
import subprocess
# tempfile gives us scratch folders
import tempfile
# uuid makes a unique name so parallel simulations do not talk to each other
import uuid
# ElementTree reads and writes XML
import xml.etree.ElementTree as ET
# zipfile packs the export
import zipfile

# Function that turns a mesh filename from the URDF into a real path
from urdf_linter.core.loader import find_package_dir, is_plain_relative, resolve_mesh_path
# Severity constants and result classes
from urdf_linter.core.results import ERROR, INFO, WARN, CheckResult, Finding
# Helpers shared with the MuJoCo target
from urdf_linter.targets.common import MOVABLE_TYPES, body_mass, fused_bodies, link_mass, mesh_elements

# Mesh file endings Gazebo can read
SUPPORTED_MESH_ENDINGS = (".stl", ".dae", ".obj", ".glb", ".gltf", ".fbx")
# Number of simulation steps in the live test (1 ms each)
LIVE_STEPS = 1000
# Give up on a gz command after this many seconds
GZ_TIMEOUT = 120
# At most this many converter messages are shown, the rest is counted
MAX_CONVERTER_MESSAGES = 6
# Masses that differ by less than this (kg) count as equal
MASS_TOLERANCE = 1e-3

# (check id, title) of the live checks, used when they must be skipped
LIVE_CHECKS = [
    ("gazebo.convert", "Gazebo: conversion to SDF keeps every link (live test)"),
    ("gazebo.valid", "Gazebo: the converted SDF is valid (live test)"),
    ("gazebo.sim", "Gazebo: simulation runs (live test)"),
]


class TargetError(Exception):
    """Raised when an export is not possible."""


# ---------------------------------------------------------------------------
# Running the gz program
# ---------------------------------------------------------------------------

def run_gz(arguments, cwd=None, extra_env=None):
    """Run "gz <arguments>".  Returns (exit code, stdout, stderr).

    The exit code is None when gz is missing or did not finish in time.
    The arguments are passed as a list, never through a shell, so file names
    with spaces or special characters cannot be misread as commands.
    """
    # Find the gz program on the PATH
    program = shutil.which("gz")
    if program is None:
        return None, "", "the 'gz' program was not found"
    # Copy the environment and add the extra variables
    environment = dict(os.environ)
    environment.update(extra_env or {})
    try:
        finished = subprocess.run(
            [program] + arguments, cwd=cwd, env=environment,
            capture_output=True, text=True, timeout=GZ_TIMEOUT,
        )
    except subprocess.TimeoutExpired:
        return None, "", f"gz did not finish within {GZ_TIMEOUT} seconds"
    except OSError as error:
        return None, "", f"gz could not be started: {error}"
    # Remove the colour codes gz puts into its messages
    clean = lambda text: re.sub(r"\x1b\[[0-9;]*m", "", text)
    return finished.returncode, clean(finished.stdout), clean(finished.stderr)


def gazebo_tools_problem():
    """Return "" when "gz sdf" works, otherwise the reason why it does not."""
    # Converting needs the sdf command of gz; ask it for its version
    code, output, errors = run_gz(["sdf", "--versions"])
    if code == 0 and output.strip():
        return ""
    # gz exists but its environment is not set up
    if "GZ_CONFIG_PATH" in output + errors:
        return "Gazebo is installed but its environment is not loaded (source /opt/ros/jazzy/setup.bash)"
    return (errors.strip() or "the 'gz sdf' command does not work") + " (install Gazebo to enable the live test)"


# ---------------------------------------------------------------------------
# Static rule 1: is the base bolted down?
# ---------------------------------------------------------------------------

def check_base(model):
    """Gazebo only fixes the robot to the ground when the root link is 'world'."""
    # Result object for the report table
    result = CheckResult("gazebo.base", "Gazebo: the base is fixed to the world")
    # A valid robot has exactly one root link
    roots = model.root_links()
    if len(roots) != 1:
        return result
    if roots[0] == "world":
        result.findings.append(Finding(INFO, "world", "the root link is called 'world': Gazebo bolts the robot down"))
    else:
        result.findings.append(
            Finding(WARN, roots[0],
                    f"the root link is '{roots[0]}', not 'world'. Gazebo then treats the arm as a free body "
                    "that is not bolted down: it tips over as soon as it moves. MuJoCo fixes the very same "
                    "file to the ground. Add <link name=\"world\"/> and a fixed joint from 'world' to "
                    f"'{roots[0]}' to get the same behaviour in both")
        )
    # Hand the result back
    return result


# ---------------------------------------------------------------------------
# Static rule 2: links without mass disappear
# ---------------------------------------------------------------------------

def links_below(model, link_name):
    """Return the names of all links below a link in the tree."""
    below = []
    to_visit = [link_name]
    while to_visit:
        for joint in model.child_joints(to_visit.pop()):
            below.append(joint.child)
            to_visit.append(joint.child)
    return below


def check_links(model):
    """Gazebo deletes a moving link that has no mass, and everything below it."""
    # Result object for the report table
    result = CheckResult("gazebo.links", "Gazebo: every moving link has mass")
    # Rigid bodies: main link -> all links welded to it by fixed joints
    bodies = fused_bodies(model)
    roots = set(model.root_links())
    # Links that are already gone because a link above them is deleted
    already_reported = set()
    for main_link, members in bodies.items():
        if main_link in roots:
            # A root called "world" is the ground itself and needs no mass.
            # Any other root link is a normal link for Gazebo: without mass
            # it is deleted, and the whole robot hangs below it.
            if main_link != "world" and body_mass(model, members) <= 0.0:
                below = links_below(model, main_link)
                already_reported.update(below)
                result.findings.append(
                    Finding(ERROR, main_link,
                            f"the root link has no mass (no <inertial>). Gazebo deletes it together with "
                            f"all {len(below)} link(s) below it: the model arrives EMPTY. "
                            "It only prints a warning and still reports success")
                )
            continue
        # Links below a deleted link are already covered by its message
        if main_link in already_reported:
            continue
        # A body with some mass survives
        if body_mass(model, members) > 0.0:
            continue
        # Everything below this link goes away with it
        below = links_below(model, main_link)
        already_reported.update(below)
        joint = model.parent_joint(main_link)
        result.findings.append(
            Finding(ERROR, main_link,
                    f"no mass (no <inertial>). Gazebo deletes this link, its joint '{joint.name}'"
                    + (f" and the {len(below)} link(s) below it" if below else "")
                    + ". It only prints a warning and still reports success")
        )
    # Hand the result back
    return result


# ---------------------------------------------------------------------------
# Static rule 3: mesh files
# ---------------------------------------------------------------------------

def resource_folders(model):
    """Return the folders Gazebo must search to find package:// meshes.

    Gazebo turns package://my_robot/meshes/a.stl into
    model://my_robot/meshes/a.stl and then looks for a folder "my_robot"
    inside every folder listed in GZ_SIM_RESOURCE_PATH.
    """
    folders = []
    for _, _, filename in mesh_elements(model):
        if filename.startswith("package://"):
            # Name of the ROS package in the path
            package_name = filename[len("package://"):].split("/")[0]
            package_dir = find_package_dir(package_name, model.base_dir)
            if package_dir is not None:
                # Gazebo needs the folder that CONTAINS the package folder.
                # realpath follows links, so the last part is the real name.
                parent = os.path.dirname(os.path.realpath(package_dir))
                if parent not in folders:
                    folders.append(parent)
    return folders


def check_files(model, extras=None):
    """Will Gazebo find the mesh files?"""
    # Result object for the report table
    result = CheckResult("gazebo.files", "Gazebo: mesh files can be found")
    # Counters for the summary messages
    package_paths = 0
    relative_paths = 0
    for link, kind, filename in mesh_elements(model):
        # File ending in lower case, e.g. ".dae"
        ending = os.path.splitext(filename)[1].lower()
        if ending not in SUPPORTED_MESH_ENDINGS:
            result.findings.append(
                Finding(WARN, link.name, f"{kind} mesh '{filename}': Gazebo may not be able to read {ending} files")
            )
        if filename.startswith("package://"):
            package_paths += 1
        elif is_plain_relative(filename):
            relative_paths += 1
    # Folders for GZ_SIM_RESOURCE_PATH
    folders = resource_folders(model)
    if package_paths:
        hint = (
            "export GZ_SIM_RESOURCE_PATH=" + os.pathsep.join(folders) if folders
            else "the package folder was not found on this machine"
        )
        result.findings.append(
            Finding(INFO, "",
                    f"{package_paths} mesh path(s) use package://. Gazebo rewrites them to model:// and only "
                    f"finds the files when the folder that contains the package is on its search path: {hint}")
        )
    if relative_paths:
        result.findings.append(
            Finding(WARN, "",
                    f"{relative_paths} mesh path(s) are relative. Gazebo keeps them as written and looks "
                    "relative to the SDF file, so the meshes are lost as soon as the SDF is saved "
                    "somewhere else. Use package:// paths")
        )
    # Keep the folders for the front end and the export notes
    if extras is not None:
        extras.setdefault("gazebo", {})["resource_folders"] = folders
    # Hand the result back
    return result


# ---------------------------------------------------------------------------
# Static rule 4: joints and control
# ---------------------------------------------------------------------------

def check_joints(model):
    """How will Gazebo treat the joint limits and the motors?"""
    # Result object for the report table
    result = CheckResult("gazebo.joints", "Gazebo: joint limits and control carry over")
    # The joints that can move
    moving = [joint for joint in model.joints() if joint.type in MOVABLE_TYPES]
    for joint in moving:
        # Continuous joints and joints without <limit> have nothing to check
        if joint.type == "continuous" or joint.limit is None:
            continue
        lower = 0.0 if joint.limit.lower is None else joint.limit.lower
        upper = 0.0 if joint.limit.upper is None else joint.limit.upper
        # Gazebo repairs inverted limits by itself
        if lower > upper:
            result.findings.append(
                Finding(WARN, joint.name,
                        f"limits are inverted ({lower:g} > {upper:g}). Gazebo swaps the two numbers and "
                        "carries on (MuJoCo removes the limit instead)")
            )
        # Effort and velocity are copied into the SDF exactly as written
        if not joint.limit.effort:
            result.findings.append(
                Finding(WARN, joint.name,
                        "effort limit is 0 or missing and is written as 0 into the SDF: "
                        "a controller is then not allowed to apply any force to this joint")
            )
        if not joint.limit.velocity:
            result.findings.append(
                Finding(WARN, joint.name,
                        "velocity limit is 0 or missing and is written as 0 into the SDF: "
                        "the joint is then not allowed to move")
            )
    # --- control: look at the raw XML, yourdfpy does not keep these tags ----
    root = ET.fromstring(model.urdf_text.encode("utf-8"))
    # File names of all plugins inside <gazebo> tags
    plugins = [plugin.get("filename", "") for gazebo in root.iter("gazebo") for plugin in gazebo.iter("plugin")]
    has_ros2_control = root.find("ros2_control") is not None
    # Plugins of the old "Gazebo Classic" do not exist in modern Gazebo
    classic = [name for name in plugins if name.startswith("libgazebo_ros")]
    if classic:
        result.findings.append(
            Finding(WARN, "",
                    f"plugin(s) {', '.join(sorted(set(classic)))} belong to the old Gazebo Classic. "
                    "Modern Gazebo cannot load them, so the joints will not be controlled. "
                    "Use gz_ros2_control (libgz_ros2_control-system.so) instead")
        )
    elif moving and not plugins and not has_ros2_control:
        result.findings.append(
            Finding(INFO, "",
                    "no <gazebo> plugin and no <ros2_control> tag: in Gazebo the joints are passive and "
                    "no joint states are published. Add gz_ros2_control or a joint controller plugin")
        )
    # Hand the result back
    return result


# ---------------------------------------------------------------------------
# Live test
# ---------------------------------------------------------------------------

def convert_to_sdf(model, folder):
    """Run Gazebo's converter.  Returns (sdf text, messages, problem).

    messages is the list of lines the converter printed.  problem is "" on
    success, otherwise the reason why no SDF could be produced.
    """
    # Write the URDF text into a scratch file (xacro files are expanded text)
    urdf_path = os.path.join(folder, "robot.urdf")
    with open(urdf_path, "w", encoding="utf-8") as handle:
        handle.write(model.urdf_text)
    # "gz sdf -p" prints the converted file
    code, output, errors = run_gz(["sdf", "-p", urdf_path], cwd=folder)
    if code is None:
        return "", [], errors
    # Keep only the lines that carry a message (drop "at line ... in ...")
    messages = [
        line.strip() for line in errors.splitlines()
        if line.strip() and not line.strip().startswith("at line")
    ]
    if "<sdf" not in output:
        return "", messages, "the converter produced no SDF"
    return output, messages, ""


def check_convert(model, sdf_text, messages, problem, extras):
    """Compare the converted SDF with the URDF: what is missing?"""
    # Result object for the report table
    result = CheckResult(*LIVE_CHECKS[0])
    # No SDF at all
    if problem:
        result.findings.append(Finding(ERROR, "", f"conversion failed: {problem}"))
        return result
    # Read the SDF and collect the names of links and frames
    sdf_model = ET.fromstring(sdf_text.encode("utf-8")).find("model")
    sdf_links = [link.get("name") for link in sdf_model.findall("link")] if sdf_model is not None else []
    sdf_frames = [frame.get("name") for frame in sdf_model.findall("frame")] if sdf_model is not None else []
    sdf_joints = [joint.get("name") for joint in sdf_model.findall("joint")] if sdf_model is not None else []
    # Sort the URDF links into three groups
    urdf_links = model.link_names()
    became_frames = [name for name in urdf_links if name in sdf_frames]
    # "world" is not a link in SDF, it is the world itself
    dropped = [name for name in urdf_links if name not in sdf_links and name not in sdf_frames and name != "world"]
    # --- an empty model is the worst case ------------------------------------
    if not sdf_links:
        result.findings.append(
            Finding(ERROR, "",
                    "the converted model has NO links at all. Gazebo would spawn an empty model "
                    "and still report success")
        )
    # --- links that vanished ---------------------------------------------------
    for name in dropped if sdf_links else []:
        result.findings.append(Finding(ERROR, name, "this link is missing from the SDF Gazebo produced"))
    # --- links that became frames ------------------------------------------------
    if became_frames:
        result.findings.append(
            Finding(INFO, ", ".join(became_frames),
                    f"{len(became_frames)} link(s) on fixed joints are merged into their parent and only "
                    "remain as frames (their mass is added to the parent)")
        )
    # --- mass comparison ---------------------------------------------------------
    sdf_mass = 0.0
    if sdf_model is not None:
        for mass in sdf_model.iter("mass"):
            sdf_mass += float(mass.text)
    urdf_mass = sum(link_mass(link) for link in model.links())
    severity = INFO if abs(sdf_mass - urdf_mass) < MASS_TOLERANCE else WARN
    result.findings.append(
        Finding(severity, "", f"total mass: {urdf_mass:.2f} kg in the URDF, {sdf_mass:.2f} kg in Gazebo")
    )
    # --- what the converter itself said -------------------------------------------
    # Messages about undefined materials only concern colours: just count them
    material_messages = [line for line in messages if "material" in line and "undefined" in line]
    if material_messages:
        result.findings.append(
            Finding(INFO, "",
                    f"converter: {len(material_messages)} visual(s) use a material name that is not "
                    "defined in the file (they get a default colour)")
        )
    # Remove duplicates but keep the order
    unique = list(dict.fromkeys(line for line in messages if line not in material_messages))
    for line in unique[:MAX_CONVERTER_MESSAGES]:
        # Lines with "Error" are errors, everything else is a warning
        severity = ERROR if "Error" in line else WARN
        result.findings.append(Finding(severity, "", f"converter: {line}"))
    if len(unique) > MAX_CONVERTER_MESSAGES:
        result.findings.append(
            Finding(INFO, "", f"... and {len(unique) - MAX_CONVERTER_MESSAGES} more converter message(s)")
        )
    # Keep the facts for the front end and the export
    extras.setdefault("gazebo", {}).update(
        {"links": sdf_links, "joints": sdf_joints, "frames": became_frames, "dropped": dropped,
         "mass_urdf": urdf_mass, "mass_sdf": sdf_mass, "sdf": sdf_text}
    )
    # Hand the result back
    return result


def check_valid(sdf_text, folder):
    """Ask Gazebo's own validator about the converted file."""
    # Result object for the report table
    result = CheckResult(*LIVE_CHECKS[1])
    # Write the SDF into the scratch folder
    sdf_path = os.path.join(folder, "model.sdf")
    with open(sdf_path, "w", encoding="utf-8") as handle:
        handle.write(sdf_text)
    # "gz sdf -k" prints "Valid." for a good file
    code, output, errors = run_gz(["sdf", "-k", sdf_path], cwd=folder)
    if code == 0 and "Valid" in output:
        return result
    # Report every distinct line of the validator
    lines = list(dict.fromkeys(line.strip() for line in (output + errors).splitlines() if line.strip()))
    for line in lines[:MAX_CONVERTER_MESSAGES] or ["the validator rejected the file"]:
        result.findings.append(Finding(ERROR, "", f"validator: {line}"))
    return result


def world_for_simulation(model, sdf_text):
    """Wrap the converted model into a small world file for the live run.

    Mesh addresses are replaced by absolute paths, so the test does not
    depend on GZ_SIM_RESOURCE_PATH.  This is only done for the test world,
    the exported SDF keeps the addresses Gazebo wrote.
    """
    sdf_model = ET.fromstring(sdf_text.encode("utf-8")).find("model")
    for uri in sdf_model.iter("uri"):
        address = uri.text or ""
        # Undo Gazebo's rewrite so our own lookup understands the address
        if address.startswith("model://"):
            address = "package://" + address[len("model://"):]
        path = resolve_mesh_path(address, model.base_dir)
        if path is not None and os.path.isfile(path):
            uri.text = "file://" + os.path.abspath(path)
    # A world needs a physics plugin, otherwise nothing is simulated
    return (
        "<?xml version='1.0'?>\n<sdf version='1.9'>\n  <world name='lint_world'>\n"
        "    <physics name='fast' type='ignored'>\n"
        "      <max_step_size>0.001</max_step_size>\n"
        "      <real_time_factor>0</real_time_factor>\n"
        "    </physics>\n"
        "    <plugin filename='gz-sim-physics-system' name='gz::sim::systems::Physics'/>\n"
        f"    {ET.tostring(sdf_model, encoding='unicode')}\n"
        "  </world>\n</sdf>\n"
    )


def gazebo_has_simulator():
    """Return True when the simulator itself ("gz sim") is installed.

    The converter ("gz sdf") can be installed without it, for example in
    the Docker image of this project, where the simulator would add 1.5 GB.
    """
    # "gz --commands" prints one installed command per line
    code, output, errors = run_gz(["--commands"])
    return code == 0 and "sim" in (output + errors).split()


def check_sim(model, sdf_text, folder, extras):
    """Run the model in Gazebo without a window for a short time."""
    # Result object for the report table
    result = CheckResult(*LIVE_CHECKS[2])
    # Only the converter is installed: skip, this is not a problem of the robot
    if not gazebo_has_simulator():
        result.skipped = True
        result.skip_reason = "the simulator 'gz sim' is not installed here (only the converter 'gz sdf')"
        return result
    # Write the test world
    world_path = os.path.join(folder, "world.sdf")
    with open(world_path, "w", encoding="utf-8") as handle:
        handle.write(world_for_simulation(model, sdf_text))
    # -s            : server only, no window
    # -r            : start running immediately
    # --iterations  : stop after this many steps
    # GZ_PARTITION  : a private "radio channel", so this run ignores other Gazebo programs
    code, output, errors = run_gz(
        ["sim", "-s", "-r", "--iterations", str(LIVE_STEPS), world_path],
        cwd=folder, extra_env={"GZ_PARTITION": "urdf_lint_" + uuid.uuid4().hex},
    )
    # The simulator did not start or did not finish in time: skip, do not fail
    if code is None:
        result.skipped = True
        result.skip_reason = errors.strip() or "gz sim could not be run"
        return result
    # Lines marked [Err] are real problems (for example a mesh that fails to load)
    problems = [line.strip() for line in (output + errors).splitlines() if "[Err]" in line or "Error" in line]
    for line in list(dict.fromkeys(problems))[:MAX_CONVERTER_MESSAGES]:
        result.findings.append(Finding(ERROR, "", f"gz sim: {line[:300]}"))
    if code != 0 and not problems:
        result.findings.append(Finding(ERROR, "", f"gz sim stopped with exit code {code}"))
    if not result.findings:
        result.findings.append(
            Finding(INFO, "", f"{LIVE_STEPS} steps ({LIVE_STEPS / 1000:.1f} s of simulated time) ran without errors")
        )
    extras.setdefault("gazebo", {})["sim_ran"] = not problems and code == 0
    # Hand the result back
    return result


def skipped_live_checks(reason, start=0):
    """Return the live checks from index "start" on, marked as skipped."""
    return [
        CheckResult(check_id, title, skipped=True, skip_reason=reason)
        for check_id, title in LIVE_CHECKS[start:]
    ]


# ---------------------------------------------------------------------------
# Run everything
# ---------------------------------------------------------------------------

def run_gazebo_checks(model, extras, tree_is_valid=True):
    """Run all Gazebo checks and return a list of CheckResult objects."""
    # The static rules
    results = [check_base(model), check_links(model), check_files(model, extras), check_joints(model)]
    # --- cases in which the live test cannot run ----------------------------
    if not tree_is_valid:
        return results + skipped_live_checks("robot structure is broken")
    tools_problem = gazebo_tools_problem()
    if tools_problem:
        return results + skipped_live_checks(tools_problem)
    # --- live test -----------------------------------------------------------
    with tempfile.TemporaryDirectory() as folder:
        sdf_text, messages, problem = convert_to_sdf(model, folder)
        results.append(check_convert(model, sdf_text, messages, problem, extras))
        # Without an SDF the other live checks cannot run
        if problem:
            return results + skipped_live_checks("the conversion produced no SDF", start=1)
        valid = check_valid(sdf_text, folder)
        results.append(valid)
        # Remember the verdict for the front end
        extras["gazebo"]["valid"] = valid.status() != "FAIL"
        # An empty or invalid model cannot be simulated
        if not extras["gazebo"]["links"] or valid.status() == "FAIL":
            return results + skipped_live_checks("the converted model is empty or invalid", start=2)
        results.append(check_sim(model, sdf_text, folder, extras))
    # Hand all results back
    return results


# ---------------------------------------------------------------------------
# Export
# ---------------------------------------------------------------------------

def export_sdf(model, zip_path, notes=""):
    """Write a zip with the SDF file Gazebo made from the URDF.

    The zip contains:
        model.sdf              the model in Gazebo's own format, untouched
        CONVERSION_NOTES.txt   what changed on the way (the text in "notes")
    Mesh files are not copied: the SDF refers to them with model:// addresses
    inside your own ROS packages (see the notes for the search path).
    """
    # The export needs Gazebo's converter
    tools_problem = gazebo_tools_problem()
    if tools_problem:
        raise TargetError(tools_problem)
    with tempfile.TemporaryDirectory() as folder:
        sdf_text, _, problem = convert_to_sdf(model, folder)
        if problem:
            raise TargetError(f"Gazebo cannot convert the robot: {problem}")
        # Refuse to export a model that lost all its links
        sdf_model = ET.fromstring(sdf_text.encode("utf-8")).find("model")
        if sdf_model is None or not sdf_model.findall("link"):
            raise TargetError("the converted model has no links (every link is missing its mass)")
        # Refuse to export a file Gazebo's own validator rejects
        valid = check_valid(sdf_text, folder)
        if valid.status() == "FAIL":
            raise TargetError("Gazebo's validator rejects the converted model: " + valid.findings[0].message)
    # Pack the two files into the zip
    with zipfile.ZipFile(zip_path, "w", zipfile.ZIP_DEFLATED) as archive:
        archive.writestr("model.sdf", sdf_text)
        archive.writestr("CONVERSION_NOTES.txt", notes)
    # Hand the path back
    return zip_path
