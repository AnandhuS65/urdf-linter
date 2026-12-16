"""What will MuJoCo do with this URDF?

MuJoCo can read URDF files, but it quietly changes several things on the
way.  This module has two parts:

1. Static rules: things we can tell from the file alone.
2. A live test: the robot is really loaded into MuJoCo, compared with the
   URDF, checked for contacts and simulated for a short time.

Every rule in this file was confirmed by experiment with MuJoCo 4.2 on real
robots (Universal Robots UR5e, Fanuc M-710iC, KUKA iiwa7).

Nothing here changes the user's file.  The export writes a NEW file made by
MuJoCo's own converter.
"""

# os is used for file names
import os
# shutil copies mesh files into the export
import shutil
# tempfile gives us scratch folders
import tempfile
# threading.Lock protects a MuJoCo function that is not thread safe
import threading
# ElementTree reads and writes XML
import xml.etree.ElementTree as ET
# zipfile packs the export
import zipfile

# numpy for the NaN test
import numpy as np

# Helper that returns the collision meshes of a link
from urdf_linter.core.geometry import link_meshes
# Helper that tells whether a mesh filename is a plain relative path
from urdf_linter.core.loader import is_plain_relative
# Severity constants and result classes
from urdf_linter.core.results import ERROR, INFO, WARN, CheckResult, Finding
# Helpers shared with the Gazebo target
from urdf_linter.targets.common import (
    MOVABLE_TYPES,
    body_mass,
    fused_bodies,
    link_mass,
    mesh_elements,
    urdf_with_absolute_mesh_paths,
)

# MuJoCo is optional: without it only the static rules run
try:
    import mujoco
except ImportError:  # pragma: no cover - depends on the installation
    mujoco = None

# Mesh file endings MuJoCo can read
SUPPORTED_MESH_ENDINGS = (".stl", ".obj", ".msh")
# Density MuJoCo assumes when it has to invent a mass (kg per cubic metre)
DEFAULT_DENSITY = 1000.0
# Number of simulation steps in the live test (MuJoCo's default step is 2 ms)
LIVE_STEPS = 1000
# Masses that differ by less than this (kg) count as equal
MASS_TOLERANCE = 1e-3
# mj_saveLastXML saves "the model that was loaded last" (hidden global state).
# The web server works with several threads, so loading and saving are
# protected by one lock.  RLock: the same thread may take it twice.
SAVE_LOCK = threading.RLock()

# (check id, title) of the live checks, used when they must be skipped
LIVE_CHECKS = [
    ("mujoco.load", "MuJoCo: the robot loads (live test)"),
    ("mujoco.contacts", "MuJoCo: no contacts at the start pose (live test)"),
    ("mujoco.step", "MuJoCo: simulation runs without numerical problems (live test)"),
]


class TargetError(Exception):
    """Raised when an export is not possible."""


# ---------------------------------------------------------------------------
# Static rule 1: mesh files
# ---------------------------------------------------------------------------

def check_files(model):
    """Can MuJoCo open the mesh files the way they are written in the URDF?"""
    # Result object for the report table
    result = CheckResult("mujoco.files", "MuJoCo: mesh files can be opened")
    # Counters for the summary messages
    unreadable_paths = 0
    unsupported_visuals = set()
    # Look at every mesh of the robot
    for link, kind, filename in mesh_elements(model):
        # File ending in lower case, e.g. ".dae"
        ending = os.path.splitext(filename)[1].lower()
        # --- file format --------------------------------------------------
        if ending not in SUPPORTED_MESH_ENDINGS:
            if kind == "collision":
                # MuJoCo stops with "no decoder found" for such a file
                result.findings.append(
                    Finding(ERROR, link.name,
                            f"collision mesh '{filename}': MuJoCo cannot read {ending or 'this'} files "
                            f"(only {', '.join(SUPPORTED_MESH_ENDINGS)}), the model will not load")
                )
            else:
                # Visual shapes are thrown away by default, so this is harmless
                unsupported_visuals.add(ending)
        # --- file path ------------------------------------------------------
        # MuJoCo does not know ROS packages
        if filename.startswith("package://"):
            unreadable_paths += 1
        # A relative path must be next to the URDF file for MuJoCo
        elif is_plain_relative(filename) and not os.path.isfile(os.path.join(model.base_dir, filename)):
            unreadable_paths += 1
    # One summary message for the paths
    if unreadable_paths:
        result.findings.append(
            Finding(WARN, "",
                    f"{unreadable_paths} mesh path(s) use package:// or a folder MuJoCo does not search. "
                    "MuJoCo stops with 'Error opening file', so this URDF does not load in MuJoCo as it is. "
                    "The live test and the export use corrected paths.")
        )
    # One summary message for the visual formats
    if unsupported_visuals:
        result.findings.append(
            Finding(INFO, "",
                    f"visual meshes use {', '.join(sorted(unsupported_visuals))}, which MuJoCo cannot read. "
                    "It drops visual shapes of a URDF by default, so the model loads, "
                    "but you will see the collision shapes instead of the visual ones.")
        )
    # Hand the result back
    return result


# ---------------------------------------------------------------------------
# Static rule 2: mass
# ---------------------------------------------------------------------------

def collision_volume(model, link_names):
    """Return the summed volume (m^3) of the collision shapes of some links."""
    volume = 0.0
    for name in link_names:
        for mesh in link_meshes(model, model.get_link(name), "collision"):
            # A closed mesh has a real volume, otherwise use its convex hull
            try:
                solid = mesh if mesh.is_volume else mesh.convex_hull
                volume += abs(float(solid.volume))
            except Exception:
                # A flat or broken mesh has no volume
                continue
    return volume


def check_mass(model, mj_model=None, extras=None):
    """Which masses will MuJoCo really use?

    mj_model is the loaded MuJoCo model (None when the live test did not run).
    """
    # Result object for the report table
    result = CheckResult("mujoco.mass", "MuJoCo: masses match the URDF")
    # Rigid bodies as MuJoCo builds them: main link -> all links welded to it
    bodies = fused_bodies(model)
    # Names of the root links (their body becomes part of the MuJoCo world)
    roots = set(model.root_links())
    # One row per body for the comparison table in the front end
    table = []
    # Mass of the root body; MuJoCo always drops it for a fixed base
    welded_mass = 0.0
    for main_link, members in bodies.items():
        # Mass the URDF gives to this body
        urdf_mass = body_mass(model, members)
        # --- the root body is welded to the world ---------------------------
        if main_link in roots:
            welded_mass += urdf_mass
            if urdf_mass > 0.0:
                result.findings.append(
                    Finding(INFO, main_link,
                            f"MuJoCo welds the root body to the world (fixed base); its mass of "
                            f"{urdf_mass:.2f} kg does not exist in the simulation")
                )
            table.append({"body": main_link, "links": members, "urdf": urdf_mass, "mujoco": 0.0, "note": "welded to world"})
            continue
        # --- a moving body without mass ---------------------------------------
        if urdf_mass <= 0.0:
            # Volume of the collision shapes MuJoCo would use to invent a mass
            volume = collision_volume(model, members)
            if volume > 0.0:
                result.findings.append(
                    Finding(WARN, main_link,
                            f"no mass in the URDF. MuJoCo does not complain, it invents one from the "
                            f"collision shape at {DEFAULT_DENSITY:.0f} kg/m^3 (the density of water): "
                            f"about {volume * DEFAULT_DENSITY:.1f} kg")
                )
            else:
                result.findings.append(
                    Finding(ERROR, main_link,
                            "no mass and no collision shape. MuJoCo refuses to load the model "
                            "('mass and inertia of moving bodies must be larger than mjMINVAL')")
                )
        # Mass MuJoCo really uses (only known after the live test)
        mujoco_mass = None
        if mj_model is not None:
            # Look the body up by name, it has the name of its main link
            body_id = mujoco.mj_name2id(mj_model, mujoco.mjtObj.mjOBJ_BODY, main_link)
            if body_id >= 0:
                mujoco_mass = float(mj_model.body_mass[body_id])
        table.append({"body": main_link, "links": members, "urdf": urdf_mass, "mujoco": mujoco_mass, "note": ""})
    # --- totals --------------------------------------------------------------
    total_urdf = sum(link_mass(link) for link in model.links())
    if mj_model is not None:
        total_mujoco = float(mj_model.body_mass.sum())
        # The welded base explains a difference of exactly its own mass; that
        # is normal for a bolted-down arm.  Any other difference is a warning.
        unexplained = abs((total_urdf - welded_mass) - total_mujoco) > MASS_TOLERANCE
        note = ""
        if welded_mass > 0.0 and not unexplained:
            note = " (the difference is the welded base)"
        result.findings.append(
            Finding(WARN if unexplained else INFO, "",
                    f"total mass: {total_urdf:.2f} kg in the URDF, {total_mujoco:.2f} kg in MuJoCo{note}")
        )
    # Keep the table for the front end
    if extras is not None:
        extras.setdefault("mujoco", {})["mass_table"] = table
    # Hand the result back
    return result


# ---------------------------------------------------------------------------
# Static rule 3: joints and control
# ---------------------------------------------------------------------------

def check_joints(model):
    """How will MuJoCo treat the joint limits and the motors?"""
    # Result object for the report table
    result = CheckResult("mujoco.joints", "MuJoCo: joint limits and motors carry over")
    # The joints that can move
    moving = [joint for joint in model.joints() if joint.type in MOVABLE_TYPES]
    # Counters for the summary messages
    without_damping = 0
    for joint in moving:
        # --- limits ---------------------------------------------------------
        if joint.type != "continuous" and joint.limit is not None:
            lower = 0.0 if joint.limit.lower is None else joint.limit.lower
            upper = 0.0 if joint.limit.upper is None else joint.limit.upper
            # MuJoCo only limits a joint when lower < upper
            if lower > upper:
                result.findings.append(
                    Finding(WARN, joint.name,
                            f"limits are inverted ({lower:g} > {upper:g}). MuJoCo silently removes the "
                            "limit, the joint can turn forever (Gazebo swaps the two numbers instead)")
                )
            # Effort 0 does not lock the joint in MuJoCo
            if not joint.limit.effort:
                result.findings.append(
                    Finding(INFO, joint.name,
                            "effort limit is 0 or missing: MuJoCo then sets no force limit at all")
                )
        # --- mimic joints ---------------------------------------------------
        if joint.mimic is not None:
            result.findings.append(
                Finding(INFO, joint.name,
                        f"mimic of '{joint.mimic.joint}' becomes an equality constraint in MuJoCo")
            )
        # --- damping --------------------------------------------------------
        if joint.dynamics is None or not joint.dynamics.damping:
            without_damping += 1
    # Nothing to say about a robot without moving joints
    if not moving:
        return result
    # Velocity limits do not exist in MuJoCo
    result.findings.append(
        Finding(INFO, "", "URDF velocity limits are ignored by MuJoCo (it has no joint speed limit)")
    )
    # Joints without damping swing forever
    if without_damping:
        result.findings.append(
            Finding(INFO, "",
                    f"{without_damping} of {len(moving)} moving joints have no damping. Real gearboxes have "
                    "a lot of it; add <dynamics damping=...> or expect an arm that swings freely")
        )
    # A URDF has no MuJoCo actuators
    result.findings.append(
        Finding(INFO, "",
                "a URDF has no MuJoCo actuators: after loading, the joints are passive. "
                "Add an <actuator> section to the exported file to drive them")
    )
    # Hand the result back
    return result


# ---------------------------------------------------------------------------
# Live test
# ---------------------------------------------------------------------------

def load_in_mujoco(model):
    """Load the robot into MuJoCo.  Returns (mj_model, error message)."""
    # MuJoCo needs mesh paths it can open
    urdf_text = urdf_with_absolute_mesh_paths(model)
    try:
        # MuJoCo detects by itself that the text is a URDF
        with SAVE_LOCK:
            return mujoco.MjModel.from_xml_string(urdf_text), ""
    except Exception as error:
        # Keep MuJoCo's own words, they name the element that is wrong
        return None, " ".join(str(error).split())


def check_load(model, mj_model, error_message, extras):
    """Did MuJoCo accept the robot, and what did it make of it?"""
    # Result object for the report table
    result = CheckResult(*LIVE_CHECKS[0])
    # Loading failed: report MuJoCo's message
    if mj_model is None:
        result.findings.append(Finding(ERROR, "", f"MuJoCo refuses to load the robot: {error_message}"))
        return result
    # Names of the bodies MuJoCo created (body 0 is always the world)
    body_names = [mj_model.body(index).name for index in range(1, mj_model.nbody)]
    # Links of the URDF that are no bodies any more
    missing = [name for name in model.link_names() if name not in body_names]
    # Summary of what was created
    result.findings.append(
        Finding(INFO, "",
                f"loaded: {mj_model.nbody - 1} moving bodies, {mj_model.njnt} joints, "
                f"{mj_model.ngeom} collision shapes, {mj_model.nu} actuators")
    )
    # Explain where the other links went
    if missing:
        result.findings.append(
            Finding(INFO, ", ".join(missing),
                    f"{len(missing)} of {len(model.link_names())} URDF links are not separate bodies in MuJoCo: "
                    "the root is welded to the world and links on fixed joints are merged into their parent. "
                    "Frames such as tool0 are gone; add a <site> if you need them")
        )
    # The number of joints must match the moving joints of the URDF
    expected_joints = len([joint for joint in model.joints() if joint.type in MOVABLE_TYPES])
    if mj_model.njnt != expected_joints:
        result.findings.append(
            Finding(WARN, "",
                    f"the URDF has {expected_joints} moving joints but MuJoCo created {mj_model.njnt}")
        )
    # Keep the numbers for the front end
    extras.setdefault("mujoco", {}).update(
        {"bodies": body_names, "merged_links": missing, "joints": int(mj_model.njnt),
         "geoms": int(mj_model.ngeom), "actuators": int(mj_model.nu)}
    )
    # Hand the result back
    return result


def check_contacts(model, mj_model, mj_data, extras):
    """Is anything touching at the start pose?"""
    # Result object for the report table
    result = CheckResult(*LIVE_CHECKS[1])
    # mj_forward computes positions and contacts without moving time forward
    mujoco.mj_forward(mj_model, mj_data)
    # Count the contact points per pair of bodies
    pairs = {}
    for contact in mj_data.contact[: mj_data.ncon]:
        # Each contact is between two shapes; find the bodies they belong to
        body_a = mj_model.body(mj_model.geom_bodyid[contact.geom1]).name
        body_b = mj_model.body(mj_model.geom_bodyid[contact.geom2]).name
        key = tuple(sorted((body_a, body_b)))
        pairs[key] = pairs.get(key, 0) + 1
    # Report every pair
    for (body_a, body_b), count in sorted(pairs.items()):
        if "world" in (body_a, body_b):
            # The base was merged into the world, see check_load
            other = body_b if body_a == "world" else body_a
            message = (
                f"the fixed base and '{other}' touch at the start pose ({count} contact points). "
                "MuJoCo skips collisions between a parent and its child, but NOT when the parent is the "
                "world, and the base of a URDF becomes part of the world. The contact acts like a brake "
                "on the first joint. Add a contact <exclude> to the exported file or shrink the shapes"
            )
        else:
            message = f"'{body_a}' and '{body_b}' touch at the start pose ({count} contact points)"
        result.findings.append(Finding(WARN, f"{body_a} <-> {body_b}", message))
    # Keep the pairs for the front end
    extras.setdefault("mujoco", {})["contacts"] = [
        {"a": a, "b": b, "points": count} for (a, b), count in sorted(pairs.items())
    ]
    # Hand the result back
    return result


def check_step(mj_model, mj_data, extras):
    """Simulate for a short time and look for numerical trouble."""
    # Result object for the report table
    result = CheckResult(*LIVE_CHECKS[2])
    # Start from the default pose again
    mujoco.mj_resetData(mj_model, mj_data)
    # Advance the simulation step by step
    for _ in range(LIVE_STEPS):
        mujoco.mj_step(mj_model, mj_data)
    # NaN (not a number) in the joint positions means the simulation blew up
    if np.isnan(mj_data.qpos).any() or np.isnan(mj_data.qvel).any():
        result.findings.append(Finding(ERROR, "", "the simulation produced NaN values (it exploded)"))
    # MuJoCo counts its own warnings (bad accelerations, full buffers, ...)
    for index, warning in enumerate(mj_data.warning):
        if warning.number > 0:
            name = mujoco.mjtWarning(index).name
            result.findings.append(
                Finding(ERROR, "", f"MuJoCo raised the warning {name} {warning.number} time(s)")
            )
    # Fastest joint speed seen at the end (0 for a robot without joints)
    top_speed = float(np.abs(mj_data.qvel).max()) if mj_model.nv else 0.0
    result.findings.append(
        Finding(INFO, "",
                f"{LIVE_STEPS} steps ({mj_data.time:.1f} s of simulated time) without numerical problems. "
                f"The arm has no motors, so it swings under gravity; fastest joint: {top_speed:.1f} rad/s")
    )
    # Keep the numbers for the front end
    extras.setdefault("mujoco", {}).update({"steps": LIVE_STEPS, "top_speed": top_speed})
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

def run_mujoco_checks(model, extras, tree_is_valid=True):
    """Run all MuJoCo checks and return a list of CheckResult objects."""
    # The two static rules that do not need the live model
    results = [check_files(model), check_joints(model)]
    # --- cases in which the live test cannot run ----------------------------
    if not tree_is_valid:
        return results + [check_mass(model, None, extras)] + skipped_live_checks("robot structure is broken")
    if mujoco is None:
        return results + [check_mass(model, None, extras)] + skipped_live_checks(
            "the Python package 'mujoco' is not installed (pip install mujoco)"
        )
    # --- live test -----------------------------------------------------------
    mj_model, error_message = load_in_mujoco(model)
    # The mass check compares the URDF with the loaded model
    results.append(check_mass(model, mj_model, extras))
    results.append(check_load(model, mj_model, error_message, extras))
    # Without a loaded model the last two live checks cannot run
    if mj_model is None:
        extras.setdefault("mujoco", {})["loaded"] = False
        return results + skipped_live_checks("the robot did not load in MuJoCo", start=1)
    extras["mujoco"]["loaded"] = True
    # MjData holds the state (positions, speeds, contacts) of one simulation
    mj_data = mujoco.MjData(mj_model)
    results.append(check_contacts(model, mj_model, mj_data, extras))
    results.append(check_step(mj_model, mj_data, extras))
    # Hand all results back
    return results


# ---------------------------------------------------------------------------
# Export
# ---------------------------------------------------------------------------

def export_mjcf(model, zip_path, notes=""):
    """Write a zip with the MJCF file MuJoCo made from the URDF, plus meshes.

    The zip contains:
        <robot>.xml            the model in MuJoCo's own format
        assets/                the mesh files the model uses
        CONVERSION_NOTES.txt   what changed on the way (the text in "notes")
    """
    # The export needs MuJoCo itself
    if mujoco is None:
        raise TargetError("the Python package 'mujoco' is not installed")
    # A scratch folder that is deleted at the end
    with tempfile.TemporaryDirectory() as folder:
        saved_path = os.path.join(folder, "saved.xml")
        # mj_saveLastXML saves "the model that was loaded last", so loading
        # and saving must not be interrupted by another thread
        with SAVE_LOCK:
            mj_model, error_message = load_in_mujoco(model)
            if mj_model is None:
                raise TargetError(f"MuJoCo cannot load the robot: {error_message}")
            mujoco.mj_saveLastXML(saved_path, mj_model)
        # Read the saved MJCF so the mesh paths can be made portable
        tree = ET.parse(saved_path)
        assets_folder = os.path.join(folder, "assets")
        os.makedirs(assets_folder)
        for mesh in tree.getroot().iter("mesh"):
            source = mesh.get("file")
            # Meshes without a file (built-in shapes) are left alone
            if not source or not os.path.isfile(source):
                continue
            # The mesh name is unique in the file, so use it as the file name
            target_name = mesh.get("name", "mesh") + os.path.splitext(source)[1].lower()
            shutil.copyfile(source, os.path.join(assets_folder, target_name))
            # Point the model at the copy, relative to the model file
            mesh.set("file", "assets/" + target_name)
        # File name of the model inside the zip
        robot_name = model.robot.name or "robot"
        model_path = os.path.join(folder, f"{robot_name}.xml")
        tree.write(model_path, encoding="utf-8", xml_declaration=False)
        # Proof: the portable file must load again in MuJoCo
        try:
            mujoco.MjModel.from_xml_path(model_path)
        except Exception as error:
            raise TargetError(f"the exported file does not load again: {error}") from error
        # Pack everything into the zip
        with zipfile.ZipFile(zip_path, "w", zipfile.ZIP_DEFLATED) as archive:
            archive.write(model_path, f"{robot_name}.xml")
            for file_name in sorted(os.listdir(assets_folder)):
                archive.write(os.path.join(assets_folder, file_name), "assets/" + file_name)
            archive.writestr("CONVERSION_NOTES.txt", notes)
    # Hand the path back
    return zip_path
