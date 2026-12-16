"""Helpers shared by the simulator targets (MuJoCo and Gazebo)."""

# os is used for file paths
import os
# ElementTree reads and writes XML
import xml.etree.ElementTree as ET

# Function that turns a mesh filename from the URDF into a real path
from urdf_linter.core.loader import resolve_mesh_path

# Joint types that can move
MOVABLE_TYPES = ("revolute", "continuous", "prismatic")


def mesh_elements(model):
    """Yield (link, kind, filename) for every mesh used by the robot.

    kind is "visual" or "collision".
    """
    # Look at every link and at both shape lists
    for link in model.links():
        for kind, elements in (("visual", link.visuals), ("collision", link.collisions)):
            for element in elements:
                # Only shapes that are mesh files
                if element.geometry is not None and element.geometry.mesh is not None:
                    yield link, kind, element.geometry.mesh.filename


def urdf_with_absolute_mesh_paths(model):
    """Return the URDF text with every mesh filename turned into a full path.

    The simulators cannot open "package://..." paths by themselves.  For the
    live tests we therefore hand them a copy in which every mesh that we can
    find on disk is written as an absolute path.  Nothing else is changed.
    """
    # Read the URDF text as an XML tree
    root = ET.fromstring(model.urdf_text.encode("utf-8"))
    # Visit every <mesh> element in the file
    for mesh in root.iter("mesh"):
        filename = mesh.get("filename")
        # Skip broken elements without a filename
        if not filename:
            continue
        # Try to find the file on disk
        path = resolve_mesh_path(filename, model.base_dir)
        # Replace the filename only when the file really exists
        if path is not None and os.path.isfile(path):
            mesh.set("filename", os.path.abspath(path))
    # Turn the XML tree back into text
    return ET.tostring(root, encoding="unicode")


def fused_bodies(model):
    """Group the links the way a physics engine sees them.

    Links connected by fixed joints cannot move against each other, so the
    simulators merge ("fuse", "lump") them into one rigid body.

    Returns a dict:  name of the main link  ->  list of all links in the body.
    The main link of a body is the link that hangs on a moving joint.  The
    body of the root link has the root link as its main link.
    """
    # Result dict, filled while walking down the tree
    bodies = {}
    # Start at every root link (a valid robot has exactly one)
    to_visit = [(root, root) for root in model.root_links()]
    while to_visit:
        # link_name belongs to the body whose main link is main_name
        link_name, main_name = to_visit.pop(0)
        bodies.setdefault(main_name, []).append(link_name)
        # Continue with the children of this link
        for joint in model.child_joints(link_name):
            if joint.type == "fixed":
                # Fixed joint: the child belongs to the same body
                to_visit.append((joint.child, main_name))
            else:
                # Moving joint: the child starts a new body
                to_visit.append((joint.child, joint.child))
    # Hand the grouping back
    return bodies


def link_mass(link):
    """Return the mass of a link in kg (0 when it has no valid <inertial>)."""
    # No inertial or no mass number counts as zero
    if link is None or link.inertial is None or link.inertial.mass is None:
        return 0.0
    # Negative masses are reported elsewhere, count them as zero here
    return max(0.0, float(link.inertial.mass))


def body_mass(model, link_names):
    """Return the summed mass of several links."""
    return sum(link_mass(model.get_link(name)) for name in link_names)


def conversion_notes(report, target):
    """Write the text file that goes into an export.

    It lists everything the checks of one simulator ("mujoco" or "gazebo")
    said, so the person who receives the converted file knows what changed.
    """
    lines = [
        f"Conversion notes for {report.robot_name or 'robot'} -> {target}",
        f"Source file: {report.path}",
        "",
        "The model file in this archive was written by the simulator's own",
        "converter.  urdf-lint did not change any value.  The list below says",
        "what the converter did and what you should look at.",
        "",
    ]
    for check in report.checks:
        # Only the checks of this simulator
        if not check.check_id.startswith(target + "."):
            continue
        lines.append(f"[{check.status()}] {check.title}")
        if check.skipped:
            lines.append(f"    skipped: {check.skip_reason}")
        for finding in check.findings:
            subject = f"{finding.subject}: " if finding.subject else ""
            lines.append(f"    {finding.severity:5s} {subject}{finding.message}")
        lines.append("")
    return "\n".join(lines)
