"""Turns a loaded robot into data the 3D viewer in the browser can draw.

The browser gets two things:
  * the "scene": a description of links and joints as JSON
  * one small binary block per link shape with the triangles
"""

# re splits the subject text of findings
import re
# struct packs numbers into bytes
import struct

# numpy for the triangle arrays
import numpy as np
# trimesh joins several shapes of a link into one
import trimesh

# Returns the shapes of a link, placed in the link frame
from urdf_linter.core.geometry import link_meshes
# Severity constants
from urdf_linter.core.results import ERROR, WARN

# Colour of links without a material (r, g, b from 0 to 1)
DEFAULT_COLOR = [0.62, 0.66, 0.72]
# Joint types that move
MOVABLE_TYPES = ("revolute", "continuous", "prismatic")


def pack_mesh(mesh):
    """Pack a mesh into bytes: counts, then corner points, then triangles.

    Layout (little endian):
        uint32  number of points
        uint32  number of triangles
        float32 x, y, z for every point
        uint32  three point numbers for every triangle
    """
    vertices = np.asarray(mesh.vertices, dtype="<f4")
    faces = np.asarray(mesh.faces, dtype="<u4")
    return struct.pack("<II", len(vertices), len(faces)) + vertices.tobytes() + faces.tobytes()


def link_color(model, link):
    """Return the colour of the first visual of a link as [r, g, b]."""
    # Named materials defined at the top of the URDF
    named = {material.name: material for material in (model.robot.materials or [])}
    for visual in link.visuals:
        material = visual.material
        if material is None:
            continue
        # A material may only carry a name that points to the global list
        if material.color is None and material.name in named:
            material = named[material.name]
        if material.color is not None and material.color.rgba is not None:
            return [float(value) for value in material.color.rgba[:3]]
    return DEFAULT_COLOR


def links_with_findings(model, report):
    """Return a dict  link name -> "ERROR" or "WARN"  for the highlight."""
    link_names = set(model.link_names())
    # A finding about a joint is shown on the link that joint moves
    joint_child = {joint.name: joint.child for joint in model.joints()}
    worst = {}
    for check in report.checks:
        for finding in check.findings:
            # Only problems are highlighted, not information
            if finding.severity not in (ERROR, WARN):
                continue
            # A subject can name several things: "a, b" or "a <-> b"
            for part in re.split(r",\s*|\s*<->\s*", finding.subject or ""):
                link = part if part in link_names else joint_child.get(part)
                if link is None:
                    continue
                # An error wins over a warning
                if worst.get(link) != ERROR:
                    worst[link] = finding.severity
    return worst


def joint_range(joint):
    """Return (lower, upper) for the slider of a joint."""
    # A continuous joint can turn forever: offer one full turn
    if joint.type == "continuous" or joint.limit is None:
        return -np.pi, np.pi
    lower = 0.0 if joint.limit.lower is None else float(joint.limit.lower)
    upper = 0.0 if joint.limit.upper is None else float(joint.limit.upper)
    # Inverted limits are reported by the checks; the slider still needs lower < upper
    if lower > upper:
        lower, upper = upper, lower
    # A joint with lower == upper cannot move: still give the slider a tiny range
    if lower == upper:
        upper = lower + 1e-6
    return lower, upper


def build_scene(model, report):
    """Return (scene dict, list of mesh byte blocks)."""
    meshes = []
    links = []
    for link in model.links():
        entry = {"name": link.name, "color": link_color(model, link)}
        # Visual and collision shapes are sent separately, the viewer can switch
        for kind in ("visual", "collision"):
            entry[kind] = None
            parts = link_meshes(model, link, kind)
            if parts:
                # Join all shapes of the link into one mesh
                merged = trimesh.util.concatenate(parts) if len(parts) > 1 else parts[0]
                meshes.append(pack_mesh(merged))
                # The viewer asks for the mesh by this number
                entry[kind] = len(meshes) - 1
        links.append(entry)
    joints = []
    for joint in model.joints():
        # 4x4 matrix from the parent link to the joint (identity when missing)
        origin = np.eye(4) if joint.origin is None else np.asarray(joint.origin, dtype=float)
        axis = [1.0, 0.0, 0.0] if joint.axis is None else [float(value) for value in joint.axis]
        entry = {
            "name": joint.name,
            "type": joint.type,
            "parent": joint.parent,
            "child": joint.child,
            # Row by row, 16 numbers
            "origin": [float(value) for value in origin.reshape(-1)],
            "axis": axis,
            "movable": joint.type in MOVABLE_TYPES,
            "mimic": None,
        }
        if entry["movable"]:
            entry["lower"], entry["upper"] = joint_range(joint)
        # A mimic joint follows another joint: value = multiplier * other + offset
        if joint.mimic is not None:
            entry["mimic"] = {
                "joint": joint.mimic.joint,
                "multiplier": 1.0 if joint.mimic.multiplier is None else float(joint.mimic.multiplier),
                "offset": 0.0 if joint.mimic.offset is None else float(joint.mimic.offset),
            }
        joints.append(entry)
    # The sampled tool positions of the reach check (optional overlay)
    reach = report.extras.get("reach")
    reach_points = []
    if reach is not None:
        reach_points = np.round(np.asarray(reach["points"], dtype=float), 3).tolist()
    scene = {
        "roots": model.root_links(),
        "links": links,
        "joints": joints,
        "highlight": links_with_findings(model, report),
        "reach_points": reach_points,
        "tip": reach["tip"] if reach is not None else None,
    }
    return scene, meshes
