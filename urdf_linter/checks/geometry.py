"""Checks of collision shapes and mesh files.

Typical problems: a link that has a nice visual but no collision shape, mesh
files that were not committed, meshes exported in millimetres, and collision
meshes with holes (not "watertight").
"""

# os is used to test whether files exist
import os

# The shape-to-mesh converter and its error type
from urdf_linter.core.geometry import GeometryError, geometry_to_mesh
# Function that turns "package://..." into a real file path
from urdf_linter.core.loader import is_plain_relative, resolve_mesh_path
# Severity constants and result classes
from urdf_linter.core.results import ERROR, WARN, CheckResult, Finding

# Collision meshes with more triangles than this slow down collision checking
MAX_COLLISION_FACES = 20000
# A single link bigger than this (metres) was probably exported in millimetres
MAX_MESH_SIZE = 20.0
# A single link smaller than this (metres) probably has the wrong scale too
MIN_MESH_SIZE = 0.001


def check_collision_present(model):
    """Every link that can be seen should also be able to collide."""
    # Result object for the report table
    result = CheckResult("geometry.collision_present", "Visible links have collision shapes")
    # Look at every link
    for link in model.links():
        # A visual without any collision: the link passes through everything
        if link.visuals and not link.collisions:
            result.findings.append(
                Finding(WARN, link.name,
                        "has a <visual> but no <collision> (objects will pass through it)")
            )
    # Hand the result back
    return result


def check_primitive_sizes(model):
    """Boxes, cylinders and spheres need sizes bigger than zero."""
    # Result object for the report table
    result = CheckResult("geometry.primitive_sizes", "Primitive shapes have positive sizes")
    # Look at every link and at both shape lists
    for link in model.links():
        for kind, elements in (("visual", link.visuals), ("collision", link.collisions)):
            for element in elements:
                geometry = element.geometry
                # Skip elements without geometry
                if geometry is None:
                    continue
                # Collect the numbers that must be positive for this shape
                if geometry.box is not None:
                    sizes = list(geometry.box.size)
                elif geometry.cylinder is not None:
                    sizes = [geometry.cylinder.radius, geometry.cylinder.length]
                elif geometry.sphere is not None:
                    sizes = [geometry.sphere.radius]
                else:
                    # Mesh files are handled by check_meshes
                    continue
                # Any zero or negative number is an error
                if any(size is None or size <= 0.0 for size in sizes):
                    result.findings.append(
                        Finding(ERROR, link.name, f"{kind} shape has a size that is not positive: {sizes}")
                    )
    # Hand the result back
    return result


def check_meshes(model):
    """Mesh files must exist, load, have a sane size and be watertight."""
    # Result object for the report table
    result = CheckResult("geometry.meshes", "Mesh files exist and are watertight")
    # Look at every link and at both shape lists
    for link in model.links():
        for kind, elements in (("visual", link.visuals), ("collision", link.collisions)):
            for element in elements:
                geometry = element.geometry
                # Only mesh shapes are interesting here
                if geometry is None or geometry.mesh is None:
                    continue
                # The filename as written in the URDF
                filename = geometry.mesh.filename
                # Turn it into a real path on disk
                path = resolve_mesh_path(filename, model.base_dir)
                # Unknown ROS package: maybe the workspace is just not sourced
                if path is None:
                    result.findings.append(
                        Finding(WARN, link.name,
                                f"{kind} mesh '{filename}': ROS package not found, mesh was not checked")
                    )
                    continue
                # The package exists but the file does not: a real error
                if not os.path.isfile(path):
                    result.findings.append(
                        Finding(ERROR, link.name, f"{kind} mesh file is missing: {filename}")
                    )
                    continue
                # A relative path that only works from a folder above the URDF
                if is_plain_relative(filename) and os.path.abspath(path) != os.path.abspath(
                        os.path.join(model.base_dir, filename)):
                    result.findings.append(
                        Finding(WARN, link.name,
                                f"{kind} mesh '{filename}' was not found next to the URDF, only in "
                                f"'{os.path.dirname(os.path.abspath(path))}'; simulators resolve "
                                "relative paths differently, prefer package:// paths")
                    )
                # Try to read the file
                try:
                    mesh = geometry_to_mesh(geometry, model.base_dir)
                except GeometryError as error:
                    result.findings.append(Finding(ERROR, link.name, f"{kind} mesh: {error}"))
                    continue
                # Longest side of the bounding box of the (scaled) mesh
                size = float(max(mesh.extents))
                # Far too big: millimetres used as metres
                if size > MAX_MESH_SIZE:
                    result.findings.append(
                        Finding(WARN, link.name,
                                f"{kind} mesh '{filename}' is {size:.1f} m long "
                                '(exported in millimetres? try scale="0.001 0.001 0.001")')
                    )
                # Far too small: scaled down twice
                elif size < MIN_MESH_SIZE:
                    result.findings.append(
                        Finding(WARN, link.name,
                                f"{kind} mesh '{filename}' is only {size:.2g} m long (wrong scale?)")
                    )
                # The remaining tests only matter for collision meshes
                if kind != "collision":
                    continue
                # Watertight = closed surface without holes
                if not mesh.is_watertight:
                    result.findings.append(
                        Finding(WARN, link.name,
                                f"collision mesh '{filename}' is not watertight "
                                "(holes give wrong contacts and wrong auto-computed inertia)")
                    )
                # Very detailed collision meshes make simulation slow
                if len(mesh.faces) > MAX_COLLISION_FACES:
                    result.findings.append(
                        Finding(WARN, link.name,
                                f"collision mesh '{filename}' has {len(mesh.faces)} triangles "
                                f"(more than {MAX_COLLISION_FACES} slows down collision checking)")
                    )
    # Hand the result back
    return result


def run_geometry_checks(model):
    """Run all geometry checks and return a list of CheckResult objects."""
    return [
        check_collision_present(model),
        check_primitive_sizes(model),
        check_meshes(model),
    ]
