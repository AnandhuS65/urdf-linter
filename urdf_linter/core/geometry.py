"""Turns URDF shapes (box, cylinder, sphere, mesh file) into trimesh meshes.

Several checks need the real 3D shape of a link: the inertia plausibility
check, the mesh checks and the self-collision check.  They all use the
functions in this file.
"""

# lru_cache remembers results so a mesh file is only read from disk once
from functools import lru_cache
# os is used to test whether files exist
import os

# numpy for the 4x4 transform matrices
import numpy as np
# trimesh creates and loads 3D meshes
import trimesh

# Function that turns "package://..." into a real file path
from urdf_linter.core.loader import resolve_mesh_path


class GeometryError(Exception):
    """Raised when a shape cannot be turned into a mesh."""


@lru_cache(maxsize=None)
def load_mesh_file(path):
    """Read a mesh file from disk (cached, so each file is read only once)."""
    # force="mesh" merges files with several parts into one single mesh
    mesh = trimesh.load(path, force="mesh")
    # Some loaders return other objects when the file has no triangles
    if not isinstance(mesh, trimesh.Trimesh) or len(mesh.faces) == 0:
        raise GeometryError("mesh file contains no triangles")
    # Hand the mesh back
    return mesh


def geometry_to_mesh(geometry, base_dir):
    """Return a trimesh mesh for one URDF <geometry> element."""
    # --- box: size = (x, y, z) side lengths ---------------------------------
    if geometry.box is not None:
        return trimesh.creation.box(extents=geometry.box.size)
    # --- cylinder: axis along z, centred at the origin (same as URDF) -------
    if geometry.cylinder is not None:
        return trimesh.creation.cylinder(
            radius=geometry.cylinder.radius, height=geometry.cylinder.length
        )
    # --- sphere --------------------------------------------------------------
    if geometry.sphere is not None:
        return trimesh.creation.icosphere(subdivisions=2, radius=geometry.sphere.radius)
    # --- mesh file -------------------------------------------------------------
    if geometry.mesh is not None:
        # Turn the URDF filename into a real path on disk
        path = resolve_mesh_path(geometry.mesh.filename, base_dir)
        # The package of a package:// path could not be found
        if path is None:
            raise GeometryError(f"cannot find package of '{geometry.mesh.filename}'")
        # The file itself is missing
        if not os.path.isfile(path):
            raise GeometryError(f"mesh file not found: {path}")
        # Reading can fail for broken files or unsupported formats
        try:
            # copy() so that scaling below does not change the cached mesh
            mesh = load_mesh_file(path).copy()
        except GeometryError:
            # Our own error: pass it on unchanged
            raise
        except Exception as error:
            # Any other loader problem
            raise GeometryError(f"cannot read mesh file {path}: {error}") from error
        # Apply the optional scale="x y z" attribute
        if geometry.mesh.scale is not None:
            mesh.apply_scale(geometry.mesh.scale)
        # Hand the scaled mesh back
        return mesh
    # None of the four shape types is present
    raise GeometryError("geometry has no shape")


def link_meshes(model, link, kind="collision"):
    """Return the meshes of one link, already placed in the link frame.

    kind is "collision" or "visual".  Shapes that cannot be loaded are left
    out silently, the geometry checks report those problems separately.
    """
    # Pick the list of collision or visual elements of the link
    elements = link.collisions if kind == "collision" else link.visuals
    # The result list
    meshes = []
    # Go through every element of the link
    for element in elements:
        # Skip elements without geometry
        if element.geometry is None:
            continue
        # Try to build the mesh, skip the element when that fails
        try:
            mesh = geometry_to_mesh(element.geometry, model.base_dir)
        except GeometryError:
            continue
        # Move the mesh by the <origin> of the element (if there is one)
        if element.origin is not None:
            mesh.apply_transform(element.origin)
        # Keep the mesh
        meshes.append(mesh)
    # Hand all meshes back
    return meshes


def link_points(model, link):
    """Return all corner points of a link (collision first, else visual)."""
    # Prefer the collision shapes, fall back to the visual shapes
    meshes = link_meshes(model, link, "collision") or link_meshes(model, link, "visual")
    # No shape at all: return an empty array with 3 columns
    if not meshes:
        return np.zeros((0, 3))
    # Stack the corner points of all meshes into one big array
    return np.vstack([mesh.vertices for mesh in meshes])
