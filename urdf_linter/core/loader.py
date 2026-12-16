"""Finding and loading robot description files.

Steps done here:
1. find all .urdf / .xacro files in the paths given by the user
2. turn .xacro files into plain URDF text (using the xacro library)
3. parse the URDF text with yourdfpy
4. find mesh files that are referenced with "package://..." paths
"""

# io.BytesIO lets us hand a string to yourdfpy as if it were a file
import io
# os is used for all file and folder handling
import os
# ElementTree reads XML, used to peek into package.xml files
import xml.etree.ElementTree as ET

# yourdfpy is the URDF parser
import yourdfpy

# Our own wrapper class around the parsed robot
from urdf_linter.core.model import RobotModel

# How many folders above the URDF a relative mesh path is also searched in
RELATIVE_SEARCH_LEVELS = 2

# File endings the linter cares about
ROBOT_EXTENSIONS = (".urdf", ".xacro")


class LoadError(Exception):
    """Raised when a file cannot be turned into a robot at all."""


class NotARobot(Exception):
    """Raised when a xacro file is only a macro library (no links inside)."""


# ---------------------------------------------------------------------------
# 1. Finding files
# ---------------------------------------------------------------------------

def find_robot_files(paths):
    """Return a sorted list of all .urdf / .xacro files inside the paths."""
    # The result list
    found = []
    # Go through everything the user typed on the command line
    for path in paths:
        # A folder: walk through it and all of its sub-folders
        if os.path.isdir(path):
            for folder, sub_folders, file_names in os.walk(path):
                # Do not descend into hidden folders such as .git
                sub_folders[:] = [name for name in sub_folders if not name.startswith(".")]
                # Check every file in this folder
                for file_name in file_names:
                    # Keep it when the ending is .urdf or .xacro
                    if file_name.endswith(ROBOT_EXTENSIONS):
                        found.append(os.path.join(folder, file_name))
        # A single file: keep it as it is (even with an unusual ending)
        else:
            found.append(path)
    # Sort so the output order is always the same
    return sorted(found)


# ---------------------------------------------------------------------------
# 2. Xacro -> URDF text
# ---------------------------------------------------------------------------

def xacro_to_urdf_text(path):
    """Run xacro on a file and return the resulting URDF as a string."""
    # Import here so plain .urdf files work even when xacro is not installed
    try:
        import xacro
    except ImportError as error:
        # Explain clearly what is missing
        raise LoadError(
            "xacro is not installed (pip install xacro, or source ROS 2)"
        ) from error
    # xacro raises many different exception types, so catch them all
    try:
        # process_file expands all macros and returns an XML document
        document = xacro.process_file(path)
    except BaseException as error:  # xacro sometimes calls sys.exit()
        # Never swallow Ctrl+C from the user
        if isinstance(error, KeyboardInterrupt):
            raise
        # Turn any xacro problem into our own error type
        raise LoadError(f"xacro failed: {error}") from error
    # Convert the XML document into a text string
    return document.toxml()


# ---------------------------------------------------------------------------
# 3. Loading one file
# ---------------------------------------------------------------------------

def load_robot(path):
    """Load a .urdf or .xacro file and return a RobotModel."""
    # The file must exist
    if not os.path.isfile(path):
        raise LoadError("file does not exist")
    # Xacro files need to be expanded first
    if path.endswith(".xacro"):
        urdf_text = xacro_to_urdf_text(path)
    else:
        # Plain URDF: just read the text
        with open(path, "r", encoding="utf-8") as handle:
            urdf_text = handle.read()
    # Parse the text and wrap it into our model class
    return load_robot_from_text(urdf_text, path)


def load_robot_from_text(urdf_text, path="<text>"):
    """Parse URDF text and return a RobotModel (path is used for messages)."""
    # --- first look at the raw XML ourselves --------------------------------
    try:
        # fromstring turns the text into a tree of XML elements
        root = ET.fromstring(urdf_text.encode("utf-8"))
    except ET.ParseError as error:
        # The text is not valid XML at all
        raise LoadError(f"invalid XML: {error}") from error
    # The outermost tag of a URDF must be <robot>
    if root.tag != "robot":
        raise LoadError(f"root tag is <{root.tag}>, expected <robot>")
    # A xacro file with macros only produces a robot without links
    if root.find("link") is None:
        raise NotARobot("file contains no links (macro library?)")
    # yourdfpy crashes when the robot has no name, so give it an empty one
    # (the structure check reports the missing name as a warning later)
    if "name" not in root.attrib:
        root.set("name", "")
    # Turn the (possibly repaired) XML tree back into bytes for the parser
    urdf_bytes = ET.tostring(root)
    # --- now let yourdfpy do the real parsing -------------------------------
    try:
        # We switch off mesh loading and the scene graph: broken files would
        # crash there, and the linter does those steps itself later.
        urdf = yourdfpy.URDF.load(
            io.BytesIO(urdf_bytes),
            build_scene_graph=False,
            load_meshes=False,
        )
    except Exception as error:
        # Report the parser message to the user (bad numbers, missing tags)
        raise LoadError(f"could not parse URDF: {error!r}") from error
    # Folder of the file, mesh paths are looked up relative to it
    base_dir = os.path.dirname(os.path.abspath(path))
    # Wrap everything into our model class
    return RobotModel(path=path, robot=urdf.robot, base_dir=base_dir, urdf_text=urdf_text)


# ---------------------------------------------------------------------------
# 4. Finding mesh files
# ---------------------------------------------------------------------------

def find_package_dir(package_name, start_dir):
    """Find the folder of a ROS package (None if it cannot be found)."""
    # First try: ask ROS 2 itself (works when the workspace is sourced)
    try:
        from ament_index_python.packages import get_package_share_directory
        return get_package_share_directory(package_name)
    except Exception:
        # ROS not available or package not installed, try the next idea
        pass
    # Second try: walk up the folders, starting at the URDF file
    folder = os.path.abspath(start_dir)
    while True:
        # A package.xml in this folder tells us the package name
        package_xml = os.path.join(folder, "package.xml")
        if os.path.isfile(package_xml):
            try:
                # Read <name>...</name> from package.xml
                name = ET.parse(package_xml).getroot().findtext("name", "").strip()
            except ET.ParseError:
                # Broken package.xml, ignore it
                name = ""
            # Found the right package
            if name == package_name:
                return folder
        # Also accept a folder that simply has the package name
        candidate = os.path.join(folder, package_name)
        if os.path.isdir(candidate):
            return candidate
        # Go one folder up
        parent = os.path.dirname(folder)
        # Stop when we reached the top of the file system
        if parent == folder:
            return None
        folder = parent


def resolve_mesh_path(filename, base_dir):
    """Turn a mesh filename from the URDF into a real path (or None)."""
    # Style 1: package://package_name/path/inside/package.stl
    if filename.startswith("package://"):
        # Remove the prefix and split into package name and the rest
        rest = filename[len("package://"):]
        package_name, _, relative_path = rest.partition("/")
        # Find the folder of the package
        package_dir = find_package_dir(package_name, base_dir)
        # Unknown package: we cannot resolve the path
        if package_dir is None:
            return None
        # Glue the package folder and the relative path together
        return os.path.join(package_dir, relative_path)
    # Style 2: file:///absolute/path.stl
    if filename.startswith("file://"):
        return filename[len("file://"):]
    # Style 3: an absolute path
    if os.path.isabs(filename):
        return filename
    # Style 4: a path relative to the URDF file
    direct = os.path.join(base_dir, filename)
    if os.path.isfile(direct):
        return direct
    # Not found there.  Some robots write the path relative to the package
    # folder instead (one or two folders above the URDF), so try those too.
    folder = base_dir
    for _ in range(RELATIVE_SEARCH_LEVELS):
        # Go one folder up
        folder = os.path.dirname(folder)
        candidate = os.path.join(folder, filename)
        if os.path.isfile(candidate):
            return candidate
    # Nowhere to be found: return the direct path, the caller reports it
    return direct


def is_plain_relative(filename):
    """True when a mesh filename is a relative path (no package://, file://, /)."""
    return not (
        filename.startswith("package://")
        or filename.startswith("file://")
        or os.path.isabs(filename)
    )
