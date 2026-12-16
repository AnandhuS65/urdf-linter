"""A thin wrapper around the parsed robot with helper functions.

yourdfpy gives us a "Robot" object with a list of links and a list of joints.
The checks often need questions answered such as "which joint is the parent of
this link?".  Those helper functions live here so every check can share them.
"""

# dataclass writes the __init__ function for us
from dataclasses import dataclass


@dataclass
class RobotModel:
    """One loaded robot description file."""

    # Path of the original file on disk (.urdf or .xacro)
    path: str
    # The parsed robot from yourdfpy (has .name, .links and .joints)
    robot: object
    # Folder of the original file, used to find mesh files
    base_dir: str
    # The URDF as text (for xacro files: the text after expanding the macros).
    # The simulator targets hand this text to MuJoCo and Gazebo.
    urdf_text: str = ""

    # -----------------------------------------------------------------------
    # Simple lists
    # -----------------------------------------------------------------------

    def links(self):
        """Return the list of all links of the robot."""
        return self.robot.links

    def joints(self):
        """Return the list of all joints of the robot."""
        return self.robot.joints

    def link_names(self):
        """Return the names of all links (in file order)."""
        return [link.name for link in self.robot.links]

    # -----------------------------------------------------------------------
    # Tree questions
    # -----------------------------------------------------------------------

    def parent_joint(self, link_name):
        """Return the joint whose child is this link (None for the root)."""
        # Look at every joint of the robot
        for joint in self.robot.joints:
            # The joint we want has our link as its child
            if joint.child == link_name:
                return joint
        # No joint found, so this link is a root link
        return None

    def child_joints(self, link_name):
        """Return all joints that start at this link."""
        # Keep every joint whose parent is our link
        return [joint for joint in self.robot.joints if joint.parent == link_name]

    def root_links(self):
        """Return the names of all links that are not the child of any joint."""
        # Collect the names of all links that are a child of some joint
        children = {joint.child for joint in self.robot.joints}
        # A root link is a link that never appears as a child
        return [name for name in self.link_names() if name not in children]

    def get_link(self, link_name):
        """Return the link object with this name (None if it does not exist)."""
        # Look at every link of the robot
        for link in self.robot.links:
            # Return the first link with the right name
            if link.name == link_name:
                return link
        # Nothing found
        return None

    def movable_joints(self):
        """Return the joints that can actually move (not fixed, not mimic)."""
        # These joint types have one degree of freedom
        movable_types = ("revolute", "continuous", "prismatic")
        # Keep joints of those types that are not copies of another joint
        return [
            joint
            for joint in self.robot.joints
            if joint.type in movable_types and joint.mimic is None
        ]
