"""Forward and inverse kinematics, written from scratch with numpy.

Forward kinematics (FK): joint angles  ->  position of every link.
Inverse kinematics (IK): wanted position of the tip  ->  joint angles.

We do not use a library here on purpose: the code is short, easy to read,
and it keeps working on robot files that other tools refuse to load.
"""

# math for pi
import math

# numpy for all matrix maths
import numpy as np

# Usual names of the tool frame, most preferred first
PREFERRED_TIP_NAMES = ("tool0", "tcp", "flange", "ee_link")

# Joint types that can move
MOVABLE_TYPES = ("revolute", "continuous", "prismatic")


# ---------------------------------------------------------------------------
# Small maths helpers
# ---------------------------------------------------------------------------

def rotation_about_axis(axis, angle):
    """Return a 4x4 matrix that rotates by "angle" (radians) around "axis".

    This is Rodrigues' rotation formula:  R = I + sin(a) K + (1 - cos(a)) K^2
    where K is the cross product matrix of the unit axis.
    """
    # Make the axis unit length (a zero axis is replaced by z to avoid a crash)
    length = np.linalg.norm(axis)
    x, y, z = (axis / length) if length > 1e-12 else (0.0, 0.0, 1.0)
    # Cross product matrix K of the axis
    k = np.array([[0.0, -z, y], [z, 0.0, -x], [-y, x, 0.0]])
    # Start with a 4x4 identity matrix
    matrix = np.eye(4)
    # Fill the upper left 3x3 block with the rotation
    matrix[:3, :3] = np.eye(3) + math.sin(angle) * k + (1.0 - math.cos(angle)) * (k @ k)
    # Hand the matrix back
    return matrix


def translation_along_axis(axis, distance):
    """Return a 4x4 matrix that moves by "distance" (metres) along "axis"."""
    # Make the axis unit length (a zero axis gives no motion)
    length = np.linalg.norm(axis)
    unit = (axis / length) if length > 1e-12 else np.zeros(3)
    # Start with a 4x4 identity matrix
    matrix = np.eye(4)
    # The last column holds the translation
    matrix[:3, 3] = unit * distance
    # Hand the matrix back
    return matrix


# ---------------------------------------------------------------------------
# The kinematics class
# ---------------------------------------------------------------------------

class Kinematics:
    """Kinematics of one robot.  Needs a robot with a valid tree structure."""

    def __init__(self, model):
        """Prepare everything that does not change between poses."""
        # Keep the robot model
        self.model = model
        # Name of the root link (the tree check guarantees there is one)
        self.root = model.root_links()[0]
        # Joints in "top down" order: a joint always comes after its parent
        self.ordered_joints = self._order_joints()
        # The joints we can move freely (no fixed joints, no mimic joints)
        self.movable = model.movable_joints()
        # Their names, in the same order
        self.movable_names = [joint.name for joint in self.movable]
        # Lower and upper limit of every movable joint
        self.ranges = [self._joint_range(joint) for joint in self.movable]

    def _order_joints(self):
        """Walk through the tree from the root and list the joints in order."""
        # The result list
        ordered = []
        # Links whose children still have to be visited
        to_visit = [self.root]
        while to_visit:
            # Take the next link
            link_name = to_visit.pop(0)
            # Add all joints that start at this link
            for joint in self.model.child_joints(link_name):
                ordered.append(joint)
                # Their child links are visited later
                to_visit.append(joint.child)
        # Hand the ordered list back
        return ordered

    @staticmethod
    def _joint_range(joint):
        """Return (lower, upper) of a joint, with sensible defaults."""
        # Continuous joints turn forever, one full turn covers everything
        if joint.type == "continuous" or joint.limit is None:
            return (-math.pi, math.pi)
        # Missing numbers count as 0, as the URDF standard says
        lower = 0.0 if joint.limit.lower is None else joint.limit.lower
        upper = 0.0 if joint.limit.upper is None else joint.limit.upper
        # Sort the two numbers so inverted limits do not break the sampling
        return (min(lower, upper), max(lower, upper))

    # -----------------------------------------------------------------------
    # Joint configurations
    # -----------------------------------------------------------------------

    def home_config(self):
        """Return the home pose: every joint at 0, moved into its limits."""
        # np.clip pushes 0 into the range [lower, upper] of every joint
        return np.array([np.clip(0.0, lower, upper) for lower, upper in self.ranges])

    def random_configs(self, count, seed=0):
        """Return "count" random joint configurations inside the limits."""
        # A seeded generator gives the same numbers on every run
        generator = np.random.default_rng(seed)
        # Lower and upper limits as two arrays
        lower = np.array([r[0] for r in self.ranges])
        upper = np.array([r[1] for r in self.ranges])
        # Uniform random numbers between lower and upper, one row per pose
        return generator.uniform(lower, upper, size=(count, len(self.ranges)))

    def clip_to_limits(self, config):
        """Push every joint value back into its limits."""
        # Lower and upper limits as two arrays
        lower = np.array([r[0] for r in self.ranges])
        upper = np.array([r[1] for r in self.ranges])
        # np.clip limits each value to its own range
        return np.clip(config, lower, upper)

    def _joint_value(self, joint, values):
        """Return the position of one joint for the given named values."""
        # Mimic joints copy another joint: value = multiplier * other + offset
        if joint.mimic is not None:
            # Value of the joint that is being copied (0 if unknown)
            other = values.get(joint.mimic.joint, 0.0)
            # Multiplier defaults to 1 and offset to 0
            multiplier = 1.0 if joint.mimic.multiplier is None else joint.mimic.multiplier
            offset = 0.0 if joint.mimic.offset is None else joint.mimic.offset
            return multiplier * other + offset
        # Normal joints: look the value up by name (0 if not given)
        return values.get(joint.name, 0.0)

    # -----------------------------------------------------------------------
    # Forward kinematics
    # -----------------------------------------------------------------------

    def forward(self, config):
        """Return a dict  link name -> 4x4 pose of the link in the root frame."""
        # Turn the array of joint values into a dict  joint name -> value
        values = dict(zip(self.movable_names, config))
        # The root link sits at the origin
        poses = {self.root: np.eye(4)}
        # Go down the tree, a parent pose is always known before its children
        for joint in self.ordered_joints:
            # Fixed transform from the parent link to the joint (<origin> tag)
            origin = np.eye(4) if joint.origin is None else joint.origin
            # Motion of the joint itself
            if joint.type in ("revolute", "continuous"):
                # Rotation around the joint axis
                motion = rotation_about_axis(joint.axis, self._joint_value(joint, values))
            elif joint.type == "prismatic":
                # Sliding along the joint axis
                motion = translation_along_axis(joint.axis, self._joint_value(joint, values))
            else:
                # Fixed (and unsupported) joints do not move
                motion = np.eye(4)
            # child pose = parent pose * origin * motion
            poses[joint.child] = poses[joint.parent] @ origin @ motion
        # Hand all poses back
        return poses

    # -----------------------------------------------------------------------
    # Chains and tips
    # -----------------------------------------------------------------------

    def chain_to(self, link_name):
        """Return the movable joints between the root and the given link."""
        # Collect the joints while walking up from the link to the root
        chain = []
        current = link_name
        while current != self.root:
            # The joint above the current link
            joint = self.model.parent_joint(current)
            # Keep it when it can move (mimic joints are left out)
            if joint.type in MOVABLE_TYPES and joint.mimic is None:
                chain.append(joint)
            # Continue with the parent link
            current = joint.parent
        # We walked bottom-up, so reverse the list
        return chain[::-1]

    def main_tip(self):
        """Return the leaf link that is most likely the tool of the robot.

        Rule 1: the leaf with the most movable joints above it.
        Rule 2: when several leaves tie, prefer the usual tool frame names
                (ROS-Industrial robots call it "tool0").
        """
        # Leaf links are links without child joints
        leaves = [name for name in self.model.link_names() if not self.model.child_joints(name)]
        # Longest chain length among all leaves
        longest = max(len(self.chain_to(name)) for name in leaves)
        # Keep only the leaves with that chain length
        candidates = [name for name in leaves if len(self.chain_to(name)) == longest]
        # Look for a well-known tool frame name among them
        for preferred in PREFERRED_TIP_NAMES:
            for name in candidates:
                if name == preferred or name.endswith("_" + preferred):
                    return name
        # No well-known name: take the first candidate
        return candidates[0]

    # -----------------------------------------------------------------------
    # Jacobian and inverse kinematics
    # -----------------------------------------------------------------------

    def position_jacobian(self, config, tip):
        """Return the 3 x N matrix that maps joint speeds to tip velocity.

        Column for a revolute joint:  axis x (tip position - joint position)
        Column for a prismatic joint: axis
        Joints that are not above the tip get a zero column.
        """
        # Poses of all links for this configuration
        poses = self.forward(config)
        # Position of the tip in the root frame
        tip_position = poses[tip][:3, 3]
        # Names of the joints that actually move the tip
        chain_names = {joint.name for joint in self.chain_to(tip)}
        # Start with zeros: 3 rows (x, y, z), one column per movable joint
        jacobian = np.zeros((3, len(self.movable)))
        # Fill one column per joint
        for column, joint in enumerate(self.movable):
            # Joints outside the chain do not move the tip
            if joint.name not in chain_names:
                continue
            # The joint frame is the frame of its child link
            child_pose = poses[joint.child]
            # Unit joint axis, rotated into the root frame
            axis = child_pose[:3, :3] @ (joint.axis / np.linalg.norm(joint.axis))
            if joint.type == "prismatic":
                # Sliding joints move the tip straight along the axis
                jacobian[:, column] = axis
            else:
                # Rotating joints move the tip on a circle around the axis
                jacobian[:, column] = np.cross(axis, tip_position - child_pose[:3, 3])
        # Hand the matrix back
        return jacobian

    def solve_ik(self, target, tip, start, iterations=100, tolerance=1e-3, damping=0.05):
        """Find joint values that put the tip at "target" (position only).

        Method: damped least squares.  In every step we move the joints by
            dq = J^T (J J^T + damping^2 I)^-1 * error
        which is a stable version of "dq = inverse(J) * error".
        Returns (config, success).
        """
        # Start from the given configuration
        config = np.array(start, dtype=float)
        # Repeat small improvement steps
        for _ in range(iterations):
            # Where is the tip now and how far away is the target?
            error = target - self.forward(config)[tip][:3, 3]
            # Close enough: done
            if np.linalg.norm(error) < tolerance:
                return config, True
            # Jacobian at the current configuration
            jacobian = self.position_jacobian(config, tip)
            # Damped least squares step (solve is faster and safer than inverse)
            step = jacobian.T @ np.linalg.solve(
                jacobian @ jacobian.T + damping ** 2 * np.eye(3), error
            )
            # Apply the step and stay inside the joint limits
            config = self.clip_to_limits(config + step)
        # Final test after the last step
        error = target - self.forward(config)[tip][:3, 3]
        return config, bool(np.linalg.norm(error) < tolerance)
