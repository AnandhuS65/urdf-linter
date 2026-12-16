"""Helper functions shared by the test files."""

# os is used to build file paths
import os

# Loader function that parses URDF text
from urdf_linter.loader import load_robot_from_text

# Folder that holds the example robots (one level above the tests folder)
EXAMPLES = os.path.join(os.path.dirname(__file__), "..", "examples")
# Paths of the three example files
GOOD_ARM = os.path.join(EXAMPLES, "good_arm.urdf")
BROKEN_ARM = os.path.join(EXAMPLES, "broken_arm.urdf")
XACRO_ARM = os.path.join(EXAMPLES, "two_link.urdf.xacro")


def model_from(body, path="<test>"):
    """Build a RobotModel from the inside of a <robot> tag."""
    # Wrap the body into a robot tag and parse it
    return load_robot_from_text(f'<robot name="test">{body}</robot>', path)


def severities(result):
    """Return the list of severities of all findings of a CheckResult."""
    return [finding.severity for finding in result.findings]


def messages(result):
    """Return all messages of a CheckResult joined into one string."""
    return " | ".join(f"{f.subject}: {f.message}" for f in result.findings)
