"""Small data classes that describe what the linter found.

Every check produces a list of "Finding" objects.  A Finding is one problem
(or one piece of information) about one link or joint of the robot.
"""

# dataclass writes the __init__ function for us
from dataclasses import dataclass, field

# ---------------------------------------------------------------------------
# Severity levels
# ---------------------------------------------------------------------------

# INFO  = just information, nothing is wrong
INFO = "INFO"
# WARN  = suspicious, probably a mistake, but the robot may still work
WARN = "WARN"
# ERROR = definitely broken, the linter exits with a failure code
ERROR = "ERROR"

# Order of the levels, used to find the "worst" finding in a list
SEVERITY_ORDER = {INFO: 0, WARN: 1, ERROR: 2}


# ---------------------------------------------------------------------------
# One finding
# ---------------------------------------------------------------------------

@dataclass
class Finding:
    """One message produced by one check."""

    # Severity level: INFO, WARN or ERROR (see the constants above)
    severity: str
    # Name of the link or joint the message is about ("" = whole robot)
    subject: str
    # Human readable explanation of the problem
    message: str


# ---------------------------------------------------------------------------
# Result of one check (for example "inertia is positive definite")
# ---------------------------------------------------------------------------

@dataclass
class CheckResult:
    """All findings of one check, plus a title for the report table."""

    # Short machine friendly id, e.g. "inertia.positive_definite"
    check_id: str
    # Human friendly title shown in the pass/fail table
    title: str
    # List of findings (an empty list means the check passed cleanly)
    findings: list = field(default_factory=list)
    # True when the check could not run (e.g. the robot tree is broken)
    skipped: bool = False
    # Reason why the check was skipped (only used when skipped is True)
    skip_reason: str = ""

    def status(self):
        """Return PASS, WARN, FAIL or SKIP for the report table."""
        # A skipped check has its own status
        if self.skipped:
            return "SKIP"
        # Collect the severities of all findings of this check
        severities = [finding.severity for finding in self.findings]
        # Any error makes the whole check fail
        if ERROR in severities:
            return "FAIL"
        # No error but at least one warning
        if WARN in severities:
            return "WARN"
        # Only INFO messages (or nothing at all) means the check passed
        return "PASS"


# ---------------------------------------------------------------------------
# Result of one whole file
# ---------------------------------------------------------------------------

@dataclass
class FileReport:
    """Everything the linter knows about one .urdf / .xacro file."""

    # Path of the file that was checked
    path: str
    # Name of the robot (from <robot name="...">), "" if unknown
    robot_name: str = ""
    # List of CheckResult objects, one per check that was run
    checks: list = field(default_factory=list)
    # Extra numbers for the report (reach radius, sampled points, ...)
    extras: dict = field(default_factory=dict)

    def count(self, severity):
        """Count how many findings of the given severity exist in this file."""
        # Start counting at zero
        total = 0
        # Look at every check ...
        for check in self.checks:
            # ... and at every finding inside it
            for finding in check.findings:
                # Count it when the severity matches
                if finding.severity == severity:
                    total += 1
        # Give the number back
        return total

    def passed(self, strict=False):
        """True when the file has no errors (and no warnings in strict mode)."""
        # Any error means the file failed
        if self.count(ERROR) > 0:
            return False
        # In strict mode warnings also count as failures
        if strict and self.count(WARN) > 0:
            return False
        # Otherwise the file is fine
        return True
