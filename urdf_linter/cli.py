"""Command line program:  urdf-lint robot.urdf other.xacro folder/

The program loads every file, runs all checks, prints the result and returns
exit code 0 (everything fine) or 1 (at least one file has errors).
"""

# argparse reads the command line arguments
import argparse
# sys gives access to the command line and to stdout
import sys

# Version number of the linter
from urdf_linter import __version__
# The function that runs all checks on one file
from urdf_linter.runner import lint_file
# Functions that find files
from urdf_linter.loader import find_robot_files
# Function that prints a report as plain text
from urdf_linter.report_text import format_text


def build_parser():
    """Create the object that understands the command line arguments."""
    # Program name and help text
    parser = argparse.ArgumentParser(
        prog="urdf-lint",
        description="Sanity linter for URDF / Xacro robot description files.",
    )
    # One or more files or folders to check
    parser.add_argument("paths", nargs="+", help=".urdf / .xacro files or folders")
    # --strict turns warnings into failures
    parser.add_argument(
        "--strict", action="store_true", help="treat warnings as errors"
    )
    # --version prints the version and stops
    parser.add_argument("--version", action="version", version=__version__)
    # Hand the parser back
    return parser


def main(argv=None):
    """Run the linter.  Returns the exit code for the shell."""
    # Read the command line (argv=None means "use the real command line")
    args = build_parser().parse_args(argv)
    # Find all robot files in the given paths
    files = find_robot_files(args.paths)
    # Nothing to do is not an error (important for pre-commit hooks)
    if not files:
        print("urdf-lint: no .urdf / .xacro files found")
        return 0
    # Lint every file and collect the reports
    reports = [lint_file(path) for path in files]
    # Print the plain text report of every file
    for report in reports:
        print(format_text(report))
    # The run failed when at least one file did not pass
    failed = [report for report in reports if not report.passed(strict=args.strict)]
    # Print one summary line at the end
    print(f"urdf-lint: {len(reports) - len(failed)} of {len(reports)} file(s) passed")
    # Exit code 1 tells git / CI that something is wrong
    return 1 if failed else 0


# Allows "python urdf_linter/cli.py ..." in addition to "python -m urdf_linter"
if __name__ == "__main__":
    sys.exit(main())
