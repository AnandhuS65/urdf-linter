"""Command line program:  urdf-lint robot.urdf other.xacro folder/

The program loads every file, runs all checks, prints the result and returns
exit code 0 (everything fine) or 1 (at least one file has errors).
"""

# argparse reads the command line arguments
import argparse
# os is used for folders and file names
import os
# re is used to build safe file names for the pictures
import re
# sys gives access to the command line and to stdout
import sys

# Version number of the linter
from urdf_linter import __version__
# Function that finds robot files in folders
from urdf_linter.core.loader import find_robot_files
# Markdown and JSON report writers
from urdf_linter.reports.markdown import format_json, format_markdown, format_summary_table
# Plain text report writer
from urdf_linter.reports.text import format_text
# The function that runs all checks on one file
from urdf_linter.runner import KNOWN_TARGETS, lint_file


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
    # --target adds the checks of one or more simulators
    parser.add_argument(
        "--target", nargs="+", choices=KNOWN_TARGETS, default=[], metavar="SIM",
        help="also check what these simulators will do with the robot: "
             + ", ".join(KNOWN_TARGETS),
    )
    # --format chooses how the result is printed
    parser.add_argument(
        "--format", choices=("text", "markdown", "json"), default="text",
        help="output format printed to the terminal (default: text)",
    )
    # --report-dir writes report.md, report.json and one SVG per robot
    parser.add_argument(
        "--report-dir", metavar="DIR",
        help="also write report.md, report.json and SVG pictures into DIR",
    )
    # --image-url is a pattern for the picture links in report.md.
    # {name} is replaced by the picture file name.  CI uses it to link
    # pictures that are stored on a web address.
    parser.add_argument(
        "--image-url", metavar="PATTERN", default="{name}",
        help="pattern for picture links in report.md, {name} = file name "
             "(default: '{name}', a link relative to report.md)",
    )
    # --version prints the version and stops
    parser.add_argument("--version", action="version", version=__version__)
    # Hand the parser back
    return parser


def picture_name(path):
    """Turn a file path into a safe picture file name.

    Example:  robots/arm.urdf.xacro  ->  robots_arm_urdf_xacro.svg
    """
    # Replace everything that is not a letter, digit or minus by an underscore
    return re.sub(r"[^A-Za-z0-9-]+", "_", path).strip("_") + ".svg"


def write_report_dir(reports, directory, strict, image_url="{name}"):
    """Write report.md, report.json and the SVG pictures into a folder."""
    # Import here: matplotlib is slow to load and only needed for pictures
    from urdf_linter.reports.svg import write_reach_svg

    # Create the folder when it does not exist yet
    os.makedirs(directory, exist_ok=True)
    # The Markdown report starts with a summary table of all files
    parts = ["## URDF lint report", "", format_summary_table(reports, strict), ""]
    # Then one section per file
    for report in reports:
        # Try to draw the picture of this robot
        name = picture_name(report.path)
        has_picture = write_reach_svg(report, os.path.join(directory, name))
        # Build the picture link from the pattern ({name} -> file name)
        image = image_url.replace("{name}", name) if has_picture else None
        parts.append(format_markdown(report, strict, image=image))
        parts.append("")
    # Write the Markdown file
    with open(os.path.join(directory, "report.md"), "w", encoding="utf-8") as handle:
        handle.write("\n".join(parts))
    # Write the JSON file
    with open(os.path.join(directory, "report.json"), "w", encoding="utf-8") as handle:
        handle.write(format_json(reports, strict) + "\n")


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
    reports = [lint_file(path, args.target) for path in files]
    # The run failed when at least one file did not pass
    failed = [report for report in reports if not report.passed(strict=args.strict)]
    # Print the result in the format the user asked for
    if args.format == "json":
        # JSON: one document with all files
        print(format_json(reports, args.strict))
    elif args.format == "markdown":
        # Markdown: summary table first, then one section per file
        print(format_summary_table(reports, args.strict))
        for report in reports:
            print()
            print(format_markdown(report, args.strict))
    else:
        # Plain text: one block per file and a summary line at the end
        for report in reports:
            print(format_text(report))
        print(f"urdf-lint: {len(reports) - len(failed)} of {len(reports)} file(s) passed")
    # Optionally write the report files and pictures
    if args.report_dir:
        write_report_dir(reports, args.report_dir, args.strict, args.image_url)
    # Exit code 1 tells git / CI that something is wrong
    return 1 if failed else 0


# Allows "python urdf_linter/cli.py ..." in addition to "python -m urdf_linter"
if __name__ == "__main__":
    sys.exit(main())
