"""Rewrites the "live results" section of the README from a lint report.

The CI workflow runs this after every push to the main branch:

    python -m urdf_linter.reports.readme README.md docs/reports/report.json \
        --junit build/junit.xml

Only the text between the two marker comments is replaced, the rest of the
README is never touched.
"""

# argparse reads the command line arguments
import argparse
# json reads the lint report
import json
# os is used for file names
import os
# sys gives access to the exit function
import sys
# ElementTree reads the test result file written by pytest
import xml.etree.ElementTree as ET

# Same icons as in the Markdown report
from urdf_linter.reports.markdown import STATUS_ICONS

# The two marker comments in README.md (invisible when the README is shown)
START_MARKER = "<!-- METRICS:START -->"
END_MARKER = "<!-- METRICS:END -->"


def count_passed_tests(junit_path):
    """Return (passed, total) from a pytest --junitxml file."""
    # Read the XML file
    root = ET.parse(junit_path).getroot()
    # pytest wraps the result in <testsuites><testsuite .../></testsuites>
    suite = root if root.tag == "testsuite" else root.find("testsuite")
    # Read the counters from the attributes of the test suite
    total = int(suite.get("tests", 0))
    bad = int(suite.get("failures", 0)) + int(suite.get("errors", 0))
    skipped = int(suite.get("skipped", 0))
    # Passed tests are all tests minus the bad and skipped ones
    return total - bad - skipped, total


def picture_file(path):
    """Return the picture file name the linter uses for a robot file."""
    # Imported here to avoid loading the whole command line module at start
    from urdf_linter.cli import picture_name

    return picture_name(path)


def build_section(entries, picture_dir, tests=None):
    """Return the Markdown text that goes between the two markers."""
    # Start with the test result line (when a test file was given)
    lines = []
    if tests is not None:
        passed, total = tests
        # Icon and word, so the meaning does not depend on the icon alone
        icon = STATUS_ICONS["PASS"] if passed == total else STATUS_ICONS["FAIL"]
        lines += [f"**Unit tests:** {icon} {passed} of {total} passing", ""]
    # Table header and separator line
    lines += [
        "| Robot file | Result | MuJoCo | Gazebo | Errors | Warnings | Mass (kg) | Max reach (m) | IK success |",
        "|---|---|---|---|---|---|---|---|---|",
    ]
    # One table row per robot file
    for entry in entries:
        # Numbers that may be missing are shown as "-"
        mass = entry.get("total_mass")
        reach = entry.get("reach")
        ik = entry.get("ik_success_rate")
        # Result per simulator ("-" when it was not checked)
        targets = entry.get("targets") or {}
        cells = []
        for target in ("mujoco", "gazebo"):
            status = targets.get(target)
            cells.append("-" if status is None else f"{STATUS_ICONS[status]} {status}")
        lines.append(
            f"| `{entry['path']}` | {STATUS_ICONS[entry['status']]} {entry['status']} "
            f"| {cells[0]} | {cells[1]} "
            f"| {entry['errors']} | {entry['warnings']} "
            f"| {'-' if mass is None else format(mass, '.2f')} "
            f"| {'-' if not reach else format(reach['max_reach'], '.2f')} "
            f"| {'-' if ik is None else format(ik * 100, '.0f') + ' %'} |"
        )
    # Below the table: one reach picture per robot that has one
    for entry in entries:
        if entry.get("reach"):
            # Path of the picture, relative to the README
            picture = f"{picture_dir}/{picture_file(entry['path'])}"
            lines += ["", f"**`{entry['path']}`**", "",
                      f"![Reach envelope of {entry['robot']}]({picture})"]
    # Join the lines into one string
    return "\n".join(lines)


def replace_section(readme_text, section):
    """Return the README text with the part between the markers replaced."""
    # Both markers must be in the README, in the right order
    start = readme_text.find(START_MARKER)
    end = readme_text.find(END_MARKER)
    if start == -1 or end == -1 or end < start:
        raise ValueError(f"README needs {START_MARKER} followed by {END_MARKER}")
    # Keep everything up to and including the start marker
    before = readme_text[: start + len(START_MARKER)]
    # Keep everything from the end marker on
    after = readme_text[end:]
    # Put the new section in between, with empty lines around it
    return f"{before}\n\n{section}\n\n{after}"


def main(argv=None):
    """Command line entry point.  Returns the exit code."""
    # Describe the command line arguments
    parser = argparse.ArgumentParser(description="Update the results section of the README.")
    parser.add_argument("readme", help="path of README.md")
    parser.add_argument("report", help="path of report.json written by urdf-lint")
    parser.add_argument("--junit", help="pytest --junitxml file, adds the test count")
    args = parser.parse_args(argv)
    # Read the lint report
    with open(args.report, "r", encoding="utf-8") as handle:
        entries = json.load(handle)
    # Read the test result (optional)
    tests = count_passed_tests(args.junit) if args.junit else None
    # The pictures lie next to report.json; the README needs the path
    # relative to its own folder, with forward slashes for GitHub
    picture_dir = os.path.relpath(
        os.path.dirname(os.path.abspath(args.report)),
        os.path.dirname(os.path.abspath(args.readme)),
    ).replace(os.sep, "/")
    # Read the README, replace the section and write it back
    with open(args.readme, "r", encoding="utf-8") as handle:
        old_text = handle.read()
    new_text = replace_section(old_text, build_section(entries, picture_dir, tests))
    with open(args.readme, "w", encoding="utf-8") as handle:
        handle.write(new_text)
    # Tell the user whether anything changed
    print("README updated" if new_text != old_text else "README already up to date")
    return 0


# Run main() when started with "python -m urdf_linter.reports.readme"
if __name__ == "__main__":
    sys.exit(main())
