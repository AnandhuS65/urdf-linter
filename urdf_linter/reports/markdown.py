"""Turns FileReports into Markdown (for pull requests) and JSON (for tools)."""

# json writes the machine readable report
import json

# Severity constants
from urdf_linter.core.results import ERROR, WARN

# Icon shown next to every status word (the word itself is always printed
# too, so the meaning never depends on the icon or its colour alone)
STATUS_ICONS = {"PASS": "✅", "WARN": "⚠️", "FAIL": "❌", "SKIP": "⏭️"}


def file_status(report, strict=False):
    """Return PASS, WARN or FAIL for one whole file."""
    # Errors (or warnings in strict mode) make the file fail
    if not report.passed(strict=strict):
        return "FAIL"
    # Passed, but with warnings
    if report.count(WARN) > 0:
        return "WARN"
    # Completely clean
    return "PASS"


def escape_cell(text):
    """Make a text safe for a Markdown table cell."""
    # A | would end the cell, a line break would end the table row
    return text.replace("|", "\\|").replace("\n", " ")


def format_markdown(report, strict=False, image=None):
    """Return the Markdown report of one file (a heading and a table).

    image is an optional path or URL of the SVG picture to show below.
    """
    # Status of the whole file
    status = file_status(report, strict)
    # Heading: icon, status word, file name and robot name
    lines = [
        f"### {STATUS_ICONS[status]} {status} · `{report.path}`"
        + (f" · robot `{report.robot_name}`" if report.robot_name else ""),
        "",
        # Table header and the separator line Markdown needs below it
        "| Check | Status | Details |",
        "|---|---|---|",
    ]
    # One table row per check
    for check in report.checks:
        # Status of this check with its icon
        check_status = check.status()
        cell = f"{STATUS_ICONS[check_status]} {check_status}"
        # Details: the skip reason or all findings, one per line
        if check.skipped:
            details = [check.skip_reason]
        else:
            details = [
                f"**{finding.severity}** "
                + (f"`{finding.subject}`: " if finding.subject else "")
                + finding.message
                for finding in check.findings
            ]
        # <br> is a line break inside a Markdown table cell
        lines.append(f"| {check.title} | {cell} | {escape_cell('<br>'.join(details))} |")
    # Optional picture below the table
    if image:
        lines += ["", f"![Reach envelope of {report.robot_name or report.path}]({image})"]
    # Join the lines into one string
    return "\n".join(lines)


def target_status(report, target):
    """Return the worst status of the checks of one simulator.

    target is "mujoco" or "gazebo".  Returns None when that simulator was
    not asked for, so the tables can show a dash.
    """
    # Statuses of all checks whose id starts with "mujoco." / "gazebo."
    statuses = [check.status() for check in report.checks if check.check_id.startswith(target + ".")]
    if not statuses:
        return None
    # The worst one counts; only skipped checks give SKIP
    for status in ("FAIL", "WARN", "PASS"):
        if status in statuses:
            return status
    return "SKIP"


def status_cell(status):
    """Return a table cell for a status: icon and word, or a dash."""
    return "-" if status is None else f"{STATUS_ICONS[status]} {status}"


def format_summary_table(reports, strict=False):
    """Return one Markdown table with one row per file (for the README)."""
    # Table header and separator line
    lines = [
        "| File | Result | MuJoCo | Gazebo | Errors | Warnings | Mass (kg) | Max reach (m) | IK success |",
        "|---|---|---|---|---|---|---|---|---|",
    ]
    # One row per file
    for report in reports:
        # Status of the file with its icon
        status = file_status(report, strict)
        # Numbers from the kinematic checks ("-" when they did not run)
        reach = report.extras.get("reach")
        reach_text = f"{reach['max_reach']:.2f}" if reach else "-"
        ik = report.extras.get("ik_success_rate")
        ik_text = f"{ik * 100:.0f} %" if ik is not None else "-"
        # Total mass from the mass ratio check ("-" when it did not run)
        mass = report.extras.get("total_mass")
        mass_text = f"{mass:.2f}" if mass is not None else "-"
        # Glue the row together
        lines.append(
            f"| `{report.path}` | {STATUS_ICONS[status]} {status} "
            f"| {status_cell(target_status(report, 'mujoco'))} "
            f"| {status_cell(target_status(report, 'gazebo'))} | {report.count(ERROR)} "
            f"| {report.count(WARN)} | {mass_text} | {reach_text} | {ik_text} |"
        )
    # Join the lines into one string
    return "\n".join(lines)


def report_to_dict(report, strict=False):
    """Turn one FileReport into plain dicts and lists (for JSON)."""
    # Copy the reach numbers without the big array of sample points
    reach = report.extras.get("reach")
    reach_summary = None
    if reach:
        reach_summary = {
            key: reach[key] for key in ("tip", "max_reach", "bounds_min", "bounds_max", "dof")
        }
    # Build the dict for this file
    return {
        "path": report.path,
        "robot": report.robot_name,
        "status": file_status(report, strict),
        # Worst status per simulator (None when it was not asked for)
        "targets": {target: target_status(report, target) for target in ("mujoco", "gazebo")},
        "errors": report.count(ERROR),
        "warnings": report.count(WARN),
        "total_mass": report.extras.get("total_mass"),
        "reach": reach_summary,
        "ik_success_rate": report.extras.get("ik_success_rate"),
        "checks": [
            {
                "id": check.check_id,
                "title": check.title,
                "status": check.status(),
                "findings": [
                    {"severity": f.severity, "subject": f.subject, "message": f.message}
                    for f in check.findings
                ],
            }
            for check in report.checks
        ],
    }


def format_json(reports, strict=False):
    """Return all reports as one JSON string."""
    # indent=2 makes the file readable for humans too
    return json.dumps([report_to_dict(report, strict) for report in reports], indent=2)
