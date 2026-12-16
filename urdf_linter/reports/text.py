"""Turns a FileReport into plain text for the terminal."""


def format_text(report):
    """Return the report of one file as a multi-line string."""
    # First line: file name and robot name
    lines = [f"== {report.path}  (robot: {report.robot_name or '?'})"]
    # One line per check with its status
    for check in report.checks:
        # Example:  [PASS] Links and joints form one tree
        lines.append(f"  [{check.status():4}] {check.title}")
        # A skipped check shows the reason
        if check.skipped:
            lines.append(f"           reason: {check.skip_reason}")
        # Below the check: every finding with its severity
        for finding in check.findings:
            # The subject (link / joint name) is optional
            subject = f"{finding.subject}: " if finding.subject else ""
            lines.append(f"           {finding.severity:5} {subject}{finding.message}")
    # Join the lines into one string
    return "\n".join(lines)
