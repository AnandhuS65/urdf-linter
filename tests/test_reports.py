"""Tests for the Markdown / JSON / SVG reports and the CLI options."""

# json reads the JSON report back
import json

# Shared test helpers
from helpers import BROKEN_ARM, GOOD_ARM
# The functions under test
from urdf_linter.reports import markdown as rm
from urdf_linter.cli import main, picture_name
from urdf_linter.reports.svg import write_reach_svg
from urdf_linter.runner import lint_file


def test_markdown_table_for_good_arm():
    # The healthy arm gives a PASS heading and one row per check
    text = rm.format_markdown(lint_file(GOOD_ARM))
    assert text.startswith("### ✅ PASS")
    assert "| Inertia matrix is physically valid | ✅ PASS |" in text
    # One table row per check + heading + empty line + 2 table header lines
    assert len(text.splitlines()) == len(lint_file(GOOD_ARM).checks) + 4


def test_markdown_table_for_broken_arm():
    # The broken arm gives a FAIL heading and names the bad link
    text = rm.format_markdown(lint_file(BROKEN_ARM))
    assert text.startswith("### ❌ FAIL")
    assert "`link1`: inertia matrix is not positive definite" in text


def test_markdown_cells_are_escaped():
    # A | inside a message must not break the table
    assert rm.escape_cell("a|b\nc") == "a\\|b c"


def test_strict_mode_turns_warning_into_failure(tmp_path):
    # A robot whose only problem is a missing collision shape (a warning)
    path = tmp_path / "w.urdf"
    path.write_text(
        '<robot name="w"><link name="a"><visual><geometry><box size="1 1 1"/>'
        "</geometry></visual></link></robot>"
    )
    report = lint_file(str(path))
    assert rm.file_status(report) == "WARN"
    assert rm.file_status(report, strict=True) == "FAIL"
    # The exit code follows the same rule
    assert main([str(path)]) == 0
    assert main([str(path), "--strict"]) == 1


def test_summary_table_has_one_row_per_file():
    # Header, separator and two data rows
    reports = [lint_file(GOOD_ARM), lint_file(BROKEN_ARM)]
    lines = rm.format_summary_table(reports).splitlines()
    assert len(lines) == 4
    # The good arm weighs 9.5 kg, reaches 1.10 m and IK always works
    assert "| 9.50 | 1.10 | 100 % |" in lines[2]


def test_json_output_is_valid_and_complete(capsys):
    # --format json prints one JSON document
    assert main([GOOD_ARM, BROKEN_ARM, "--format", "json"]) == 1
    data = json.loads(capsys.readouterr().out)
    assert [entry["status"] for entry in data] == ["FAIL", "PASS"]
    # Files are sorted by name, so the good arm is the second entry.
    # The big array of sample points must not be in the JSON
    assert "points" not in data[1]["reach"]
    assert data[1]["ik_success_rate"] == 1.0


def test_svg_is_written_and_repeatable(tmp_path):
    # Draw the same picture twice
    report = lint_file(GOOD_ARM)
    assert write_reach_svg(report, tmp_path / "a.svg")
    assert write_reach_svg(report, tmp_path / "b.svg")
    first = (tmp_path / "a.svg").read_text()
    # It is an SVG with the robot name in the headline
    assert first.lstrip().startswith("<?xml")
    assert "good_arm" in first
    # Both files are identical, so git only sees real changes
    assert first == (tmp_path / "b.svg").read_text()


def test_no_svg_without_reach_data(tmp_path):
    # A file that cannot be loaded has no reach data
    report = lint_file(str(tmp_path / "missing.urdf"))
    assert write_reach_svg(report, tmp_path / "x.svg") is False


def test_report_dir_contains_all_files(tmp_path):
    # --report-dir writes Markdown, JSON and one picture per robot
    out = tmp_path / "out"
    main([GOOD_ARM, "--report-dir", str(out)])
    names = sorted(p.name for p in out.iterdir())
    assert "report.md" in names and "report.json" in names
    assert picture_name(GOOD_ARM) in names
    # The Markdown report links the picture
    assert picture_name(GOOD_ARM) in (out / "report.md").read_text()


def test_picture_name_is_safe():
    # Slashes and dots become underscores
    assert picture_name("robots/arm.urdf.xacro") == "robots_arm_urdf_xacro.svg"


def test_target_status_is_the_worst_status_of_that_simulator():
    # Imported here: this test needs MuJoCo for a real target result
    import pytest

    pytest.importorskip("mujoco")
    from helpers import GOOD_ARM
    from urdf_linter.reports.markdown import report_to_dict, target_status
    from urdf_linter.runner import lint_file

    report = lint_file(GOOD_ARM, targets=["mujoco"])
    # The good arm has no problem in MuJoCo
    assert target_status(report, "mujoco") == "PASS"
    # Gazebo was not asked for
    assert target_status(report, "gazebo") is None
    assert report_to_dict(report)["targets"] == {"mujoco": "PASS", "gazebo": None}
