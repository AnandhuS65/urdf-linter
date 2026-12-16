"""Tests for the README updater and the --image-url option."""

# pytest gives us "raises" to test for expected errors
import pytest

# Shared test helpers
from helpers import BROKEN_ARM, GOOD_ARM
# The functions under test
from urdf_linter.reports import readme as ur
from urdf_linter.cli import main, picture_name

# A small README with the two markers and text around them
README = f"# Title\n\nintro\n\n{ur.START_MARKER}\nold table\n{ur.END_MARKER}\n\nfooter\n"


def test_replace_section_keeps_the_rest():
    # Only the text between the markers changes
    text = ur.replace_section(README, "NEW")
    assert "old table" not in text
    assert f"{ur.START_MARKER}\n\nNEW\n\n{ur.END_MARKER}" in text
    assert text.startswith("# Title\n\nintro") and text.endswith("footer\n")


def test_replace_section_is_stable():
    # Running the update twice gives the same text (no growing empty lines)
    once = ur.replace_section(README, "NEW")
    assert ur.replace_section(once, "NEW") == once


def test_missing_markers_raise():
    # A README without markers must not be changed silently
    with pytest.raises(ValueError):
        ur.replace_section("# no markers here", "NEW")


def test_count_passed_tests(tmp_path):
    # 10 tests, 1 failure, 1 error, 2 skipped  ->  6 passed
    junit = tmp_path / "junit.xml"
    junit.write_text(
        '<testsuites><testsuite tests="10" failures="1" errors="1" skipped="2"/></testsuites>'
    )
    assert ur.count_passed_tests(junit) == (6, 10)


def test_full_update_from_real_report(tmp_path):
    # Create a real report with the linter
    reports = tmp_path / "docs" / "reports"
    main([GOOD_ARM, BROKEN_ARM, "--report-dir", str(reports)])
    # Create a README and a test result file
    readme = tmp_path / "README.md"
    readme.write_text(README)
    junit = tmp_path / "junit.xml"
    junit.write_text('<testsuites><testsuite tests="5" failures="0" errors="0" skipped="0"/></testsuites>')
    # Run the updater
    assert ur.main([str(readme), str(reports / "report.json"), "--junit", str(junit)]) == 0
    text = readme.read_text()
    # Test line, one row per robot and the picture with a relative path
    assert "**Unit tests:** ✅ 5 of 5 passing" in text
    # No simulator was asked for in this report: both columns show a dash
    assert "✅ PASS | - | - | 0 | 0 | 9.50 | 1.10 | 100 % |" in text
    assert "❌ FAIL" in text
    assert f"(docs/reports/{picture_name(GOOD_ARM)})" in text
    # The linked picture really exists
    assert (reports / picture_name(GOOD_ARM)).is_file()


def test_image_url_pattern_is_used_for_picture_links(tmp_path):
    # With --image-url the report links pictures on a web address
    main([GOOD_ARM, "--report-dir", str(tmp_path), "--image-url", "https://example.org/p/{name}?raw=1"])
    assert f"(https://example.org/p/{picture_name(GOOD_ARM)}?raw=1)" in (tmp_path / "report.md").read_text()


def test_simulator_columns_show_the_status_per_simulator():
    # One entry as report.json holds it, with MuJoCo warned and Gazebo failed
    entry = {
        "path": "arm.urdf", "robot": "arm", "status": "FAIL", "errors": 1, "warnings": 2,
        "total_mass": 1.0, "reach": None, "ik_success_rate": None,
        "targets": {"mujoco": "WARN", "gazebo": "FAIL"},
    }
    section = ur.build_section([entry], "docs/reports")
    assert "| Robot file | Result | MuJoCo | Gazebo |" in section
    assert "| ❌ FAIL | ⚠️ WARN | ❌ FAIL | 1 | 2 |" in section
