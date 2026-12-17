"""Tests of the fault-injection benchmark in scripts/benchmark.py.

The benchmark plants known bugs into the real UR5e file.  The tests that
need that file are skipped until scripts/fetch_robots.py has been run.
"""

# copy makes an independent copy of an XML tree
import copy
# importlib loads a Python file that is not part of a package
import importlib.util
# os is used to build file paths
import os
# ElementTree reads the URDF
import xml.etree.ElementTree as ET

# pytest gives us markers and skipping
import pytest

# Shared test helpers
from helpers import REAL_ROBOTS, real_robots_available

# scripts/ is not a Python package, so the file is loaded by its path
SCRIPT = os.path.join(os.path.dirname(__file__), "..", "scripts", "benchmark.py")
spec = importlib.util.spec_from_file_location("benchmark", SCRIPT)
benchmark = importlib.util.module_from_spec(spec)
spec.loader.exec_module(benchmark)

# Marker for the tests that need the downloaded robots
needs_robots = pytest.mark.skipif(not real_robots_available(), reason="run scripts/fetch_robots.py first")


def fake_row(group, lint, check_urdf):
    """Build one result row by hand, without running anything."""
    return {"name": "x", "group": group, "lint": lint, "check_urdf": check_urdf, "findings": []}


def test_every_bug_has_its_own_name_and_a_known_group():
    # Two bugs with the same name could not be told apart in the output
    names = [name for name, group, plant in benchmark.BUGS]
    assert len(names) == len(set(names))
    # A misspelled group would silently drop the bug from the summary
    assert all(group in benchmark.GROUPS for name, group, plant in benchmark.BUGS)


def test_summary_counts_warnings_and_errors_as_caught():
    rows = [
        fake_row("format", "ERROR", "caught"),
        fake_row("format", "WARN", "missed"),
        fake_row("semantic", "missed", "hangs"),
    ]
    summary = benchmark.summarise(rows)
    # (caught by urdf-lint, caught by check_urdf, number of bugs)
    assert summary["format"] == (2, 1, 2)
    # A check_urdf that hangs did not catch the bug
    assert summary["semantic"] == (0, 0, 1)
    assert summary["total"] == (2, 1, 3)


def test_summary_without_check_urdf_has_no_number_for_it():
    # None means: check_urdf is not installed, there is nothing to compare
    summary = benchmark.summarise([fake_row("format", "ERROR", None)])
    assert summary["total"] == (1, None, 1)


def test_markdown_table_has_one_line_per_group_and_a_total():
    table = benchmark.format_markdown([fake_row("files", "ERROR", "missed")])
    assert "| Files | 1 | 1 | 0 |" in table
    assert "| **Total** | 1 | 1 | 0 |" in table


@needs_robots
@pytest.mark.robots
def test_every_bug_really_changes_the_robot():
    # A bug function that changes nothing would be counted as "missed" and
    # make the linter look worse than it is
    clean = ET.parse(REAL_ROBOTS["ur5e"]).getroot()
    for name, group, plant in benchmark.BUGS:
        robot = copy.deepcopy(clean)
        plant(robot)
        assert ET.tostring(robot) != ET.tostring(clean), name


@needs_robots
@pytest.mark.robots
def test_benchmark_result_stays_what_the_readme_says(tmp_path):
    # The copies must stay next to the UR5e so its meshes are found, but the
    # folder gets its own name so a running benchmark is not disturbed
    work_dir = os.path.join(os.path.dirname(REAL_ROBOTS["ur5e"]), f"_benchmark_test_{os.getpid()}")
    rows = benchmark.run_benchmark(work_dir=work_dir, use_check_urdf=False)
    summary = benchmark.summarise(rows)
    # Every bug of the first three groups must be caught
    assert summary["format"] == (14, None, 14)
    assert summary["physics"] == (6, None, 6)
    assert summary["files"] == (4, None, 4)
    # The known gaps: these four are documented in the README.  When a new
    # check closes one of them, update this list and the README together.
    missed = sorted(row["name"] for row in rows if row["lint"] == "missed")
    assert missed == [
        "axis direction flipped",
        "joint limits in degrees",
        "link 20 % too short",
        "link offset in millimetres",
    ]
    # The benchmark cleans up after itself
    assert not os.path.exists(work_dir)
