# URDF / Xacro Sanity Linter

[![CI](https://github.com/AnandhuS65/urdf-linter/actions/workflows/ci.yml/badge.svg)](https://github.com/AnandhuS65/urdf-linter/actions/workflows/ci.yml)

A static analyzer for robot description files. It reads any `.urdf` or `.xacro`
file and reports physics and kinematics mistakes **before** you lose an
afternoon to a robot that explodes in Gazebo, will not plan in MoveIt 2 or
falls through the floor in Isaac Sim.

It runs in three places with the same code:

- on your machine, as the command `urdf-lint`
- before every commit, as a [pre-commit](https://pre-commit.com) hook
- on every pull request, as a GitHub Actions workflow that posts a pass/fail
  table and a reach-envelope picture as a comment

## What it checks

| Group | Check | What it catches |
|---|---|---|
| Structure | Unique names | two links or joints with the same name |
| Structure | One tree | joints pointing at links that do not exist, loops, several roots |
| Inertia | Mass is positive | zero or negative mass, moving links without `<inertial>` |
| Inertia | Physically valid | inertia matrix not positive definite, triangle inequality violated |
| Inertia | Fits the shape | inertia far too big or small for the link (wrong units, placeholders) |
| Inertia | Mass ratios | neighbouring links whose masses differ by more than 100:1 |
| Joints | Axes | zero axis, axis not unit length, axis tilted a few degrees by accident |
| Joints | Limits | missing or inverted limits, zero effort or velocity, bad mimic target |
| Geometry | Collision present | links you can see but that cannot collide |
| Geometry | Primitive sizes | boxes, cylinders or spheres with a size of zero or less |
| Geometry | Mesh files | missing or unreadable files, millimetre meshes, collision meshes with holes |
| Kinematics | Self-collision | links overlapping at the home pose (robot starts in collision) |
| Kinematics | Reach envelope | forward kinematics over 2000 random poses, max reach and bounds |
| Kinematics | IK round trip | a numerical IK solver must get back to poses known to be reachable |

Errors make the linter fail (exit code 1). Warnings are reported but pass,
unless you use `--strict`.

## Live results

This section is rewritten by the CI workflow after every push to the default
branch. `examples/broken_arm.urdf` is broken on purpose, to show what a
failure looks like.

<!-- METRICS:START -->

**Unit tests:** ✅ 88 of 88 passing

| Robot file | Result | Errors | Warnings | Mass (kg) | Max reach (m) | IK success |
|---|---|---|---|---|---|---|
| `examples/broken_arm.urdf` | ❌ FAIL | 3 | 6 | 8.20 | 1.39 | 100 % |
| `examples/good_arm.urdf` | ✅ PASS | 0 | 0 | 9.50 | 1.10 | 100 % |
| `examples/two_link.urdf.xacro` | ✅ PASS | 0 | 0 | 5.00 | 0.60 | 100 % |

**`examples/broken_arm.urdf`**

![Reach envelope of broken_arm](docs/reports/examples_broken_arm_urdf.svg)

**`examples/good_arm.urdf`**

![Reach envelope of good_arm](docs/reports/examples_good_arm_urdf.svg)

**`examples/two_link.urdf.xacro`**

![Reach envelope of two_link](docs/reports/examples_two_link_urdf_xacro.svg)

<!-- METRICS:END -->

## Requirements

- Python 3.10 or newer (developed on Ubuntu 24.04 / WSL2 with ROS 2 Jazzy)
- Python libraries: `numpy<2`, `yourdfpy`, `trimesh`, `scipy`, `manifold3d`,
  `matplotlib`, `xacro` (all installed automatically by `pip`)
- Optional: a sourced ROS 2 workspace, needed only when your files use
  `$(find some_package)` or `package://some_package/...`
- Optional: Docker, if you want to run everything in a container

## Install

With the project virtual environment:

```bash
git clone https://github.com/AnandhuS65/urdf-linter.git
cd urdf-linter
~/ros_venv/bin/pip install -e ".[dev]"
```

Or with Docker (nothing else to install):

```bash
docker build -t urdf-linter .
```

## How to run

```bash
# check single files or whole folders (folders are searched for .urdf / .xacro)
~/ros_venv/bin/urdf-lint examples/good_arm.urdf
~/ros_venv/bin/urdf-lint my_robot_description/

# without installing: run the package directly
~/ros_venv/bin/python -m urdf_linter examples/

# treat warnings as errors
~/ros_venv/bin/urdf-lint --strict examples/good_arm.urdf

# Markdown or JSON output
~/ros_venv/bin/urdf-lint --format markdown examples/
~/ros_venv/bin/urdf-lint --format json examples/

# write report.md, report.json and one SVG picture per robot into a folder
~/ros_venv/bin/urdf-lint examples/ --report-dir urdf_lint_reports
```

Xacro files are expanded automatically. To convert one by hand:

```bash
ros2 run xacro xacro file.xacro > file.urdf
```

With Docker:

```bash
scripts/in-docker.sh urdf-lint examples/
scripts/in-docker.sh python -m pytest
```

### Run the tests

```bash
~/ros_venv/bin/python -m pytest
```

### As a pre-commit hook

In the repository that holds your robot files, create `.pre-commit-config.yaml`:

```yaml
repos:
  - repo: https://github.com/AnandhuS65/urdf-linter
    rev: master   # better: a tag or a commit id
    hooks:
      - id: urdf-lint
```

Then run `pip install pre-commit && pre-commit install`. From now on every
`git commit` that touches a `.urdf` or `.xacro` file runs the linter first.

### In GitHub Actions

Copy `Dockerfile`, `scripts/in-docker.sh` and `.github/workflows/ci.yml` into
your repository and change the three `*_ROBOTS` / `REPORT_DIR` values at the
top of `ci.yml` to point at your robot files. The workflow needs no secrets
and no paid services.

On pull requests it comments the pass/fail table with the reach pictures. The
pictures are stored on a branch called `urdf-lint-reports`, because GitHub can
only show pictures that have a web address.

## Troubleshooting

| Problem | Fix |
|---|---|
| `xacro is not installed` | `~/ros_venv/bin/pip install xacro`, or `source /opt/ros/jazzy/setup.bash` |
| `xacro failed: ... package not found` | The file uses `$(find pkg)`. Source the ROS 2 workspace that contains the package first. |
| `ROS package not found, mesh was not checked` (warning) | Same cause for `package://` mesh paths. Source the workspace, or keep the robot file inside its package folder (the linter walks up to the nearest `package.xml`). |
| `cannot read mesh file ... .dae` | `~/ros_venv/bin/pip install pycollada` |
| `ModuleNotFoundError: manifold3d` | `~/ros_venv/bin/pip install manifold3d` (used for the self-collision test) |
| numpy errors after an upgrade | The project needs `numpy<2`: `~/ros_venv/bin/pip install "numpy<2"` |
| Kinematic checks show `SKIP` | The robot tree is broken. Fix the errors of the "one tree" check first. |
| A self-collision is reported that you accept | The two links are separated by at least two moving joints and overlap at the home pose. Change the collision shapes or the home pose. Links joined by a `fixed` joint are never reported. |
| No pictures in the pull request comment | Pictures only work in public repositories and for pull requests from the same repository (forks get a read-only token). The table is still on the run's summary page. |
| `docker build` fails with `429 Too Many Requests` | Docker Hub is rate-limiting you. Use the mirror: `docker build --build-arg BASE_IMAGE=public.ecr.aws/docker/library/ros:jazzy-ros-core -t urdf-linter .` (CI does this automatically). |
| Files written by Docker belong to root | Use `scripts/in-docker.sh`, it runs the container as your own user. |

## Known limits

- Self-collision is tested at the home pose only (all joints at 0, or at the
  nearest limit), not over the whole workspace.
- The reach envelope comes from random sampling, so it is an estimate.
- Inverse kinematics is position-only (the orientation of the tool is ignored).
- `planar` and `floating` joints are treated as fixed.
- The thresholds (mass ratio 100:1, axis tilt 5°, and so on) are rules of
  thumb. They are constants at the top of each `check_*.py` file.

## Project layout

```
urdf_linter/
  loader.py            find files, expand xacro, parse URDF, find mesh files
  model.py             small wrapper with tree helper functions
  results.py           Finding / CheckResult / FileReport data classes
  check_structure.py   names and tree checks
  check_inertia.py     mass and inertia checks
  check_joints.py      axis and limit checks
  check_geometry.py    collision shape and mesh checks
  geometry.py          URDF shapes -> trimesh meshes
  kinematics.py        forward kinematics, Jacobian, inverse kinematics
  check_kinematics.py  self-collision, reach envelope, IK round trip
  runner.py            runs all checks on one file
  report_text.py       terminal output
  report_markdown.py   Markdown tables and JSON
  report_svg.py        reach envelope picture
  update_readme.py     rewrites the "Live results" section above
  cli.py               the urdf-lint command
examples/              one good robot, one broken robot, one xacro robot
tests/                 pytest tests
```

See [ARCHITECTURE_AND_INTERVIEW_GUIDE.md](ARCHITECTURE_AND_INTERVIEW_GUIDE.md)
for how the pieces fit together and why they were built this way.
