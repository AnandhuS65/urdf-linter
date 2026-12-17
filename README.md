# urdf-lint

[![CI](https://github.com/AnandhuS65/urdf-linter/actions/workflows/ci.yml/badge.svg)](https://github.com/AnandhuS65/urdf-linter/actions/workflows/ci.yml)

**What will MuJoCo and Gazebo really do with your robot arm?**

A URDF file is never simulated directly. MuJoCo converts it to MJCF, Gazebo
converts it to SDF, and each converter quietly drops, merges and invents
things in its own way. The same file becomes two different robots, and you
normally find out by watching the simulation misbehave.

urdf-lint reads a `.urdf` or `.xacro` file, predicts what each simulator will
change, **proves it by loading the robot into that simulator**, and gives you
the converted file. It never changes a value of your robot.

It is built and tested for **fixed-base industrial arms with up to 7 joints**
(Universal Robots, Fanuc, KUKA).

![The dashboard with a UR5e](docs/dashboard.png)

## What it found on real robots

Public description files, downloaded at pinned commits by
`scripts/fetch_robots.py` and checked on Ubuntu 24.04 with MuJoCo 4.2 and
Gazebo Harmonic. General checks = inertia, limits, meshes, kinematics.

| Robot | General checks | MuJoCo | Gazebo | The interesting part |
|---|---|---|---|---|
| Universal Robots UR3e | ✅ 0 errors, 0 warnings | ⚠️ WARN | ✅ PASS | MuJoCo cannot open the `package://` meshes; base and shoulder touch at the start |
| Universal Robots UR5e | ✅ 0 errors, 0 warnings | ⚠️ WARN | ✅ PASS | 21.7 kg in the URDF and in Gazebo, 17.7 kg in MuJoCo (the base is welded to the world) |
| Universal Robots UR10e | ✅ 0 errors, 0 warnings | ⚠️ WARN | ✅ PASS | same as UR5e (33.1 kg → 29.1 kg) |
| Fanuc M-710iC/70 | ⚠️ 12 warnings | ⚠️ WARN | ❌ FAIL | no link has a mass: MuJoCo invents 221 kg at the density of water, Gazebo deletes every link and spawns an **empty model**; neither reports an error |
| KUKA iiwa7 | ⚠️ 23 warnings | ⚠️ WARN | ❌ FAIL | fixed to the ground in MuJoCo, a loose body in Gazebo; its control plugin is for the old Gazebo Classic and fails to load |

Reach and inverse kinematics on the same files: UR3e 0.74 m, UR5e 1.12 m,
UR10e 1.53 m, Fanuc 2.65 m, iiwa7 1.26 m (largest distance from the base
origin to the tool frame over 2000 sampled poses; this is measured from the
mounting point, so it is larger than the reach radius on a datasheet). The IK
round trip solved 100 % of the test poses, 95 % on the Fanuc. One robot takes
about 3 seconds with both simulators.

## The same file, three behaviours

| The URDF says | MuJoCo does | Gazebo does |
|---|---|---|
| root link is not called `world` | bolts the robot to the ground | leaves it loose, it can tip over |
| a moving link has no `<inertial>` | invents a mass from the collision shape (1000 kg/m³) | deletes the link and everything below it |
| the base link has mass | drops it (base becomes part of the world) | keeps it |
| joint limits are inverted | removes the limit | swaps the two numbers |
| effort limit is 0 | no force limit at all | no force allowed |
| mesh path `package://...` | "Error opening file" | rewrites to `model://`, needs `GZ_SIM_RESOURCE_PATH` |
| collision mesh is a `.dae` file | refuses to load | loads |
| links on fixed joints (`tool0`, `flange`) | merged away | become frames |
| mimic joint | equality constraint | kept as mimic |

Every row was measured, and every row has a test that asks the simulator.

## Benchmark: 30 planted bugs

How many mistakes does it really find? `scripts/benchmark.py` takes the clean
UR5e file, plants **one known bug** in a copy, and runs the linter on it. A
bug counts as caught when the linter reports a warning or an error that it
does not report on the clean file. The same copies go to `check_urdf`, the
checker that comes with ROS.

| Bug group | Bugs | urdf-lint | check_urdf |
|---|---|---|---|
| Format (negative mass, inverted limits, duplicate names, loops) | 14 | 14 | 4 |
| Physics (impossible inertia, wrong units, links overlapping) | 6 | 6 | 0 |
| Files (missing mesh, millimetre mesh, no collision shape) | 4 | 4 | 0 |
| Semantic (the file is valid, the numbers are not this robot) | 6 | 2 | 0 |
| **Total** | 30 | 26 | 4 |

The four it misses, all in the last group:

- a link offset of `-425` instead of `-0.425` (millimetres typed as metres)
- joint limits of ±180 (degrees typed as radians)
- a link that is 20 % too short
- a joint axis that turns the other way round

The last two cannot be found without the data sheet of the real robot. The
first two could be, and are on the list of things to add.

Read the numbers for what they are: the bugs were written by the author of
the tool, on one robot, one place each. It shows that the checks do what
they claim, it is not an independent study. On the kinematic loop
`check_urdf` does not finish at all; it is stopped after 10 seconds.

```bash
~/ros_venv/bin/python scripts/fetch_robots.py   # once, downloads the UR5e
~/ros_venv/bin/python scripts/benchmark.py      # every bug with the message that caught it
```

A test (`tests/test_benchmark.py`) runs the benchmark in CI and fails when
the result is no longer the one written here.

## Quick start

```bash
git clone https://github.com/AnandhuS65/urdf-linter.git
cd urdf-linter
~/ros_venv/bin/pip install -e ".[dev,sim]"

# opens the dashboard in your browser
~/ros_venv/bin/urdf-lint
```

Drop a robot file, a whole description folder or a zip onto the page (or
click one of the examples), tick MuJoCo and Gazebo, press **Analyze**.

You get:

- summary tiles (result, errors, reach, mass, IK)
- three tabs of checks: General, MuJoCo, Gazebo
- a 3D view with one slider per joint; links with findings are coloured, and
  clicking a link name in a message marks it in the view
- a table "The same file in each simulator" with the measured differences
- downloads: the MuJoCo model (MJCF + meshes), the Gazebo model (SDF), and
  the report as JSON or Markdown

The dashboard runs on your own computer only (`127.0.0.1`). Nothing is
uploaded anywhere.

## What it checks

### General

| Group | Check | What it catches |
|---|---|---|
| Structure | Unique names | two links or joints with the same name |
| Structure | One tree | joints pointing at links that do not exist, loops, several roots |
| Structure | Robot type | more than 7 joints, several arms, moving base: outside the tested scope |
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

### MuJoCo (`--target mujoco`)

| Check | What it tells you |
|---|---|
| Mesh files can be opened | `package://` and out-of-folder paths, `.dae` collision meshes |
| Joint limits and motors | inverted limits, effort 0, ignored velocity limits, mimic joints, no actuators, no damping |
| Masses match the URDF | welded base mass, invented masses, URDF-against-MuJoCo table per body |
| Loads (live) | MuJoCo's own error message, which links were merged away |
| Contacts at the start pose (live) | bodies touching before anything moves, including base against first link |
| Simulation runs (live) | 1000 steps without NaN or MuJoCo warnings |

### Gazebo (`--target gazebo`)

| Check | What it tells you |
|---|---|
| Base is fixed to the world | root link not called `world`: the arm is a loose body |
| Every moving link has mass | links Gazebo will delete, and what goes with them |
| Mesh files can be found | the exact `GZ_SIM_RESOURCE_PATH` you need, relative paths |
| Joint limits and control | effort or velocity 0, Gazebo Classic plugins, no control plugin |
| Conversion keeps every link (live) | `gz sdf -p`: links kept, turned into frames, deleted; total mass |
| Converted SDF is valid (live) | `gz sdf -k` |
| Simulation runs (live) | `gz sim` for 1000 steps without a window |

Errors make the linter fail (exit code 1). Warnings are reported but pass,
unless you use `--strict`. A live check shows `SKIP` when that simulator is
not installed; the other checks still run.

## Live results

This section is rewritten by the CI workflow after every push to the default
branch. The three example robots show the three possible results:
`good_arm.urdf` is clean in both simulators, `two_link.urdf.xacro` has one
real MuJoCo finding (its arm touches the base at the start), and
`broken_arm.urdf` is broken on purpose.

<!-- METRICS:START -->

**Unit tests:** ✅ 170 of 170 passing

| Robot file | Result | MuJoCo | Gazebo | Errors | Warnings | Mass (kg) | Max reach (m) | IK success |
|---|---|---|---|---|---|---|---|---|
| `examples/broken_arm.urdf` | ❌ FAIL | ❌ FAIL | ❌ FAIL | 6 | 10 | 8.20 | 1.39 | 100 % |
| `examples/good_arm.urdf` | ✅ PASS | ✅ PASS | ✅ PASS | 0 | 0 | 9.50 | 1.10 | 100 % |
| `examples/two_link.urdf.xacro` | ⚠️ WARN | ⚠️ WARN | ✅ PASS | 0 | 1 | 5.00 | 0.60 | 100 % |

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
  `matplotlib`, `xacro` (installed automatically by `pip`)
- For the MuJoCo live test and export: `mujoco` (the `sim` extra installs it)
- For the Gazebo live test and export: Gazebo Harmonic, which comes with
  ROS 2 Jazzy (`gz sdf` is enough for conversion, `gz sim` for the short run)
- A modern browser for the dashboard (three.js is bundled, no internet needed)
- Optional: a sourced ROS 2 workspace, needed only when your files use
  `$(find some_package)` or `package://some_package/...` outside the package
- Optional: Docker, if you want to run everything in a container

## Install

With the project virtual environment:

```bash
git clone https://github.com/AnandhuS65/urdf-linter.git
cd urdf-linter
~/ros_venv/bin/pip install -e ".[dev,sim]"
```

Or with Docker (MuJoCo and Gazebo's converter are inside the image):

```bash
docker build -t urdf-linter .
```

## How to run

### Dashboard

```bash
# start the dashboard and open the browser
~/ros_venv/bin/urdf-lint

# other port, or no browser (prints the address instead)
~/ros_venv/bin/urdf-lint --port 9000 --no-browser
```

Load the ROS environment first (`source /opt/ros/jazzy/setup.bash`) so the
`gz` program is found. Stop the dashboard with `Ctrl+C`.

### Command line

```bash
# general checks on single files or whole folders
~/ros_venv/bin/urdf-lint examples/good_arm.urdf
~/ros_venv/bin/urdf-lint my_robot_description/

# add the simulator checks (put the files before --target)
~/ros_venv/bin/urdf-lint my_arm.urdf --target mujoco gazebo

# also write the converted models: <name>_mujoco.zip and <name>_gazebo.zip
~/ros_venv/bin/urdf-lint my_arm.urdf --target mujoco gazebo --export-dir out/

# treat warnings as errors
~/ros_venv/bin/urdf-lint --strict examples/good_arm.urdf

# Markdown or JSON output
~/ros_venv/bin/urdf-lint examples/ --format markdown
~/ros_venv/bin/urdf-lint examples/ --format json

# write report.md, report.json and one SVG picture per robot into a folder
~/ros_venv/bin/urdf-lint examples/ --report-dir urdf_lint_reports
```

Xacro files are expanded automatically. To convert one by hand:

```bash
ros2 run xacro xacro file.xacro > file.urdf
```

### Real robots

```bash
# downloads the UR, Fanuc and KUKA descriptions into third_party/ (git-ignored)
~/ros_venv/bin/python scripts/fetch_robots.py
~/ros_venv/bin/urdf-lint third_party/robots/ur5e.urdf --target mujoco gazebo
```

The robot files belong to their authors and are not part of this repository.

### Docker

```bash
scripts/in-docker.sh urdf-lint examples/ --target mujoco gazebo
scripts/in-docker.sh python -m pytest

# the dashboard from inside Docker: open the printed address in your browser
docker run --rm --network host -v "$PWD:/work" -w /work urdf-linter urdf-lint --no-browser
```

The image contains Gazebo's converter but not the simulator itself (it would
add 1.5 GB), so "Gazebo: simulation runs" shows `SKIP` there.

### Run the tests

```bash
~/ros_venv/bin/python -m pytest
```

Tests that need MuJoCo, Gazebo or the downloaded robots are skipped when
those are missing.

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
`git commit` that touches a `.urdf` or `.xacro` file runs the general checks
first.

### In GitHub Actions

Copy `Dockerfile`, `scripts/in-docker.sh` and `.github/workflows/ci.yml` into
your repository and change the three `*_ROBOTS` / `REPORT_DIR` values at the
top of `ci.yml` to point at your robot files. The workflow needs no secrets
and no paid services.

On pull requests it comments the pass/fail table with the reach pictures. The
pictures are stored on a branch called `urdf-lint-reports`, because GitHub can
only show pictures that have a web address.

## The exports

| Download | Contents | How it is verified |
|---|---|---|
| MuJoCo model | `<robot>.xml` (MJCF written by MuJoCo), `assets/` with the meshes, `CONVERSION_NOTES.txt` | the zip's model is loaded again in MuJoCo before you get it |
| Gazebo model | `model.sdf` (written by `gz sdf`), `CONVERSION_NOTES.txt` | `gz sdf -k` must say "Valid"; empty models are refused |
| Report | JSON or Markdown with every finding | - |

**No auto-fix, on purpose.** The right repair for a missing mass or an
inverted limit depends on the real machine, and a plausible wrong guess is
worse than an error. The tool tells you what each simulator will do and what
to change; you change it.

## Troubleshooting

| Problem | Fix |
|---|---|
| The browser does not open | Open the address printed in the terminal (`http://127.0.0.1:8765/`). On WSL2 this works from the Windows browser too. |
| `Gazebo · ... rules only` next to the checkbox | The `gz` program was not found or its environment is not loaded: `source /opt/ros/jazzy/setup.bash`, then start `urdf-lint` again. |
| `MuJoCo · not installed` | `~/ros_venv/bin/pip install mujoco` |
| `missing or wrong token, reload the page` | The dashboard was restarted. Reload the browser tab. |
| Meshes are missing in the 3D view after dropping a single `.urdf` | The browser only sends what you drop. Drop the whole description folder (the one with `package.xml`) or a zip of it, or type the path instead. |
| `usage: ... invalid choice` with `--target` | Put the robot files before `--target`: `urdf-lint arm.urdf --target mujoco`. |
| The exported SDF shows no meshes in Gazebo | Run the `export GZ_SIM_RESOURCE_PATH=...` line from the "Gazebo: mesh files can be found" check. |
| "Gazebo: simulation runs" is `SKIP` | `gz sim` is not installed (normal inside the Docker image). Conversion and validation still ran. |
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

## Constraints of the current version (1.0.0)

Read this before you rely on a result. Everything here is known and on
purpose, or simply not tested yet.

### What it is built for

- **Fixed-base industrial arms with up to 7 joints.** Other robots (grippers
  with many fingers, dual arms, mobile, legged, humanoid) get a warning and
  are checked anyway; treat their kinematic results with care.
- **MuJoCo and Gazebo only.** Isaac Sim and other simulators are not covered.
- **It reports, it does not repair.** No value of your robot is ever changed.

### What the checks do not cover

- MuJoCo contacts and self-collision are tested at the start pose only (all
  joints at 0, or at the nearest limit), not over the whole workspace.
- Controllers, actuators and damping are not tuned or judged. The tool only
  tells you that a URDF brings none.
- The reach envelope comes from random sampling, so it is an estimate.
- Inverse kinematics is position-only (the orientation of the tool is ignored).
- `planar` and `floating` joints are treated as fixed.
- The thresholds (mass ratio 100:1, axis tilt 5°, and so on) are rules of
  thumb. They are constants at the top of each file in `urdf_linter/checks/`.

### What it was tested on, and what not

- Five real arms from three vendors (UR3e, UR5e, UR10e, Fanuc M-710iC/70,
  KUKA iiwa7). That is evidence, not proof.
- Ubuntu 24.04 (WSL2) with ROS 2 Jazzy, MuJoCo 4.2 and Gazebo Harmonic.
  Other versions can behave differently; the live tests will show it.
  Windows and macOS without WSL are not tested.
- The dashboard was tested in a Chromium browser only. Firefox and Safari
  are not tested.
- Uploads were tested with single files and zip archives. Dragging a large
  folder with the mouse uses the same code but was not tested by hand.
- In Docker and on GitHub the short Gazebo simulation run is skipped,
  because the image only contains Gazebo's converter.
- A benchmark with 30 planted bugs (see "Benchmark" above) finds 26. The
  bugs were chosen by the author, so this is a self-test.
- The code is covered by automated tests, but it has had no independent
  code review.

### Behaviours to know

- `urdf-lint` **without files starts the dashboard**. A script that calls it
  with an empty file list will wait for `Ctrl+C` instead of finishing.
- Robot files must come **before** `--target`:
  `urdf-lint arm.urdf --target mujoco`. The other order gives a usage error.
- A xacro file that uses `$(find other_package)` can fail when dropped into
  the browser, because the other package is not uploaded. Type its path on
  the computer instead, with the ROS workspace sourced.
- A single dropped `.urdf` has no meshes with it. Drop the whole description
  folder or a zip to see the shapes and to run the mesh checks.
- The dashboard is for one user on one computer. It keeps the last 8 results
  in memory and deletes uploads when it stops. One upload may hold at most
  300 MB and 5000 files.
- The 3D view shows one colour per link (no textures).
- The Gazebo export contains the SDF only. Its meshes stay in your own
  package and are found through `GZ_SIM_RESOURCE_PATH`.

## Project layout

```
urdf_linter/
  cli.py               the urdf-lint command
  runner.py            runs all checks on one file
  core/                loading and maths, no opinions
    loader.py            find files, expand xacro, parse URDF, find mesh files
    model.py             small wrapper with tree helper functions
    results.py           Finding / CheckResult / FileReport data classes
    geometry.py          URDF shapes -> trimesh meshes
    kinematics.py        forward kinematics, Jacobian, inverse kinematics
  checks/              the general checks
    structure.py scope.py inertia.py joints.py geometry.py kinematics.py
  targets/             one module per simulator
    common.py            shared helpers (rigid bodies, mesh paths, notes)
    mujoco_target.py     MuJoCo rules, live test, MJCF export
    gazebo_target.py     Gazebo rules, live test, SDF export
    export.py            one entry point for both exports
  reports/             text, Markdown, JSON, SVG, README updater
  webapp/              the dashboard
    server.py            local HTTP server (standard library only)
    uploads.py           safe storage of dropped files and zips
    scene.py             robot -> data for the 3D viewer
    static/              index.html, style.css, app.js, viewer.js, three.js
examples/              one good robot, one broken robot, one xacro robot
scripts/               fetch_robots.py (real robots), benchmark.py (planted bugs),
                       in-docker.sh
tests/                 pytest tests
```

See [ARCHITECTURE_AND_INTERVIEW_GUIDE.md](ARCHITECTURE_AND_INTERVIEW_GUIDE.md)
for how the pieces fit together and why they were built this way.

## Licence

MIT, see [LICENSE](LICENSE).

## Third-party parts

- [three.js](https://threejs.org) 0.170 (MIT licence) is bundled in
  `urdf_linter/webapp/static/vendor/` for the 3D view.
- The real robot descriptions are downloaded on demand and are not included:
  Universal Robots ROS 2 description (BSD-3-Clause), Fanuc M-710iC
  description (BSD-3-Clause), KUKA iiwa7 from differentiable-robot-model (MIT).
