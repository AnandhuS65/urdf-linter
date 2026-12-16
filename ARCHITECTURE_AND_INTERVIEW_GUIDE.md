# Architecture and Interview Guide

This document explains what the URDF / Xacro Sanity Linter does, how it is
built, which design decisions were made and why, and how to answer the
questions an interviewer is likely to ask about it.

Read it together with the code. Every file in `urdf_linter/` has a comment on
almost every line, so you can follow each idea from this guide into the source.

**A note on honesty.** This project was built with an AI coding assistant (the
commit history says so). That is normal today, but an interviewer will ask
you to explain the code, not the assistant. Work through the study plan at the
end until you can explain every section in your own words and change the code
yourself.

---

## 1. The problem in one minute

A robot is described to software by a URDF file (or a Xacro file, which is a
URDF with variables and macros). The file lists:

- **links**: the rigid parts, each with a mass, an inertia matrix, a shape you
  see (`<visual>`) and a shape used for contact (`<collision>`)
- **joints**: how two links are connected and how they may move

Simulators and planners trust this file completely. A wrong number does not
give an error message. It gives a robot that shakes, flies away, cannot be
planned for, or starts in collision with itself. Finding the wrong number by
watching the simulation takes hours.

The linter reads the file without running any simulation ("static analysis")
and reports the mistakes directly, with the name of the link or joint.

---

## 2. The pipeline in plain English

```
 .urdf / .xacro file
        |
        v
 1. LOAD        loader.py       expand xacro, read XML, parse with yourdfpy
        |
        v
 2. STRUCTURE   check_structure.py   is it one tree with unique names?
        |
        +--> 3. INERTIA    check_inertia.py    mass, inertia matrix
        +--> 4. JOINTS     check_joints.py     axes, limits
        +--> 5. GEOMETRY   check_geometry.py   collision shapes, mesh files
        +--> 6. KINEMATICS check_kinematics.py self-collision, reach, IK
        |        (only when step 2 passed)
        v
 7. REPORT      report_*.py     terminal text, Markdown table, JSON, SVG
        |
        v
 exit code 0 (pass) or 1 (fail)  ->  git hook / GitHub Actions react to it
```

### Step 1: Load (`loader.py`)

- A `.xacro` file is expanded into plain URDF text with the `xacro` library.
- The text is first read as plain XML. This catches three cases cleanly:
  invalid XML, a file whose root is not `<robot>`, and a Xacro file that only
  defines macros (no links). The last case is skipped, not failed.
- Then `yourdfpy` parses the text into Python objects. Mesh loading is
  switched off at this point, because a broken file would crash there.
- `resolve_mesh_path` turns `package://my_robot/meshes/a.stl` into a real
  path. It asks ROS first. Without ROS it walks up the folders until it finds
  a `package.xml` with the right name.

### Step 2: Structure (`check_structure.py`)

A URDF must be a tree: exactly one root link, every other link is the child
of exactly one joint, no loops. The check counts names, checks that every
joint connects two existing links, and walks through the tree from the root
to find links that cannot be reached.

If this step fails, the kinematics step is skipped (shown as `SKIP`), because
forward kinematics on something that is not a tree has no meaning.

### Step 3: Inertia (`check_inertia.py`)

Four checks:

1. **Mass > 0.** Also warns about a link without `<inertial>` on a moving joint.
2. **Physically valid inertia.** The three eigenvalues of the 3x3 inertia
   matrix (the "principal moments") must all be positive ("positive definite")
   and must obey the triangle inequality `I1 + I2 >= I3`.
3. **Inertia fits the shape.** The radius of gyration `k = sqrt(I / m)` is the
   distance at which all the mass would have to sit to give this inertia. It
   cannot be larger than the link itself. If `k` is more than 1.5 times the
   size of the link, the units are probably wrong. If it is under 10 %, the
   values are probably placeholders.
4. **Mass ratio.** Two links connected by a joint with masses more than 100:1
   apart make physics solvers unstable.

### Step 4: Joints (`check_joints.py`)

- The axis must not be zero, should have length 1, and should not be tilted
  by a tiny angle (0.01° to 5°) away from x, y or z. Such a tilt is nearly
  always CAD export noise, and it makes the robot drift sideways.
- Revolute and prismatic joints need a `<limit>` with `lower <= upper`, and
  effort and velocity above zero (MoveIt 2 cannot plan with velocity 0).

### Step 5: Geometry (`check_geometry.py` and `geometry.py`)

- A link with a visual but no collision shape lets objects pass through it.
- Mesh files must exist and load. A mesh longer than 20 m was probably
  exported in millimetres.
- Collision meshes should be **watertight** (a closed surface with no holes).
  Holes give wrong contacts and wrong automatically computed inertia.

`geometry.py` turns every URDF shape (box, cylinder, sphere, mesh file) into
a `trimesh` mesh. The inertia check and the collision check both use it.

### Step 6: Kinematics (`kinematics.py` and `check_kinematics.py`)

**Forward kinematics (FK)** answers: given the joint angles, where is every
link? Each joint contributes two 4x4 matrices: the fixed `<origin>` and the
motion (a rotation for revolute joints, a shift for prismatic ones). Going
down the tree:

```
child pose = parent pose  x  origin  x  motion
```

**Self-collision.** All links are placed at the home pose (all joints at 0).
Every pair of links is tested for overlap, except pairs that cannot be a real
problem:

- links joined by fixed joints form one **rigid group** (they are welded)
- two groups joined by one moving joint are **neighbours**, they always touch

For the remaining pairs a fast bounding-box test runs first. If the boxes
overlap, the exact shared volume is computed with a mesh boolean operation.
Anything above 0.1 cm³ is an error.

**Reach envelope.** 2000 random joint configurations inside the limits (with a
fixed random seed) go through FK. The positions of the tool tip are the
reachable workspace. The report gives the maximum reach and the bounds, and
the SVG shows a side view and a top view.

**Inverse kinematics (IK) round trip.** IK is the opposite of FK: given a
position, find the joint angles. The linter creates 20 target positions with
FK (so a solution exists for certain) and asks a numerical solver to find
them again. The solver is **damped least squares**:

```
step = J^T (J J^T + damping^2 I)^-1 * error
```

`J` is the Jacobian, the matrix that says how the tip moves when each joint
moves a little. If the solver cannot get back to poses that are known to be
reachable, the chain is suspicious.

### Step 7: Report

- `report_text.py`: output for the terminal
- `report_markdown.py`: the pass/fail table and JSON
- `report_svg.py`: the reach picture, drawn with matplotlib
- The exit code is 0 when no file has errors, otherwise 1. Git hooks and CI
  only look at this number.

---

## 3. The automation

### Dockerfile

Starts from the official `ros:jazzy-ros-core` image, installs `xacro` and the
Python libraries into a virtual environment, and copies the project in.
CI runs every command inside this image, so "it works on my machine" and "it
works in CI" are the same statement.

### `.github/workflows/ci.yml`

One job on a free GitHub runner:

1. Build the image.
2. Run pytest inside it.
3. **Self-test:** lint `examples/broken_arm.urdf` and fail the build if the
   linter accepts it. This protects against a change that silently disables a
   check.
4. **Gate:** lint the good examples. A failure here fails the build.
5. Write `report.md`, `report.json` and the SVG pictures.
6. **On pull requests:** push the pictures to the `urdf-lint-reports` branch
   and post `report.md` as a comment (updating the earlier comment if there
   is one).
7. **On the default branch:** run `update_readme.py`, which replaces the text
   between `<!-- METRICS:START -->` and `<!-- METRICS:END -->` in the README,
   then commit the README and pictures with `[skip ci]` in the message.

### Pre-commit hook

`.pre-commit-hooks.yaml` lets any other repository use the linter as a
pre-commit hook. The hook receives the changed `.urdf` / `.xacro` files and
blocks the commit when the exit code is 1.

---

## 4. Three engineering trade-offs

### Trade-off 1: own forward kinematics instead of a library

**Decision.** `kinematics.py` implements FK, the Jacobian and IK in one file of
about 270 lines of numpy (half of them comments), instead of using `yourdfpy`'s scene graph, Pinocchio or KDL.

**Gained.** A linter must keep working on files that are *broken*, which is
exactly where libraries tend to crash or silently "fix" values. The code has
no compiled dependency, and it is short enough to read in one sitting.

**Paid.** Only revolute, continuous, prismatic and fixed joints are supported.
Mimic joints are followed in FK but ignored in the Jacobian. A mature library
would be faster and would support more joint types.

### Trade-off 2: exact mesh intersection at one pose instead of a collision library over many poses

**Decision.** Self-collision is checked only at the home pose, by computing
the exact shared volume of two meshes with `manifold3d`.

**Gained.** The result is a number (cm³ of overlap) that is easy to act on,
and tiny overlaps can be ignored with a threshold. There is no dependency on
FCL, which is awkward to install with pip. The home pose is also the pose
that matters most: a robot that spawns in collision breaks the simulation
immediately.

**Paid.** Collisions that only happen at other poses are not found. Boolean
operations are slower than a distance query, so sampling thousands of poses
this way would be too slow. A collision mesh with holes is replaced by its
convex hull, which is bigger than the real shape and can report an overlap
that is not there.

### Trade-off 3: random sampling for the reach envelope instead of an exact method

**Decision.** The workspace is estimated from 2000 random joint
configurations with a fixed seed.

**Gained.** It works for any robot without special cases, runs in well under
a second, and the fixed seed makes the result identical on every run. That
is what allows the SVG to be committed without creating a change each time.

**Paid.** It is an estimate. The outer edge of the workspace is sampled
thinly, so the reported maximum reach is slightly below the true one. Uniform
sampling in joint space is not uniform in Cartesian space, so the dots are
denser in some regions than others.

*(A fourth one, if asked: errors versus warnings. Things that are impossible
in physics are errors. Things that are merely suspicious are warnings, because
a linter that fails on correct files gets switched off.)*

---

## 5. Five likely interview questions

### Q1. Why must an inertia matrix be positive definite, and what is the triangle inequality?

The inertia matrix describes how hard it is to spin a body around each axis.
Its eigenvalues are the moments of inertia around the three principal axes.
Each one is a sum of `mass x distance²`, so it cannot be negative or zero for
a real body. That is "positive definite".

The triangle inequality is a second condition: `I1 + I2 >= I3`. It comes from
the definition. `Ixx = sum m (y² + z²)`, `Iyy = sum m (x² + z²)`,
`Izz = sum m (x² + y²)`, so `Ixx + Iyy = Izz + 2 sum m z²`, which is at least
`Izz`. A matrix can be positive definite and still break this rule, so both
are checked. A physics engine given an invalid matrix either rejects the
model or produces energy from nothing, and the robot explodes.

*Code: `check_positive_definite` in `check_inertia.py`.*

### Q2. How does your forward kinematics work, and how do you know it is correct?

Each link pose is a 4x4 homogeneous transform. Starting with the identity at
the root, I go down the tree and multiply
`parent pose x joint origin x joint motion`. The motion is a rotation about
the joint axis (Rodrigues' formula) for revolute joints and a translation
along the axis for prismatic joints.

Correctness is tested three ways: hand-calculated poses (the arm straight up
is 1.1 m tall; bending the shoulder by 90° puts the tool at x = 0.7, z = 0.4),
the analytic Jacobian is compared with finite differences of FK, and IK
solutions are fed back through FK to confirm the tip lands on the target.

*Code: `Kinematics.forward` in `kinematics.py`, tests in `tests/test_kinematics.py`.*

### Q3. What is a Jacobian, and why damped least squares for IK?

The Jacobian is the matrix of partial derivatives of the tip position with
respect to each joint. Column `i` says how the tip moves when joint `i` moves
a little: `axis x (tip - joint position)` for a revolute joint, and `axis`
for a prismatic joint.

Plain IK would invert the Jacobian: `dq = J^-1 * error`. Near a singularity
(for example a fully stretched arm) the Jacobian loses rank and the inverse
produces huge joint steps. Damped least squares adds a small term,
`dq = J^T (J J^T + λ² I)^-1 * error`, which keeps the steps bounded at the
cost of slightly slower convergence. The home pose of most arms *is* a
singularity, so this matters here. I also restart from a few random poses if
the first attempt fails.

*Code: `position_jacobian` and `solve_ik` in `kinematics.py`.*

### Q4. How do you keep the self-collision check from flooding people with false alarms?

Three filters. Links joined by fixed joints are merged into one rigid group,
since they cannot move against each other. Groups connected by a single
moving joint are skipped, because neighbours always touch at the joint. And
overlaps below 0.1 cm³ are ignored as numerical noise. Only what is left is
reported, with the overlap volume so the user can judge it.

The known weak spot is the convex-hull fallback for collision meshes with
holes, which can overestimate. The mesh check warns about non-watertight
collision meshes separately, so the user is told about the root cause.

*Code: `rigid_groups` and `check_self_collision` in `check_kinematics.py`.*

### Q5. Walk me through the CI pipeline. How does the README update itself without looping forever?

The workflow builds the Docker image and runs everything inside it: tests,
a self-test that the broken example is still rejected, and a gate on the good
examples. On pull requests it comments the report. On the default branch it
regenerates the report, rewrites the section of the README between two marker
comments and commits the result.

Two things prevent a loop. The commit message contains `[skip ci]`, and
commits pushed with the built-in `GITHUB_TOKEN` do not start new workflow
runs anyway. Two things prevent pointless commits: the random seed is fixed
and the SVG is written without a timestamp, so the same input gives a
byte-identical file, and the step exits early when `git diff` shows no change.

Pictures in pull request comments need a URL, so they are pushed to a
separate `urdf-lint-reports` branch. Pull requests from forks get a read-only
token, so for those the comment is skipped and the report is still available
on the run summary page and as an artifact.

*Code: `.github/workflows/ci.yml`, `urdf_linter/update_readme.py`.*

### Bonus: what would you improve next?

- Check self-collision over sampled poses with a real collision library (FCL)
  and produce a suggested MoveIt allowed-collision matrix.
- Make thresholds configurable from a file in the repository.
- Compare the stated inertia with the inertia computed from the collision
  mesh and a uniform density, instead of only the radius of gyration.
- Support `planar` and `floating` joints, and include orientation in IK.
- Emit inline annotations on the changed lines of the pull request.

---

## 6. Glossary

| Term | Meaning |
|---|---|
| URDF | Unified Robot Description Format, an XML file describing a robot |
| Xacro | XML macros: URDF with variables, maths and reusable blocks |
| Link | A rigid part of the robot |
| Joint | A connection between two links (fixed, revolute, continuous, prismatic) |
| Inertia matrix | 3x3 matrix describing resistance to rotation |
| Positive definite | All eigenvalues are greater than zero |
| Radius of gyration | `sqrt(I / m)`, the "average distance" of the mass from the axis |
| Watertight mesh | A closed surface with no holes |
| Convex hull | The smallest convex shape that contains a mesh |
| Forward kinematics | Joint values → link positions |
| Inverse kinematics | Wanted position → joint values |
| Jacobian | Matrix relating joint speeds to tip velocity |
| Singularity | A pose where the Jacobian loses rank and the arm loses a direction of motion |
| Static analysis | Checking a file without running it |
| Linter | A tool that does static analysis and reports mistakes |
| Exit code | Number a program returns: 0 means success, anything else means failure |
| CI | Continuous integration: automatic tests on every push |

---

## 7. Study plan

Work through these in order. Each one should take 30 to 60 minutes.

1. **Run it.** Run `urdf-lint examples/` and read every line of the output.
   Open `examples/broken_arm.urdf`, find each comment marked `BUG`, and match
   it to the message the linter prints.
2. **Break something yourself.** Copy `good_arm.urdf`, change one number
   (a mass, an axis, a limit) and predict what the linter will say before you
   run it.
3. **Read `results.py`, `model.py` and `runner.py`.** They are short and show
   how a check plugs into the program.
4. **Read `check_inertia.py`.** Compute the inertia of the base box of
   `good_arm.urdf` by hand with `m/12 (a² + b²)` and compare it with the file.
5. **Read `kinematics.py`.** On paper, compute where `tool0` is when `joint2`
   is 90°. Compare with `test_shoulder_bent_by_90_degrees`.
6. **Read `check_kinematics.py`.** Draw the rigid groups of `broken_arm.urdf`
   and explain why `base_link` and `camera` are tested but `link3` and
   `camera` are not.
7. **Read `ci.yml` top to bottom**, then open the Actions tab on GitHub and
   match each step in a real run to the file.
8. **Add a check.** For example: warn when a joint has no `<dynamics>` tag.
   Write the function, add it to the `run_joint_checks` list, write a test.
   Being able to say "I added this check myself" is worth more than
   everything else in this guide.
9. **Practise the five answers out loud**, without reading them.
