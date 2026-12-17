# Architecture and Interview Guide

This document explains what urdf-lint does, how it is built, which design
decisions were made and why, and how to answer the questions an interviewer
is likely to ask about it.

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

URDF is the common format, but **no simulator simulates a URDF directly**.
MuJoCo converts it to its own model (MJCF). Gazebo converts it to SDF. Each
converter fills gaps, merges parts and drops things in its own way, and
mostly without an error message. The result: one file, two different robots.

These differences were measured on real robot files (section 2, step 8 and 9):

| The URDF says | MuJoCo does | Gazebo does |
|---|---|---|
| root link is `base_link` | bolts the robot to the ground | leaves it loose, it can tip over |
| a moving link has no `<inertial>` | invents a mass from the collision shape at 1000 kg/m³ | deletes the link and everything below it |
| the base link weighs 4 kg | drops that mass (base is part of the world) | keeps it |
| joint limits are inverted | removes the limit | swaps the two numbers |
| effort limit is 0 | no force limit at all | controller may apply no force |
| mesh path is `package://...` | cannot open the file | rewrites it to `model://...` and needs a search path |

People normally find these by watching the simulation misbehave. urdf-lint
finds them before the simulation starts, **and proves each one by really
loading the robot into the simulator**.

The tool is built and tested for one kind of robot: **fixed-base industrial
arms with up to 7 joints** (Universal Robots, Fanuc, KUKA). Other robots are
still checked, with a warning that they are outside the tested scope.

---

## 2. The pipeline in plain English

```
 .urdf / .xacro file  (command line, or dropped into the dashboard)
        |
        v
 1. LOAD        core/loader.py        expand xacro, read XML, parse with yourdfpy
        |
        v
 2. STRUCTURE   checks/structure.py   is it one tree with unique names?
        |       checks/scope.py       is it a fixed-base arm with <= 7 joints?
        |
        +--> 3. INERTIA    checks/inertia.py     mass, inertia matrix
        +--> 4. JOINTS     checks/joints.py      axes, limits
        +--> 5. GEOMETRY   checks/geometry.py    collision shapes, mesh files
        +--> 6. KINEMATICS checks/kinematics.py  self-collision, reach, IK
        |        (only when step 2 passed)
        |
        +--> 8. MUJOCO     targets/mujoco_target.py   rules + live load + 1000 steps
        +--> 9. GAZEBO     targets/gazebo_target.py   rules + gz sdf + gz sim
        |        (only with --target, or ticked in the dashboard)
        v
 7. REPORT      reports/*.py          terminal text, Markdown table, JSON, SVG
10. EXPORT      targets/export.py     MJCF / SDF made by the simulator itself
11. DASHBOARD   webapp/               local web page with a 3D viewer
        |
        v
 exit code 0 (pass) or 1 (fail)  ->  git hook / GitHub Actions react to it
```

Steps 1 to 7 are the general linter. Steps 8 to 11 are the simulator part.

### Step 1: Load (`core/loader.py`)

- A `.xacro` file is expanded into plain URDF text with the `xacro` library.
- The text is first read as plain XML. This catches three cases cleanly:
  invalid XML, a file whose root is not `<robot>`, and a Xacro file that only
  defines macros (no links). The last case is skipped, not failed.
- Then `yourdfpy` parses the text into Python objects. Mesh loading is
  switched off at this point, because a broken file would crash there.
- `resolve_mesh_path` turns `package://my_robot/meshes/a.stl` into a real
  path. It asks ROS first. Without ROS it walks up the folders until it finds
  a `package.xml` with the right name.

### Step 2: Structure (`checks/structure.py`)

A URDF must be a tree: exactly one root link, every other link is the child
of exactly one joint, no loops. The check counts names, checks that every
joint connects two existing links, and walks through the tree from the root
to find links that cannot be reached.

If this step fails, the kinematics step is skipped (shown as `SKIP`), because
forward kinematics on something that is not a tree has no meaning.

### Step 3: Inertia (`checks/inertia.py`)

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

### Step 4: Joints (`checks/joints.py`)

- The axis must not be zero, should have length 1, and should not be tilted
  by a tiny angle (0.01° to 5°) away from x, y or z. Such a tilt is nearly
  always CAD export noise, and it makes the robot drift sideways.
- Revolute and prismatic joints need a `<limit>` with `lower <= upper`, and
  effort and velocity above zero (MoveIt 2 cannot plan with velocity 0).

### Step 5: Geometry (`checks/geometry.py` and `core/geometry.py`)

- A link with a visual but no collision shape lets objects pass through it.
- Mesh files must exist and load. A mesh longer than 20 m was probably
  exported in millimetres.
- Collision meshes should be **watertight** (a closed surface with no holes).
  Holes give wrong contacts and wrong automatically computed inertia.

`core/geometry.py` turns every URDF shape (box, cylinder, sphere, mesh file) into
a `trimesh` mesh. The inertia check and the collision check both use it.

### Step 6: Kinematics (`core/kinematics.py` and `checks/kinematics.py`)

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

### Step 2b: Scope (`checks/scope.py`)

Counts the moving joints and looks for branches and `floating` / `planar`
joints. A robot with more than 7 moving joints, several chains (two arms,
legs, fingers) or a moving base gets the warning "outside the tested robot
type". Nothing is switched off: it is an honest label, not a gate.

### Step 7: Report

- `reports/text.py`: output for the terminal
- `reports/markdown.py`: the pass/fail table and JSON, with one column per
  simulator
- `reports/svg.py`: the reach picture, drawn with matplotlib
- The exit code is 0 when no file has errors, otherwise 1. Git hooks and CI
  only look at this number.

### Step 8: MuJoCo (`targets/mujoco_target.py`)

Two halves that check each other.

**Static rules** look only at the file and predict what MuJoCo will do:

- `check_files`: `package://` paths and paths outside the URDF folder cannot
  be opened; a `.dae` collision mesh has no reader (error); a `.dae` visual
  mesh is harmless because MuJoCo throws visual shapes of a URDF away.
- `check_mass`: links joined by fixed joints are grouped into bodies
  (`fused_bodies` in `targets/common.py`). The root body is welded to the
  world, so its mass disappears. A moving body without mass gets an invented
  one: collision volume × 1000 kg/m³. Without a collision shape MuJoCo
  refuses to load.
- `check_joints`: inverted limits lose the limit, effort 0 means "no force
  limit", velocity limits are ignored, mimic joints become equality
  constraints, a URDF has no actuators.

**The live test** does the real thing:

1. `urdf_with_absolute_mesh_paths` makes a copy of the URDF text in which
   every mesh path is a full path (nothing else changes).
2. `mujoco.MjModel.from_xml_string` loads it. If MuJoCo refuses, its own
   error message is shown (it names the link).
3. `check_load` compares the bodies MuJoCo created with the links of the URDF
   and lists the links that were merged away.
4. `check_mass` runs again, now with the masses MuJoCo really uses, and fills
   the URDF-against-MuJoCo table of the dashboard.
5. `check_contacts` calls `mj_forward` and lists pairs of bodies that touch
   at the start pose. On the UR arms it finds the base touching the shoulder:
   MuJoCo ignores parent–child contacts, **except when the parent is the
   world**, and the base of a URDF becomes part of the world.
6. `check_step` simulates 1000 steps and fails on NaN values or MuJoCo
   warnings.

When the `mujoco` package is not installed, the three live checks show
`SKIP` and the static rules still run.

### Step 9: Gazebo (`targets/gazebo_target.py`)

Same idea.

**Static rules:**

- `check_base`: Gazebo only bolts the robot down when the root link is
  called `world`. Any other root is a free body.
- `check_links`: a moving link without mass is deleted together with its
  joint and all links below it. A root link without mass (and not called
  `world`) empties the whole model. Gazebo still exits with success.
- `check_files`: `package://` becomes `model://`, which only works when
  `GZ_SIM_RESOURCE_PATH` contains the folder above the package. The check
  prints the exact `export` line. Relative paths break when the SDF moves.
- `check_joints`: effort 0 and velocity 0 are copied into the SDF and lock
  the joint; plugins named `libgazebo_ros*.so` belong to the old Gazebo
  Classic and cannot be loaded; no plugin at all means passive joints.

**The live test** runs Gazebo's own programs with `subprocess` (arguments as
a list, never a shell string):

1. `gz sdf -p robot.urdf` converts. The output is compared with the URDF:
   which links survived, which became frames, which vanished, total mass.
   Warnings the converter printed are shown.
2. `gz sdf -k model.sdf` validates the result.
3. `gz sim -s -r --iterations 1000 world.sdf` runs the model without a
   window in a small world file the linter writes. Lines marked `[Err]` are
   reported. Each run gets its own `GZ_PARTITION`, so it cannot talk to a
   Gazebo you have open.

`gz` missing → all three live checks `SKIP`. Only `gz sim` missing (as in
the Docker image, where it would add 1.5 GB) → only the third one skips.

### Step 10: Export (`targets/export.py`)

The user rule for this project is **no auto-fix**: a tool that silently
"repairs" a mass or a limit can put a wrong number on a real machine. So the
export changes nothing. It hands back what the simulator's own converter
produced:

- **MuJoCo:** `mj_saveLastXML` writes the MJCF. The mesh files are copied
  into an `assets/` folder and the paths are rewritten so the zip works on
  any computer. Before the zip is handed out, the file is **loaded again in
  MuJoCo** as proof.
- **Gazebo:** the SDF from `gz sdf -p`. Empty models and models the
  validator rejects are refused.
- Both zips contain `CONVERSION_NOTES.txt` with every finding of that
  simulator, so the next person knows what changed on the way.

### Step 11: Dashboard (`webapp/`)

`urdf-lint` without arguments starts a small web server and opens the
browser.

- `server.py` uses only Python's standard library (`http.server`). It
  listens on `127.0.0.1`, so only this computer can reach it.
- `uploads.py` stores dropped files in a temporary folder. File names come
  from the browser and are treated as untrusted (see Q3).
- `scene.py` sends the robot to the browser: links and joints as JSON, and
  the triangles of each link as a small binary block.
- `static/viewer.js` rebuilds the robot with three.js. Each joint is two
  nested groups: one holds the fixed `<origin>`, one holds the motion. A
  slider only changes the motion group, and three.js moves everything below
  it. That is forward kinematics done by the scene graph.
- `static/app.js` draws the tiles, the check tabs, the comparison table and
  the download buttons. Status is always an icon plus a word, never colour
  alone.

---

## 3. The automation

### Dockerfile

Starts from the official `ros:jazzy-ros-core` image, installs `xacro`,
Gazebo's converter (`gz sdf`), `git`, and the Python libraries including
MuJoCo into a virtual environment, and copies the project in. CI runs every
command inside this image, so "it works on my machine" and "it works in CI"
are the same statement.

### `.github/workflows/ci.yml`

One job on a free GitHub runner:

1. Build the image (up to three attempts, with a mirror for the base image).
2. Download the real robots with `scripts/fetch_robots.py` (pinned commits;
   the files are never stored in this repository).
3. Run pytest inside the image. The tests load the UR, Fanuc and KUKA arms
   into MuJoCo and into Gazebo's converter.
4. **Self-test:** lint `examples/broken_arm.urdf` and fail the build if the
   linter accepts it. This protects against a change that silently disables a
   check.
5. **Gate:** lint the good examples. A failure here fails the build.
6. Write `report.md`, `report.json` and the SVG pictures, with
   `--target mujoco gazebo`.
7. **On pull requests:** push the pictures to the `urdf-lint-reports` branch
   and post `report.md` as a comment (updating the earlier comment if there
   is one).
8. **On the default branch:** run `reports/readme.py`, which replaces the text
   between `<!-- METRICS:START -->` and `<!-- METRICS:END -->` in the README,
   then commit the README and pictures with `[skip ci]` in the message.

### Pre-commit hook

`.pre-commit-hooks.yaml` lets any other repository use the linter as a
pre-commit hook. The hook receives the changed `.urdf` / `.xacro` files and
blocks the commit when the exit code is 1.

---

## 4. Engineering trade-offs

The first three belong to the simulator part and are the ones to lead with
in an interview. Trade-offs 4 to 6 are from the general linter.

### Trade-off 1: ask the real simulator instead of only writing rules about it

**Options.** (a) Write rules from the documentation ("MuJoCo drops X").
(b) Load the robot into the simulator and look at the result.

**Chosen: both, and they must agree.** Every static rule has a test in which
the live simulator confirms it (for example
`test_massless_link_is_really_dropped_by_gazebo`).

**Why.** Rules alone go stale when a simulator changes, and they can simply
be wrong. During development the assumption "MuJoCo drops mimic joints" was
tested and turned out false: it converts them into equality constraints.
Only the live test caught that. The live test alone is not enough either: it
needs the simulator installed, and it shows *that* something is different,
not *why* or what to do about it.

**Cost.** MuJoCo (a pip package) and Gazebo (a system install) become
optional dependencies, and every live check needs a clean `SKIP` path. A full
run takes about 3 seconds instead of 1.

### Trade-off 2: report and export, never auto-fix

**Options.** (a) Repair the file: add missing masses, swap inverted limits,
add a `world` link. (b) Explain the problem and let the engineer decide.

**Chosen: (b).** The export is the unchanged output of each simulator's own
converter, plus a notes file.

**Why.** The right fix depends on things the tool cannot know. A missing
mass could be 3 kg or 30 kg. Inverted limits could be a typo in either
number. A wrong guess that looks plausible is worse than an error, because
industrial arms are heavy and the same file often drives the real machine.

**Cost.** The user has more work. To make that work small, every message
says what to change (for example the exact `<link name="world"/>` lines, or
the exact `export GZ_SIM_RESOURCE_PATH=...` command).

### Trade-off 3: a web page from the standard library instead of a framework or a desktop app

**Options.** (a) Flask/FastAPI plus React. (b) A desktop GUI (Qt).
(c) Python's built-in `http.server`, plain HTML/CSS/JavaScript, and one
bundled library (three.js) for the 3D view.

**Chosen: (c).**

**Why.** Zero new Python dependencies and no build step: `pip install` and
it runs, also in Docker and over SSH (open the printed address). The whole
front end is three readable files. three.js is bundled, so it works offline.

**Cost.** Things a framework gives for free had to be written and tested by
hand: routing, upload limits, safe file names, safe zip extraction, the
secret token (see Q3). The server is single-user by design. Meshes are sent
in a tiny own format (two counts, then points, then triangles) instead of
glTF, which keeps both sides to a few lines but only carries geometry, not
textures.

### Trade-off 4: own forward kinematics instead of a library

**Decision.** `core/kinematics.py` implements FK, the Jacobian and IK in one file of
about 280 lines of numpy (half of them comments), instead of using `yourdfpy`'s scene graph, Pinocchio or KDL.

**Gained.** A linter must keep working on files that are *broken*, which is
exactly where libraries tend to crash or silently "fix" values. The code has
no compiled dependency, and it is short enough to read in one sitting.

**Paid.** Only revolute, continuous, prismatic and fixed joints are supported.
Mimic joints are followed in FK but ignored in the Jacobian. A mature library
would be faster and would support more joint types.

### Trade-off 5: exact mesh intersection at one pose instead of a collision library over many poses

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

### Trade-off 6: random sampling for the reach envelope instead of an exact method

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

---

## 5. Likely interview questions

### Q1. Why does the same URDF behave differently in MuJoCo and in Gazebo?

> Because neither simulates URDF. Each converts it to its own format first,
> and the converters make different choices where URDF leaves a gap.
>
> Four examples I measured on real robots:
>
> 1. **The base.** MuJoCo welds the root link to the world. Gazebo only does
>    that when the root link is named `world`; otherwise the arm is a free
>    body. The KUKA iiwa7 and Fanuc files I tested are fixed in MuJoCo and
>    loose in Gazebo.
> 2. **Missing mass.** The public Fanuc M-710iC description has no
>    `<inertial>` tags. MuJoCo invents 221 kg from the collision shapes at
>    the density of water. Gazebo deletes every link and spawns an empty
>    model. Neither reports an error.
> 3. **Base mass.** The UR5e weighs 21.7 kg in the URDF and in Gazebo, but
>    17.7 kg in MuJoCo, because the 4 kg base became part of the world.
> 4. **Contacts.** In MuJoCo the UR base and shoulder are in contact at the
>    start, which acts like friction on joint 1. MuJoCo filters parent–child
>    contacts, but not when the parent is the world body.
>
> My tool predicts these from the file and then confirms them by loading the
> robot into each simulator.

### Q2. Your tool finds problems. Why does it not fix them?

> Because a wrong automatic fix is more dangerous than no fix. If a link has
> no mass, the tool could guess one from the volume, which is exactly what
> MuJoCo does, and exactly the silent behaviour I am warning about. The file
> often also drives the real robot, so I do not want a tool that edits
> physical values by guessing.
>
> Instead each message says what the simulator will do and what to change,
> and the export gives the simulator's own converted file with a notes file.
> The export is also verified: the MJCF is loaded again in MuJoCo and the
> SDF goes through `gz sdf -k` before the user gets it.

### Q3. Your dashboard is a web server that can read files. How did you make that safe?

> It is a local tool, so the threats are other programs and web pages on the
> same computer, and bad file names in uploads.
>
> - It binds to `127.0.0.1`, so other machines cannot connect.
> - Every API request needs a random token that is only written into the
>   dashboard page. Another web site open in the same browser can send
>   requests to `127.0.0.1`, but it cannot read my page to get the token.
> - The `Host` header must be `127.0.0.1` or `localhost`, which blocks DNS
>   rebinding (a site that points its own name at 127.0.0.1).
> - Uploaded file names are untrusted. `safe_join` rejects `..`, resolves
>   the path and checks that it is still inside the upload folder.
> - Zip files get the same check for every entry, plus limits on file count
>   and total size, and extraction stops when an entry is larger than its
>   header claims (zip bomb).
> - Text from the robot file is put into the page with `textContent`, never
>   as HTML, so a link named `<script>` is shown as text.
> - External programs are started with an argument list, never through a
>   shell, so a file name cannot become a command.
>
> Each of these has a test in `tests/test_webapp.py`.

### Q4. Why must an inertia matrix be positive definite, and what is the triangle inequality?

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

*Code: `check_positive_definite` in `checks/inertia.py`.*

### Q5. How does your forward kinematics work, and how do you know it is correct?

Each link pose is a 4x4 homogeneous transform. Starting with the identity at
the root, I go down the tree and multiply
`parent pose x joint origin x joint motion`. The motion is a rotation about
the joint axis (Rodrigues' formula) for revolute joints and a translation
along the axis for prismatic joints.

Correctness is tested three ways: hand-calculated poses (the arm straight up
is 1.1 m tall; bending the shoulder by 90° puts the tool at x = 0.7, z = 0.4),
the analytic Jacobian is compared with finite differences of FK, and IK
solutions are fed back through FK to confirm the tip lands on the target.

*Code: `Kinematics.forward` in `core/kinematics.py`, tests in `tests/test_kinematics.py`.*

### Q6. What is a Jacobian, and why damped least squares for IK?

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

*Code: `position_jacobian` and `solve_ik` in `core/kinematics.py`.*

### Q7. How do you keep the self-collision check from flooding people with false alarms?

Three filters. Links joined by fixed joints are merged into one rigid group,
since they cannot move against each other. Groups connected by a single
moving joint are skipped, because neighbours always touch at the joint. And
overlaps below 0.1 cm³ are ignored as numerical noise. Only what is left is
reported, with the overlap volume so the user can judge it.

The known weak spot is the convex-hull fallback for collision meshes with
holes, which can overestimate. The mesh check warns about non-watertight
collision meshes separately, so the user is told about the root cause.

*Code: `rigid_groups` and `check_self_collision` in `checks/kinematics.py`.*

### Q8. Walk me through the CI pipeline. How does the README update itself without looping forever?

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

*Code: `.github/workflows/ci.yml`, `urdf_linter/reports/readme.py`.*

### Q9. How do you know the tool itself is right?

> Three layers. First, unit tests with tiny hand-made robots where I know the
> answer. Second, every prediction about a simulator is checked against the
> simulator in the same test. Third, real robots: CI downloads the UR3e,
> UR5e, UR10e, a Fanuc M-710iC and a KUKA iiwa7 at pinned commits and runs
> everything on them. The UR arms must produce zero errors and zero warnings
> in the general checks, which is my false-alarm test. CI also lints a
> deliberately broken robot and fails if the linter accepts it.
>
> There is a fourth layer, a fault-injection benchmark: a script plants 30
> known bugs, one at a time, into the clean UR5e file and counts how many
> the linter reports. It finds 26. ROS's own `check_urdf` finds 4 of the
> same 30, and never finishes on the file with a kinematic loop. The 4 I
> miss are all "valid file, wrong numbers": an offset in millimetres, limits
> in degrees, a link 20 % too short and a flipped axis. The first two I can
> add a check for; the last two need the data sheet of the real robot.
>
> What I cannot claim: five robots from three vendors is a small sample, and
> the tool is not tested on anything that is not a fixed-base arm. I wrote
> the 30 bugs myself, so the benchmark is a self-test, not an independent
> study.

*Code: `scripts/benchmark.py`, `tests/test_benchmark.py`.*

### Bonus: what would you improve next?

- Close the two gaps the benchmark found: flag a reach that is far too big
  for an arm (offset typed in millimetres) and joint limits of many full
  turns (limits typed in degrees).
- Check MuJoCo contacts and self-collision over sampled poses, not only at
  the start pose.
- Compare joint damping, friction and armature between the two simulators
  with a small step-response test.
- Add Isaac Sim (USD) as a third target.
- More vendors in the robot corpus (ABB, Yaskawa, Franka).
- Make thresholds configurable from a file in the repository.
- Emit inline annotations on the changed lines of the pull request.

---

## 6. How practical is it? (honest scoreboard)

These are my estimates from the measurements above. The one measured
number is the fault-injection benchmark (26 of 30 planted bugs found on a
UR5e, see Q9); the scores themselves are a judgement.

| Use | Score | Why |
|---|---|---|
| Fixed-base industrial arm, ≤ 7 joints: URDF → MuJoCo / Gazebo import check | **8 / 10** | Tested on 5 real arms from 3 vendors with no false alarms on the UR family; every simulator rule is confirmed by the simulator; found real problems in public robot files. Not 10 because the sample is small, contacts are checked at one pose only, and controller tuning is not checked. |
| Same robots: general URDF hygiene (inertia, limits, meshes) | 8 / 10 | Mature checks, tuned on the same robots. |
| Arms with grippers, dual arms, mobile manipulators | 4 / 10 | Loads and runs, but outside the tested scope (the tool says so). |
| Humanoids, legged and wheeled robots | 3 / 10 | Static checks still work; kinematics follows one chain only; floating bases are not modelled. |
| Closed-loop mechanisms (parallel robots) | 2 / 10 | URDF cannot describe them properly. |

---

The full list of what version 1.0.0 does not do or was not tested on is in
the README, section "Constraints of the current version". Know that list: an
interviewer trusts a candidate who can say where their own tool stops.

---

## 7. Glossary

| Term | Meaning |
|---|---|
| URDF | Unified Robot Description Format, an XML file describing a robot |
| Xacro | XML macros: URDF with variables, maths and reusable blocks |
| MJCF | MuJoCo's own model format (XML) |
| SDF | Simulation Description Format, Gazebo's own model format (XML) |
| Link | A rigid part of the robot |
| Joint | A connection between two links (fixed, revolute, continuous, prismatic) |
| Body (MuJoCo) | A group of links that cannot move against each other |
| Frame (SDF) | A named coordinate system without mass, what a merged link becomes |
| Welded / fused / lumped | Links joined by fixed joints are merged into one rigid body |
| Actuator | The motor model of a simulator; a URDF has none |
| Equality constraint | MuJoCo's way to force two joints to move together (mimic) |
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
| Path traversal | Using `..` in a file name to write outside the allowed folder |
| CSRF / DNS rebinding | Ways a web site can make your browser talk to a local server |

---

## 8. Study plan

Work through these in order. Each one should take 30 to 60 minutes.

1. **Run it.** Start `urdf-lint`, click `good_arm.urdf`, then
   `broken_arm.urdf`. Move the sliders. Read every message in all three tabs.
2. **Break something yourself.** Copy `good_arm.urdf`, delete the
   `<inertial>` of `link2`, and predict what the MuJoCo and Gazebo tabs will
   say before you drop the file in.
3. **Read `core/results.py`, `core/model.py` and `runner.py`.** They are
   short and show how a check plugs into the program.
4. **Read `checks/inertia.py`.** Compute the inertia of the base box of
   `good_arm.urdf` by hand with `m/12 (a² + b²)` and compare it with the file.
5. **Read `core/kinematics.py`.** On paper, compute where `tool0` is when
   `joint2` is 90°. Compare with `test_shoulder_bent_by_90_degrees`.
6. **Read `targets/common.py` and `targets/mujoco_target.py`.** Draw the
   bodies of `good_arm.urdf` the way `fused_bodies` groups them. Then open a
   Python shell, load the file with `mujoco.MjModel.from_xml_path` and print
   `model.nbody` and `model.body_mass`.
7. **Read `targets/gazebo_target.py`.** Run
   `gz sdf -p examples/good_arm.urdf` yourself and find the `<frame>` that
   `tool0` became.
8. **Download the real robots** with `scripts/fetch_robots.py` and analyze
   the Fanuc arm. Explain in your own words why Gazebo shows an empty model.
9. **Read `webapp/uploads.py` and its tests.** Explain what would happen
   without `safe_join`.
10. **Read `ci.yml` top to bottom**, then open the Actions tab on GitHub and
    match each step in a real run to the file.
11. **Add a rule.** For example: warn in the MuJoCo target when a joint has
    no `<dynamics>` friction. Write the function, write a test that confirms
    it with the live model (`mj_model.dof_frictionloss`). Being able to say
    "I added this rule myself" is worth more than everything else in this
    guide.
12. **Practise the answers out loud**, without reading them.
