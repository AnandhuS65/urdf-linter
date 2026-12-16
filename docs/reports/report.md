## URDF lint report

| File | Result | Errors | Warnings | Mass (kg) | Max reach (m) | IK success |
|---|---|---|---|---|---|---|
| `examples/broken_arm.urdf` | ❌ FAIL | 3 | 6 | 8.20 | 1.39 | 100 % |
| `examples/good_arm.urdf` | ✅ PASS | 0 | 0 | 9.50 | 1.10 | 100 % |
| `examples/two_link.urdf.xacro` | ✅ PASS | 0 | 0 | 5.00 | 0.60 | 100 % |

### ❌ FAIL · `examples/broken_arm.urdf` · robot `broken_arm`

| Check | Status | Details |
|---|---|---|
| File can be loaded | ✅ PASS |  |
| Unique link / joint names | ✅ PASS |  |
| Links and joints form one tree | ✅ PASS |  |
| Mass is positive | ✅ PASS |  |
| Inertia matrix is physically valid | ❌ FAIL | **ERROR** `link1`: inertia matrix is not positive definite (principal moments: -0.0338, 0.0025, 0.0663) |
| Inertia fits mass and link size | ⚠️ WARN | **WARN** `link2`: inertia is too large for the shape: radius of gyration 4.52 m but the link only extends 0.204 m from its centre of mass (wrong units or wrong mass?) |
| Realistic mass ratios between links | ⚠️ WARN | **INFO** total robot mass: 8.201 kg<br>**WARN** `joint2`: mass ratio 2000:1 between 'link1' (2 kg) and 'link2' (0.001 kg), simulators become unstable above 100:1<br>**WARN** `joint3`: mass ratio 1000:1 between 'link2' (0.001 kg) and 'link3' (1 kg), simulators become unstable above 100:1 |
| Joint axes are normalised and aligned | ⚠️ WARN | **WARN** `joint2`: axis [0.0, 0.98, 0.03] has length 0.9805, it should be 1 (not every tool normalises it)<br>**WARN** `joint2`: axis [0.0, 0.98, 0.03] is tilted 1.75 deg away from a main axis (misaligned on purpose, or CAD export noise?) |
| Joint limits are valid | ❌ FAIL | **ERROR** `joint3`: lower limit 2 is above upper limit -2 |
| Visible links have collision shapes | ⚠️ WARN | **WARN** `link3`: has a <visual> but no <collision> (objects will pass through it) |
| Primitive shapes have positive sizes | ✅ PASS |  |
| Mesh files exist and are watertight | ✅ PASS |  |
| No self-collision at the home pose | ❌ FAIL | **ERROR** `base_link <-> camera`: collision shapes overlap by 125.0 cm^3 at the home pose (the robot starts in collision) |
| Reach envelope (forward kinematics) | ✅ PASS | **INFO** `camera`: max reach 1.386 m from 'base_link', x [-0.95, 0.95] y [-0.93, 0.97] z [-0.34, 1.39] m (2000 samples, 3 joints in the chain) |
| Inverse kinematics round trip | ✅ PASS | **INFO** `camera`: IK solved 20 of 20 reachable targets within 1 mm |

![Reach envelope of broken_arm](examples_broken_arm_urdf.svg)

### ✅ PASS · `examples/good_arm.urdf` · robot `good_arm`

| Check | Status | Details |
|---|---|---|
| File can be loaded | ✅ PASS |  |
| Unique link / joint names | ✅ PASS |  |
| Links and joints form one tree | ✅ PASS |  |
| Mass is positive | ✅ PASS |  |
| Inertia matrix is physically valid | ✅ PASS |  |
| Inertia fits mass and link size | ✅ PASS |  |
| Realistic mass ratios between links | ✅ PASS | **INFO** total robot mass: 9.500 kg |
| Joint axes are normalised and aligned | ✅ PASS |  |
| Joint limits are valid | ✅ PASS |  |
| Visible links have collision shapes | ✅ PASS |  |
| Primitive shapes have positive sizes | ✅ PASS |  |
| Mesh files exist and are watertight | ✅ PASS |  |
| No self-collision at the home pose | ✅ PASS |  |
| Reach envelope (forward kinematics) | ✅ PASS | **INFO** `tool0`: max reach 1.100 m from 'base_link', x [-0.69, 0.70] y [-0.69, 0.69] z [0.11, 1.10] m (2000 samples, 3 joints in the chain) |
| Inverse kinematics round trip | ✅ PASS | **INFO** `tool0`: IK solved 20 of 20 reachable targets within 1 mm |

![Reach envelope of good_arm](examples_good_arm_urdf.svg)

### ✅ PASS · `examples/two_link.urdf.xacro` · robot `two_link`

| Check | Status | Details |
|---|---|---|
| File can be loaded | ✅ PASS |  |
| Unique link / joint names | ✅ PASS |  |
| Links and joints form one tree | ✅ PASS |  |
| Mass is positive | ✅ PASS |  |
| Inertia matrix is physically valid | ✅ PASS |  |
| Inertia fits mass and link size | ✅ PASS |  |
| Realistic mass ratios between links | ✅ PASS | **INFO** total robot mass: 5.000 kg |
| Joint axes are normalised and aligned | ✅ PASS |  |
| Joint limits are valid | ✅ PASS |  |
| Visible links have collision shapes | ✅ PASS |  |
| Primitive shapes have positive sizes | ✅ PASS |  |
| Mesh files exist and are watertight | ✅ PASS |  |
| No self-collision at the home pose | ✅ PASS |  |
| Reach envelope (forward kinematics) | ✅ PASS | **INFO** `tool0`: max reach 0.600 m from 'base_link', x [-0.50, 0.50] y [0.00, 0.00] z [0.14, 0.60] m (2000 samples, 1 joints in the chain) |
| Inverse kinematics round trip | ✅ PASS | **INFO** `tool0`: IK solved 20 of 20 reachable targets within 1 mm |

![Reach envelope of two_link](examples_two_link_urdf_xacro.svg)
