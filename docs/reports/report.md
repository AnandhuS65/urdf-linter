## URDF lint report

| File | Result | MuJoCo | Gazebo | Errors | Warnings | Mass (kg) | Max reach (m) | IK success |
|---|---|---|---|---|---|---|---|---|
| `examples/broken_arm.urdf` | ❌ FAIL | ❌ FAIL | ❌ FAIL | 6 | 10 | 8.20 | 1.39 | 100 % |
| `examples/good_arm.urdf` | ✅ PASS | ✅ PASS | ✅ PASS | 0 | 0 | 9.50 | 1.10 | 100 % |
| `examples/two_link.urdf.xacro` | ⚠️ WARN | ⚠️ WARN | ✅ PASS | 0 | 1 | 5.00 | 0.60 | 100 % |

### ❌ FAIL · `examples/broken_arm.urdf` · robot `broken_arm`

| Check | Status | Details |
|---|---|---|
| File can be loaded | ✅ PASS |  |
| Unique link / joint names | ✅ PASS |  |
| Links and joints form one tree | ✅ PASS |  |
| Robot type: fixed-base arm, 7 joints or fewer | ✅ PASS | **INFO** 3 moving joints in one chain |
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
| MuJoCo: mesh files can be opened | ✅ PASS |  |
| MuJoCo: joint limits and motors carry over | ⚠️ WARN | **WARN** `joint3`: limits are inverted (2 > -2). MuJoCo silently removes the limit, the joint can turn forever (Gazebo swaps the two numbers instead)<br>**INFO** URDF velocity limits are ignored by MuJoCo (it has no joint speed limit)<br>**INFO** 3 of 3 moving joints have no damping. Real gearboxes have a lot of it; add <dynamics damping=...> or expect an arm that swings freely<br>**INFO** a URDF has no MuJoCo actuators: after loading, the joints are passive. Add an <actuator> section to the exported file to drive them |
| MuJoCo: masses match the URDF | ✅ PASS | **INFO** `base_link`: MuJoCo welds the root body to the world (fixed base); its mass of 5.00 kg does not exist in the simulation |
| MuJoCo: the robot loads (live test) | ❌ FAIL | **ERROR** MuJoCo refuses to load the robot: Error: error 'inertia must have positive eigenvalues' in fullinertia Element name 'link1', id 2 |
| MuJoCo: no contacts at the start pose (live test) | ⏭️ SKIP | the robot did not load in MuJoCo |
| MuJoCo: simulation runs without numerical problems (live test) | ⏭️ SKIP | the robot did not load in MuJoCo |
| Gazebo: the base is fixed to the world | ⚠️ WARN | **WARN** `base_link`: the root link is 'base_link', not 'world'. Gazebo then treats the arm as a free body that is not bolted down: it tips over as soon as it moves. MuJoCo fixes the very same file to the ground. Add <link name="world"/> and a fixed joint from 'world' to 'base_link' to get the same behaviour in both |
| Gazebo: every moving link has mass | ✅ PASS |  |
| Gazebo: mesh files can be found | ✅ PASS |  |
| Gazebo: joint limits and control carry over | ⚠️ WARN | **WARN** `joint3`: limits are inverted (2 > -2). Gazebo swaps the two numbers and carries on (MuJoCo removes the limit instead)<br>**INFO** no <gazebo> plugin and no <ros2_control> tag: in Gazebo the joints are passive and no joint states are published. Add gz_ros2_control or a joint controller plugin |
| Gazebo: conversion to SDF keeps every link (live test) | ❌ FAIL | **INFO** `camera`: 1 link(s) on fixed joints are merged into their parent and only remain as frames (their mass is added to the parent)<br>**INFO** total mass: 8.20 kg in the URDF, 8.20 kg in Gazebo<br>**WARN** converter: Warning [parser_urdf.cc:3132] urdf2sdf: revolute joint [joint3] with limits: lowStop[2] > highStop[-2], switching the two.<br>**ERROR** converter: Error Code 19: Msg: A link named link1 has invalid inertia. |
| Gazebo: the converted SDF is valid (live test) | ❌ FAIL | **ERROR** validator: Error Code 19: Msg: A link named link1 has invalid inertia. |
| Gazebo: simulation runs (live test) | ⏭️ SKIP | the converted model is empty or invalid |

![Reach envelope of broken_arm](examples_broken_arm_urdf.svg)

### ✅ PASS · `examples/good_arm.urdf` · robot `good_arm`

| Check | Status | Details |
|---|---|---|
| File can be loaded | ✅ PASS |  |
| Unique link / joint names | ✅ PASS |  |
| Links and joints form one tree | ✅ PASS |  |
| Robot type: fixed-base arm, 7 joints or fewer | ✅ PASS | **INFO** 3 moving joints in one chain |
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
| Reach envelope (forward kinematics) | ✅ PASS | **INFO** `tool0`: max reach 1.100 m from 'world', x [-0.69, 0.70] y [-0.69, 0.69] z [0.11, 1.10] m (2000 samples, 3 joints in the chain) |
| Inverse kinematics round trip | ✅ PASS | **INFO** `tool0`: IK solved 20 of 20 reachable targets within 1 mm |
| MuJoCo: mesh files can be opened | ✅ PASS |  |
| MuJoCo: joint limits and motors carry over | ✅ PASS | **INFO** URDF velocity limits are ignored by MuJoCo (it has no joint speed limit)<br>**INFO** 3 of 3 moving joints have no damping. Real gearboxes have a lot of it; add <dynamics damping=...> or expect an arm that swings freely<br>**INFO** a URDF has no MuJoCo actuators: after loading, the joints are passive. Add an <actuator> section to the exported file to drive them |
| MuJoCo: masses match the URDF | ✅ PASS | **INFO** `world`: MuJoCo welds the root body to the world (fixed base); its mass of 5.00 kg does not exist in the simulation<br>**INFO** total mass: 9.50 kg in the URDF, 4.50 kg in MuJoCo (the difference is the welded base) |
| MuJoCo: the robot loads (live test) | ✅ PASS | **INFO** loaded: 3 moving bodies, 3 joints, 4 collision shapes, 0 actuators<br>**INFO** `world, base_link, tool0`: 3 of 6 URDF links are not separate bodies in MuJoCo: the root is welded to the world and links on fixed joints are merged into their parent. Frames such as tool0 are gone; add a <site> if you need them |
| MuJoCo: no contacts at the start pose (live test) | ✅ PASS |  |
| MuJoCo: simulation runs without numerical problems (live test) | ✅ PASS | **INFO** 1000 steps (2.0 s of simulated time) without numerical problems. The arm has no motors, so it swings under gravity; fastest joint: 0.0 rad/s |
| Gazebo: the base is fixed to the world | ✅ PASS | **INFO** `world`: the root link is called 'world': Gazebo bolts the robot down |
| Gazebo: every moving link has mass | ✅ PASS |  |
| Gazebo: mesh files can be found | ✅ PASS |  |
| Gazebo: joint limits and control carry over | ✅ PASS | **INFO** no <gazebo> plugin and no <ros2_control> tag: in Gazebo the joints are passive and no joint states are published. Add gz_ros2_control or a joint controller plugin |
| Gazebo: conversion to SDF keeps every link (live test) | ✅ PASS | **INFO** `tool0`: 1 link(s) on fixed joints are merged into their parent and only remain as frames (their mass is added to the parent)<br>**INFO** total mass: 9.50 kg in the URDF, 9.50 kg in Gazebo |
| Gazebo: the converted SDF is valid (live test) | ✅ PASS |  |
| Gazebo: simulation runs (live test) | ⏭️ SKIP | the simulator 'gz sim' is not installed here (only the converter 'gz sdf') |

![Reach envelope of good_arm](examples_good_arm_urdf.svg)

### ⚠️ WARN · `examples/two_link.urdf.xacro` · robot `two_link`

| Check | Status | Details |
|---|---|---|
| File can be loaded | ✅ PASS |  |
| Unique link / joint names | ✅ PASS |  |
| Links and joints form one tree | ✅ PASS |  |
| Robot type: fixed-base arm, 7 joints or fewer | ✅ PASS | **INFO** 1 moving joints in one chain |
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
| Reach envelope (forward kinematics) | ✅ PASS | **INFO** `tool0`: max reach 0.600 m from 'world', x [-0.50, 0.50] y [0.00, 0.00] z [0.14, 0.60] m (2000 samples, 1 joints in the chain) |
| Inverse kinematics round trip | ✅ PASS | **INFO** `tool0`: IK solved 20 of 20 reachable targets within 1 mm |
| MuJoCo: mesh files can be opened | ✅ PASS |  |
| MuJoCo: joint limits and motors carry over | ✅ PASS | **INFO** URDF velocity limits are ignored by MuJoCo (it has no joint speed limit)<br>**INFO** 1 of 1 moving joints have no damping. Real gearboxes have a lot of it; add <dynamics damping=...> or expect an arm that swings freely<br>**INFO** a URDF has no MuJoCo actuators: after loading, the joints are passive. Add an <actuator> section to the exported file to drive them |
| MuJoCo: masses match the URDF | ✅ PASS | **INFO** `world`: MuJoCo welds the root body to the world (fixed base); its mass of 4.00 kg does not exist in the simulation<br>**INFO** total mass: 5.00 kg in the URDF, 1.00 kg in MuJoCo (the difference is the welded base) |
| MuJoCo: the robot loads (live test) | ✅ PASS | **INFO** loaded: 1 moving bodies, 1 joints, 2 collision shapes, 0 actuators<br>**INFO** `world, base_link, tool0`: 3 of 4 URDF links are not separate bodies in MuJoCo: the root is welded to the world and links on fixed joints are merged into their parent. Frames such as tool0 are gone; add a <site> if you need them |
| MuJoCo: no contacts at the start pose (live test) | ⚠️ WARN | **WARN** `arm_link <-> world`: the fixed base and 'arm_link' touch at the start pose (4 contact points). MuJoCo skips collisions between a parent and its child, but NOT when the parent is the world, and the base of a URDF becomes part of the world. The contact acts like a brake on the first joint. Add a contact <exclude> to the exported file or shrink the shapes |
| MuJoCo: simulation runs without numerical problems (live test) | ✅ PASS | **INFO** 1000 steps (2.0 s of simulated time) without numerical problems. The arm has no motors, so it swings under gravity; fastest joint: 0.0 rad/s |
| Gazebo: the base is fixed to the world | ✅ PASS | **INFO** `world`: the root link is called 'world': Gazebo bolts the robot down |
| Gazebo: every moving link has mass | ✅ PASS |  |
| Gazebo: mesh files can be found | ✅ PASS |  |
| Gazebo: joint limits and control carry over | ✅ PASS | **INFO** no <gazebo> plugin and no <ros2_control> tag: in Gazebo the joints are passive and no joint states are published. Add gz_ros2_control or a joint controller plugin |
| Gazebo: conversion to SDF keeps every link (live test) | ✅ PASS | **INFO** `tool0`: 1 link(s) on fixed joints are merged into their parent and only remain as frames (their mass is added to the parent)<br>**INFO** total mass: 5.00 kg in the URDF, 5.00 kg in Gazebo |
| Gazebo: the converted SDF is valid (live test) | ✅ PASS |  |
| Gazebo: simulation runs (live test) | ⏭️ SKIP | the simulator 'gz sim' is not installed here (only the converter 'gz sdf') |

![Reach envelope of two_link](examples_two_link_urdf_xacro.svg)
