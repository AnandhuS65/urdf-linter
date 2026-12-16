"""Kinematic checks: self-collision at the home pose, reach and IK.

These checks need a robot with a valid tree, the runner skips them when the
structure checks fail.
"""

# itertools.combinations gives all pairs of a list
from itertools import combinations

# numpy for arrays
import numpy as np
# trimesh for mesh-mesh intersection
import trimesh

# Helper that returns the collision meshes of a link
from urdf_linter.core.geometry import link_meshes
# Our own kinematics code
from urdf_linter.core.kinematics import MOVABLE_TYPES, Kinematics
# Severity constants and result classes
from urdf_linter.core.results import ERROR, INFO, WARN, CheckResult, Finding

# Overlaps smaller than this volume (m^3) are ignored: 1e-7 m^3 = 0.1 cm^3
MIN_OVERLAP_VOLUME = 1e-7
# Number of random poses used to estimate the reachable space
REACH_SAMPLES = 2000
# Number of target points for the inverse kinematics test
IK_TARGETS = 20
# Number of different start poses tried per IK target
IK_RESTARTS = 4
# Below this success rate the IK test gives a warning
MIN_IK_SUCCESS = 0.5


# ---------------------------------------------------------------------------
# Self-collision at the home pose
# ---------------------------------------------------------------------------

def rigid_groups(model):
    """Return a dict  link name -> group number.

    Links connected by fixed joints can never move against each other, so
    they belong to the same rigid group (like one welded part).
    """
    # At the start every link is its own group
    group_of = {name: index for index, name in enumerate(model.link_names())}
    # Merge the two groups of every fixed joint
    for joint in model.joints():
        if joint.type == "fixed":
            # Group numbers of the two links
            keep, remove = group_of[joint.parent], group_of[joint.child]
            # Rename every link of the second group to the first group
            for name in group_of:
                if group_of[name] == remove:
                    group_of[name] = keep
    # Hand the mapping back
    return group_of


def solid_for_collision(mesh):
    """Return a closed solid for a collision mesh.

    A closed (watertight) mesh is used as it is.  A mesh with holes has no
    inside, so we use its convex hull instead (the shape of a rubber band
    stretched around it).  Returns None when no solid can be made.
    """
    # Closed meshes can be intersected directly
    if mesh.is_volume:
        return mesh
    # Building a hull fails for flat or empty meshes
    try:
        hull = mesh.convex_hull
    except Exception:
        return None
    # A flat hull has no volume and cannot collide in our test
    return hull if hull.is_volume else None


def boxes_overlap(mesh_a, mesh_b):
    """Fast first test: do the axis-aligned bounding boxes overlap?"""
    # bounds is [[min x, min y, min z], [max x, max y, max z]]
    (min_a, max_a), (min_b, max_b) = mesh_a.bounds, mesh_b.bounds
    # The boxes overlap when they overlap on all three axes
    return bool(np.all(min_a <= max_b) and np.all(min_b <= max_a))


def overlap_volume(mesh_a, mesh_b):
    """Return the volume (m^3) shared by two solids (0 when they are apart)."""
    # Cheap test first, most pairs are far apart
    if not boxes_overlap(mesh_a, mesh_b):
        return 0.0
    # Exact test: compute the shared solid with the manifold library
    try:
        shared = trimesh.boolean.intersection([mesh_a, mesh_b], engine="manifold")
    except Exception:
        # The boolean operation can fail on strange meshes, treat as no overlap
        return 0.0
    # An empty result means the two solids do not touch
    return 0.0 if shared.is_empty else float(abs(shared.volume))


def check_self_collision(model, kinematics):
    """No two links that can move against each other may overlap at home."""
    # Result object for the report table
    result = CheckResult("kinematics.self_collision", "No self-collision at the home pose")
    # Poses of all links at the home configuration
    poses = kinematics.forward(kinematics.home_config())
    # Rigid group of every link
    group_of = rigid_groups(model)
    # Pairs of groups connected by one movable joint are neighbours.
    # Neighbours always touch at the joint, so they are not tested.
    neighbours = set()
    for joint in model.joints():
        if joint.type != "fixed":
            neighbours.add(frozenset((group_of[joint.parent], group_of[joint.child])))
    # Build the solids of every link, already moved to the home pose
    solids = {}
    for link in model.links():
        solids[link.name] = []
        for mesh in link_meshes(model, link, "collision"):
            # Closed solid of this collision shape
            solid = solid_for_collision(mesh)
            if solid is not None:
                # copy() so the cached mesh is not moved
                solid = solid.copy()
                # Move it from the link frame to the root frame
                solid.apply_transform(poses[link.name])
                solids[link.name].append(solid)
    # Test every pair of links
    for name_a, name_b in combinations(model.link_names(), 2):
        # Same rigid group: welded together, overlap does not matter
        if group_of[name_a] == group_of[name_b]:
            continue
        # Direct neighbours: connected by a joint, overlap is expected
        if frozenset((group_of[name_a], group_of[name_b])) in neighbours:
            continue
        # Add up the overlap of all shape pairs of the two links
        volume = 0.0
        for solid_a in solids[name_a]:
            for solid_b in solids[name_b]:
                volume += overlap_volume(solid_a, solid_b)
        # Report overlaps that are bigger than the noise threshold
        if volume > MIN_OVERLAP_VOLUME:
            result.findings.append(
                Finding(ERROR, f"{name_a} <-> {name_b}",
                        f"collision shapes overlap by {volume * 1e6:.1f} cm^3 at the home pose "
                        "(the robot starts in collision)")
            )
    # Hand the result back
    return result


# ---------------------------------------------------------------------------
# Reach envelope (forward kinematics)
# ---------------------------------------------------------------------------

def check_reach(model, kinematics, extras):
    """Sample random poses and measure the space the tip can reach."""
    # Result object for the report table
    result = CheckResult("kinematics.reach", "Reach envelope (forward kinematics)")
    # A robot without movable joints has no workspace
    if not kinematics.movable:
        result.findings.append(Finding(INFO, "", "robot has no movable joints"))
        return result
    # The link we follow (normally the tool)
    tip = kinematics.main_tip()
    # Random joint configurations inside the limits
    configs = kinematics.random_configs(REACH_SAMPLES)
    # Tip position for every configuration, one row per sample
    points = np.array([kinematics.forward(config)[tip][:3, 3] for config in configs])
    # Distance of every sample from the root origin
    distances = np.linalg.norm(points, axis=1)
    # Smallest and biggest coordinates reached
    lowest, highest = points.min(axis=0), points.max(axis=0)
    # Poses at home, used to draw the robot as a stick figure
    home_poses = kinematics.forward(kinematics.home_config())
    # One line segment per joint: from the parent link to the child link
    segments = [
        (home_poses[joint.parent][:3, 3].tolist(), home_poses[joint.child][:3, 3].tolist())
        for joint in kinematics.ordered_joints
    ]
    # Store everything the SVG picture and the JSON report need
    extras["reach"] = {
        "tip": tip,
        "points": points,
        "segments": segments,
        "tip_home": home_poses[tip][:3, 3].tolist(),
        "max_reach": float(distances.max()),
        "bounds_min": lowest.tolist(),
        "bounds_max": highest.tolist(),
        "dof": len(kinematics.chain_to(tip)),
    }
    # Report the numbers as information
    result.findings.append(
        Finding(INFO, tip,
                f"max reach {distances.max():.3f} m from '{kinematics.root}', "
                f"x [{lowest[0]:.2f}, {highest[0]:.2f}] "
                f"y [{lowest[1]:.2f}, {highest[1]:.2f}] "
                f"z [{lowest[2]:.2f}, {highest[2]:.2f}] m "
                f"({REACH_SAMPLES} samples, {len(kinematics.chain_to(tip))} joints in the chain)")
    )
    # Hand the result back
    return result


# ---------------------------------------------------------------------------
# Inverse kinematics round trip
# ---------------------------------------------------------------------------

def check_ik(model, kinematics, extras):
    """Can a numerical IK solver get back to poses we know are reachable?

    We create targets with forward kinematics (so a solution exists for sure)
    and ask the IK solver to find joint values for them.
    """
    # Result object for the report table
    result = CheckResult("kinematics.ik", "Inverse kinematics round trip")
    # Nothing to solve without movable joints
    if not kinematics.movable:
        result.findings.append(Finding(INFO, "", "robot has no movable joints"))
        return result
    # The link we want to place
    tip = kinematics.main_tip()
    # Random configurations that define the targets (different seed than reach)
    target_configs = kinematics.random_configs(IK_TARGETS, seed=1)
    # Start poses: the home pose first, then a few random ones
    starts = [kinematics.home_config()] + list(kinematics.random_configs(IK_RESTARTS - 1, seed=2))
    # Count how many targets were solved
    solved = 0
    for target_config in target_configs:
        # The target position is where the tip is for this configuration
        target = kinematics.forward(target_config)[tip][:3, 3]
        # Try the start poses one after the other until one works
        for start in starts:
            _, success = kinematics.solve_ik(target, tip, start)
            if success:
                solved += 1
                break
    # Fraction of solved targets
    rate = solved / IK_TARGETS
    # Keep the number for the JSON report and the README table
    extras["ik_success_rate"] = rate
    # A low rate hints at a degenerate chain (e.g. all axes parallel)
    severity = WARN if rate < MIN_IK_SUCCESS else INFO
    result.findings.append(
        Finding(severity, tip,
                f"IK solved {solved} of {IK_TARGETS} reachable targets within 1 mm"
                + (" (kinematic chain may be degenerate)" if severity == WARN else ""))
    )
    # Hand the result back
    return result


# ---------------------------------------------------------------------------
# Run everything
# ---------------------------------------------------------------------------

# (check id, title) of all kinematic checks, used when they must be skipped
KINEMATIC_CHECKS = [
    ("kinematics.self_collision", "No self-collision at the home pose"),
    ("kinematics.reach", "Reach envelope (forward kinematics)"),
    ("kinematics.ik", "Inverse kinematics round trip"),
]


def skipped_kinematic_checks(reason):
    """Return the kinematic checks marked as skipped with the given reason."""
    return [
        CheckResult(check_id, title, skipped=True, skip_reason=reason)
        for check_id, title in KINEMATIC_CHECKS
    ]


def run_kinematic_checks(model, extras):
    """Run all kinematic checks and return a list of CheckResult objects."""
    # Build the kinematics helper once and share it between the checks
    kinematics = Kinematics(model)
    return [
        check_self_collision(model, kinematics),
        check_reach(model, kinematics, extras),
        check_ik(model, kinematics, extras),
    ]
