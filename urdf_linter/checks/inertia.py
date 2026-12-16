"""Checks of mass and inertia values.

Wrong inertia values are the classic reason for robots that explode, shake
or fall through the floor in a physics simulator.
"""

# math for isfinite and sqrt
import math

# numpy for eigenvalues
import numpy as np

# Helper that returns the corner points of the shape of a link
from urdf_linter.core.geometry import link_points
# Severity constants and result classes
from urdf_linter.core.results import ERROR, INFO, WARN, CheckResult, Finding

# Two neighbouring links should not differ in mass by more than this factor
MAX_MASS_RATIO = 100.0
# Radius of gyration may be at most this many times the size of the link
MAX_GYRATION_RATIO = 1.5
# Radius of gyration should be at least this fraction of the size of the link
MIN_GYRATION_RATIO = 0.1


def principal_moments(inertia):
    """Return the three principal moments of inertia, sorted small to big.

    The principal moments are the eigenvalues of the 3x3 inertia matrix.
    eigvalsh is the eigenvalue function for symmetric matrices.
    """
    return np.linalg.eigvalsh(inertia)


def is_empty_frame_inertial(model, link):
    """True for a frame link whose <inertial> is all zeros and that cannot move.

    Example: an end-effector frame with <mass value="0"/> on a fixed joint.
    That is sloppy but harmless, because the link is welded to its parent.
    """
    inertial = link.inertial
    # No inertial at all, or no mass / inertia numbers
    if inertial is None or inertial.mass is None or inertial.inertia is None:
        return False
    # Everything must be exactly zero
    if inertial.mass != 0.0 or np.any(inertial.inertia != 0.0):
        return False
    # The link must be the root or hang on a fixed joint
    joint = model.parent_joint(link.name)
    return joint is None or joint.type == "fixed"


def check_mass(model):
    """Every link with an <inertial> needs a mass bigger than zero."""
    # Result object for the report table
    result = CheckResult("inertia.mass", "Mass is positive")
    # Look at every link
    for link in model.links():
        # --- link without <inertial> -----------------------------------------
        if link.inertial is None:
            # Find the joint that moves this link
            joint = model.parent_joint(link.name)
            # A link on a moving joint needs mass, otherwise Gazebo drops it
            if joint is not None and joint.type != "fixed":
                result.findings.append(
                    Finding(WARN, link.name,
                            f"no <inertial> but attached with a {joint.type} joint "
                            "(physics engines ignore or reject massless moving links)")
                )
            # Nothing else to check for this link
            continue
        # --- all-zero <inertial> on a welded frame: harmless, only warn --------
        if is_empty_frame_inertial(model, link):
            result.findings.append(
                Finding(WARN, link.name,
                        "<inertial> is all zeros on a fixed frame link; it has no effect, "
                        "remove the <inertial> tag")
            )
            continue
        # --- link with <inertial> ----------------------------------------------
        mass = link.inertial.mass
        # The <mass> tag is missing
        if mass is None:
            result.findings.append(Finding(ERROR, link.name, "<inertial> has no <mass>"))
        # NaN or infinity
        elif not math.isfinite(mass):
            result.findings.append(Finding(ERROR, link.name, f"mass is {mass}"))
        # Zero or negative mass is physically impossible
        elif mass <= 0.0:
            result.findings.append(
                Finding(ERROR, link.name, f"mass is {mass} kg (must be > 0)")
            )
    # Hand the result back
    return result


def check_positive_definite(model):
    """The inertia matrix must be positive definite and obey the triangle rule."""
    # Result object for the report table
    result = CheckResult("inertia.positive_definite", "Inertia matrix is physically valid")
    # Look at every link that has an <inertial>
    for link in model.links():
        if link.inertial is None:
            continue
        # All-zero frame links are reported once, by the mass check
        if is_empty_frame_inertial(model, link):
            continue
        # The 3x3 inertia matrix
        inertia = link.inertial.inertia
        # The <inertia> tag is missing
        if inertia is None:
            result.findings.append(Finding(ERROR, link.name, "<inertial> has no <inertia>"))
            continue
        # NaN or infinity inside the matrix
        if not np.all(np.isfinite(inertia)):
            result.findings.append(Finding(ERROR, link.name, "inertia contains NaN or infinity"))
            continue
        # The three principal moments (eigenvalues), smallest first
        i1, i2, i3 = principal_moments(inertia)
        # Positive definite means: all eigenvalues are bigger than zero
        if i1 <= 0.0:
            result.findings.append(
                Finding(ERROR, link.name,
                        "inertia matrix is not positive definite "
                        f"(principal moments: {i1:.3g}, {i2:.3g}, {i3:.3g})")
            )
            continue
        # Triangle rule: the two small moments together must reach the big one.
        # A tiny tolerance avoids false alarms from rounding (thin plates).
        if i1 + i2 < i3 * (1.0 - 1e-6):
            result.findings.append(
                Finding(ERROR, link.name,
                        "inertia violates the triangle inequality, no real body can have it "
                        f"({i1:.3g} + {i2:.3g} < {i3:.3g})")
            )
    # Hand the result back
    return result


def check_inertia_plausible(model):
    """The inertia should fit to the mass and the size of the link.

    We use the "radius of gyration" k = sqrt(I / m).  It tells how far away
    from the centre the mass would sit if it were all at one distance.  It can
    never be bigger than the link itself, so a huge k means wrong units.
    """
    # Result object for the report table
    result = CheckResult("inertia.plausible", "Inertia fits mass and link size")
    # Look at every link that has an <inertial>
    for link in model.links():
        inertial = link.inertial
        # Skip links whose mass or inertia are already reported by other checks
        if inertial is None or inertial.inertia is None or not inertial.mass:
            continue
        if inertial.mass <= 0.0 or not np.all(np.isfinite(inertial.inertia)):
            continue
        # Biggest principal moment of inertia
        biggest = principal_moments(inertial.inertia)[2]
        # A negative value is already reported by the positive definite check
        if biggest <= 0.0:
            continue
        # Radius of gyration in metres
        gyration = math.sqrt(biggest / inertial.mass)
        # Corner points of the shape of the link
        points = link_points(model, link)
        # Without a shape there is nothing to compare with
        if len(points) == 0:
            continue
        # Centre of mass = translation part of the inertial origin (default 0)
        centre = np.zeros(3) if inertial.origin is None else inertial.origin[:3, 3]
        # Biggest distance from the centre of mass to any corner of the shape
        size = float(np.max(np.linalg.norm(points - centre, axis=1)))
        # A shape with zero size cannot be compared
        if size <= 0.0:
            continue
        # Inertia too big for this shape (typical: g*mm^2 instead of kg*m^2)
        if gyration > MAX_GYRATION_RATIO * size:
            result.findings.append(
                Finding(WARN, link.name,
                        f"inertia is too large for the shape: radius of gyration {gyration:.3g} m "
                        f"but the link only extends {size:.3g} m from its centre of mass "
                        "(wrong units or wrong mass?)")
            )
        # Inertia too small for this shape (typical: placeholder values like 1e-6)
        elif gyration < MIN_GYRATION_RATIO * size:
            result.findings.append(
                Finding(WARN, link.name,
                        f"inertia is too small for the shape: radius of gyration {gyration:.3g} m "
                        f"but the link extends {size:.3g} m from its centre of mass "
                        "(placeholder values?)")
            )
    # Hand the result back
    return result


def check_mass_ratio(model, extras=None):
    """Links connected by a joint should not have wildly different masses."""
    # Result object for the report table
    result = CheckResult("inertia.mass_ratio", "Realistic mass ratios between links")
    # Sum of all masses, reported as information
    total_mass = 0.0
    # Add up the mass of every link that has a valid mass
    for link in model.links():
        if link.inertial is not None and link.inertial.mass and link.inertial.mass > 0.0:
            total_mass += link.inertial.mass
    # Keep the number for the reports (extras is optional)
    if extras is not None:
        extras["total_mass"] = total_mass
    # Tell the user the total mass (a quick plausibility hint)
    result.findings.append(Finding(INFO, "", f"total robot mass: {total_mass:.3f} kg"))
    # Look at every joint
    for joint in model.joints():
        # The two links connected by the joint
        parent = model.get_link(joint.parent)
        child = model.get_link(joint.child)
        # Both links must exist and have an <inertial>
        if parent is None or child is None:
            continue
        if parent.inertial is None or child.inertial is None:
            continue
        # The two masses
        mass_a = parent.inertial.mass
        mass_b = child.inertial.mass
        # Skip invalid masses (reported by the mass check)
        if not mass_a or not mass_b or mass_a <= 0.0 or mass_b <= 0.0:
            continue
        # Ratio of the heavier to the lighter link
        ratio = max(mass_a, mass_b) / min(mass_a, mass_b)
        # Very large ratios make physics solvers unstable
        if ratio > MAX_MASS_RATIO:
            result.findings.append(
                Finding(WARN, joint.name,
                        f"mass ratio {ratio:.0f}:1 between '{joint.parent}' ({mass_a:g} kg) and "
                        f"'{joint.child}' ({mass_b:g} kg), simulators become unstable above "
                        f"{MAX_MASS_RATIO:.0f}:1")
            )
    # Hand the result back
    return result


def run_inertia_checks(model, extras=None):
    """Run all inertia checks and return a list of CheckResult objects."""
    return [
        check_mass(model),
        check_positive_definite(model),
        check_inertia_plausible(model),
        check_mass_ratio(model, extras),
    ]
