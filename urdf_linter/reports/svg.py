"""Draws the reach envelope of a robot as an SVG picture.

The picture has two panels:
  left  : side view, a vertical cut through the workspace (x-z plane)
  right : top view, a horizontal cut through the workspace (x-y plane)
Both cuts go through the middle of the sampled workspace.

Grey dots are all sampled tip positions projected onto the plane.  Blue dots
are the samples that lie close to the cutting plane, so they show the real
cross-section.  The black stick figure is the robot at its home pose.
"""

# matplotlib draws the picture; "Agg" works without a screen (needed in CI)
import matplotlib

matplotlib.use("Agg")
# pyplot is the drawing interface of matplotlib
import matplotlib.pyplot as plt
# numpy for selecting points
import numpy as np

# Colours (tested for colour-blind safety, on a white background)
COLOR_ALL = "#c2c2c2"      # all samples: light grey, stays in the background
COLOR_SLICE = "#257de0"    # samples in the cross-section: blue
COLOR_TIP = "#f47230"      # tip of the robot at home: orange
COLOR_TEXT = "#191919"     # main text and the robot stick figure
COLOR_MUTED = "#666666"    # axis labels and tick numbers
COLOR_GRID = "#e7e7e7"     # thin grid lines

# Samples closer to the cutting plane than this fraction of the reach are
# counted as "inside the cross-section"
SLICE_FRACTION = 0.08

# Fixed text so the same input always gives exactly the same SVG file
plt.rcParams["svg.hashsalt"] = "urdf-linter"
# Keep text as text in the SVG (smaller files, searchable labels)
plt.rcParams["svg.fonttype"] = "none"


def draw_panel(axis, reach, horizontal, vertical, across, title):
    """Draw one view.  horizontal / vertical / across are 0, 1, 2 for x, y, z."""
    # Names of the three coordinate axes
    names = "xyz"
    # All sampled tip positions
    points = reach["points"]
    # Thickness of the slice around the cutting plane
    thickness = max(SLICE_FRACTION * reach["max_reach"], 1e-6)
    # The cutting plane goes through the middle of the workspace
    middle = 0.5 * (reach["bounds_min"][across] + reach["bounds_max"][across])
    # True for samples that lie inside the slice
    in_slice = np.abs(points[:, across] - middle) < thickness
    # Grey dots: every sample, projected onto the plane of this view
    # (rasterized=True stores the dots as one small image inside the SVG,
    # thousands of separate circles would make the file very big)
    axis.scatter(points[:, horizontal], points[:, vertical], s=3, color=COLOR_ALL,
                 linewidths=0, rasterized=True, label="all sampled tip positions (projected)")
    # Blue dots: only the samples inside the slice
    axis.scatter(points[in_slice, horizontal], points[in_slice, vertical], s=7,
                 color=COLOR_SLICE, linewidths=0, rasterized=True,
                 label="cross-section (tip positions inside the slice)")
    # Stick figure: one black line per joint, from parent link to child link
    for index, (start, end) in enumerate(reach["segments"]):
        axis.plot([start[horizontal], end[horizontal]], [start[vertical], end[vertical]],
                  color=COLOR_TEXT, linewidth=2, marker="o", markersize=4,
                  label="robot at home pose" if index == 0 else None)
    # Orange marker at the position of the tip link at the home pose
    tip = reach["tip_home"]
    if tip is not None:
        axis.plot([tip[horizontal]], [tip[vertical]], marker="o", markersize=9,
                  color=COLOR_TIP, markeredgecolor="white", markeredgewidth=2,
                  linestyle="none", label=f"tip '{reach['tip']}' at home")
    # Same scale on both axes, otherwise circles look like eggs
    axis.set_aspect("equal", adjustable="datalim")
    # Titles and axis labels
    # The title also says where the slice is and how thick it is
    axis.set_title(
        f"{title}, slice at {names[across]} = {middle:.2f} ± {thickness:.2f} m",
        color=COLOR_TEXT, fontsize=11, loc="left",
    )
    axis.set_xlabel(f"{names[horizontal]} (m)", color=COLOR_MUTED)
    axis.set_ylabel(f"{names[vertical]} (m)", color=COLOR_MUTED)
    # Thin grid behind the data
    axis.grid(True, color=COLOR_GRID, linewidth=0.8)
    axis.set_axisbelow(True)
    # Quiet tick numbers and no box around the plot
    axis.tick_params(colors=COLOR_MUTED, length=0)
    for spine in axis.spines.values():
        spine.set_visible(False)


def write_reach_svg(report, path):
    """Write the reach picture of one file.  Returns False if there is no data."""
    # The kinematic checks store their data under "reach"
    reach = report.extras.get("reach")
    # No data (broken tree or no joints): nothing to draw
    if not reach:
        return False
    # One figure with two panels next to each other, white background
    figure, (left, right) = plt.subplots(1, 2, figsize=(11, 5.2), facecolor="white")
    # Left: side view (x horizontal, z vertical, cut at y = 0)
    draw_panel(left, reach, 0, 2, 1, "Side view (x-z)")
    # Right: top view (x horizontal, y vertical, cut at z = middle of the robot)
    draw_panel(right, reach, 0, 1, 2, "Top view (x-y)")
    # Headline above both panels with the key numbers
    figure.suptitle(
        f"Reach envelope of '{report.robot_name}'  ·  max reach {reach['max_reach']:.2f} m  ·  "
        f"{len(reach['points'])} random poses  ·  {reach['dof']} joints",
        color=COLOR_TEXT, fontsize=12, x=0.02, ha="left",
    )
    # One shared legend below the panels (the labels are the same in both),
    handles, labels = left.get_legend_handles_labels()
    legend = figure.legend(handles, labels, loc="lower left", ncol=2, frameon=False,
                           fontsize=9, labelcolor=COLOR_TEXT, bbox_to_anchor=(0.02, 0.0))
    # The dots are tiny in the plot, draw them bigger inside the legend.
    # (the attribute was renamed in newer matplotlib versions, so try both)
    legend_handles = getattr(legend, "legend_handles", None) or legend.legendHandles
    for handle in legend_handles[:2]:
        handle.set_sizes([28])
    # Leave room for the headline (top) and the legend (bottom)
    figure.tight_layout(rect=(0, 0.1, 1, 0.94))
    # Date=None keeps the file identical between runs (no timestamp inside)
    # dpi sets the sharpness of the embedded dot images
    figure.savefig(path, format="svg", dpi=150, metadata={"Date": None})
    # Free the memory of the figure
    plt.close(figure)
    # Tell the caller that a picture was written
    return True
