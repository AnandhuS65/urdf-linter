"""One entry point for the exports of both simulators.

Used by the command line (--export-dir) and by the dashboard.
"""

# Text file that explains what the converter changed
from urdf_linter.targets.common import conversion_notes


class ExportError(Exception):
    """Raised when a converted file cannot be produced."""


def export_target(report, target, zip_path):
    """Write the converted model of one simulator into zip_path.

    report is the FileReport of a finished check (it holds the loaded robot).
    The file is made by the simulator's own converter; no value is changed.
    """
    # The robot is only there when the file could be loaded
    model = report.extras.get("model")
    if model is None:
        raise ExportError("the robot file could not be loaded, there is nothing to export")
    # The notes list what the checks of this simulator found
    notes = conversion_notes(report, target)
    # The target modules are imported late, so MuJoCo stays optional
    if target == "mujoco":
        from urdf_linter.targets import mujoco_target as module

        export = module.export_mjcf
    elif target == "gazebo":
        from urdf_linter.targets import gazebo_target as module

        export = module.export_sdf
    else:
        raise ExportError(f"unknown target '{target}'")
    # Turn the error of the target into our common error type
    try:
        return export(model, zip_path, notes)
    except module.TargetError as error:
        raise ExportError(str(error)) from error
