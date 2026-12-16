#!/usr/bin/env python3
"""Downloads real industrial robot descriptions for testing.

The files belong to other open source projects, so they are NOT stored in
this repository.  This script downloads fixed versions into the folder
"third_party/" (which git ignores) and prepares one plain URDF per robot in
"third_party/robots/".

Run it once:
    ~/ros_venv/bin/python scripts/fetch_robots.py

Robots (all fixed-base arms with 6 or 7 joints):
    ur3e, ur5e, ur10e   Universal Robots        (BSD-3-Clause)
    fanuc_m710ic        Fanuc M-710iC/70        (BSD-3-Clause)
    iiwa7               KUKA LBR iiwa 7 R800    (MIT)
"""

# os is used for folders and paths
import os
# shutil copies files
import shutil
# subprocess runs the "git" program
import subprocess
# sys gives access to the exit function
import sys

# Folder of the repository (one level above this script)
REPO_DIR = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))
# Everything is downloaded into this folder
THIRD_PARTY = os.path.join(REPO_DIR, "third_party")
# The ready-to-use URDF files end up here
ROBOTS_DIR = os.path.join(THIRD_PARTY, "robots")
# A small fake ROS "install" folder, so xacro can resolve $(find package)
INSTALL_DIR = os.path.join(THIRD_PARTY, "install")

# The git repositories to download: folder name -> (address, exact commit).
# A fixed commit means everybody tests against exactly the same files.
REPOSITORIES = {
    "ur_description": (
        "https://github.com/UniversalRobots/Universal_Robots_ROS2_Description.git",
        "22f055da2fa7e2158254426107d1f257fd56aebb",
    ),
    "fanuc_m710ic_description": (
        "https://github.com/robot-descriptions/fanuc_m710ic_description.git",
        "d12af44559cd7e46f7afd513237f159f82f8402e",
    ),
    "differentiable-robot-model": (
        "https://github.com/facebookresearch/differentiable-robot-model",
        "d7bd1b3b8ef1d6dabe9b68474a622185c510e112",
    ),
}

# Universal Robots models that are built from one shared xacro file
UR_MODELS = ("ur3e", "ur5e", "ur10e")

# Robots that already come as a plain URDF: name -> path inside third_party
PLAIN_URDFS = {
    "fanuc_m710ic": "fanuc_m710ic_description/urdf/m710ic70.urdf",
    "iiwa7": "differentiable-robot-model/diff_robot_data/kuka_iiwa/urdf/iiwa7.urdf",
}


def run_git(arguments, folder):
    """Run one git command inside a folder and stop the script if it fails."""
    # check=True raises an error when git returns a failure code
    subprocess.run(["git"] + arguments, cwd=folder, check=True)


def download_repository(name, address, commit):
    """Download exactly one commit of a repository into third_party/<name>."""
    # Target folder of this repository
    folder = os.path.join(THIRD_PARTY, name)
    # Already downloaded: nothing to do
    if os.path.isdir(os.path.join(folder, ".git")):
        print(f"{name}: already downloaded")
        return
    print(f"{name}: downloading ...")
    # Create the folder and an empty git repository inside it
    os.makedirs(folder, exist_ok=True)
    run_git(["init", "--quiet"], folder)
    # Tell git where the files come from
    run_git(["remote", "add", "origin", address], folder)
    # Download only the one commit we want (--depth 1 skips the history)
    run_git(["fetch", "--quiet", "--depth", "1", "origin", commit], folder)
    # Put the files of that commit into the folder
    run_git(["checkout", "--quiet", "FETCH_HEAD"], folder)


def register_package(name):
    """Make a downloaded folder findable as a ROS package for xacro.

    ROS looks for packages in <install>/share/<name> and expects an empty
    marker file in <install>/share/ament_index/resource_index/packages/.
    """
    # Folder that holds the marker files
    index = os.path.join(INSTALL_DIR, "share", "ament_index", "resource_index", "packages")
    os.makedirs(index, exist_ok=True)
    # Create the empty marker file
    open(os.path.join(index, name), "w").close()
    # Link <install>/share/<name> to the downloaded folder
    link = os.path.join(INSTALL_DIR, "share", name)
    if not os.path.islink(link):
        os.symlink(os.path.join(THIRD_PARTY, name), link)


def expand_ur_models():
    """Turn the Universal Robots xacro file into one URDF per model."""
    # Tell ROS about our small install folder (in front of existing ones)
    old_path = os.environ.get("AMENT_PREFIX_PATH", "")
    os.environ["AMENT_PREFIX_PATH"] = INSTALL_DIR + (os.pathsep + old_path if old_path else "")
    # Import xacro here, so the download part works without it
    import xacro

    # The one xacro file all UR models share
    xacro_file = os.path.join(THIRD_PARTY, "ur_description", "urdf", "ur.urdf.xacro")
    for model in UR_MODELS:
        # mappings are the xacro arguments: which model, and its name
        document = xacro.process_file(xacro_file, mappings={"ur_type": model, "name": model})
        # Write the expanded URDF
        target = os.path.join(ROBOTS_DIR, f"{model}.urdf")
        with open(target, "w", encoding="utf-8") as handle:
            handle.write(document.toprettyxml(indent="  "))
        print(f"{model}: wrote {os.path.relpath(target, REPO_DIR)}")


def main():
    """Download everything and prepare the URDF files."""
    # Create the folders
    os.makedirs(ROBOTS_DIR, exist_ok=True)
    # Download the repositories
    for name, (address, commit) in REPOSITORIES.items():
        download_repository(name, address, commit)
    # The UR xacro file uses $(find ur_description)
    register_package("ur_description")
    # Build ur3e.urdf, ur5e.urdf and ur10e.urdf
    expand_ur_models()
    # Copy the robots that are already plain URDF files.
    # They stay next to their meshes, we only write a small text file that
    # says where they are, so tests can find all robots in one place.
    for name, relative_path in PLAIN_URDFS.items():
        source = os.path.join(THIRD_PARTY, relative_path)
        if not os.path.isfile(source):
            print(f"{name}: expected file is missing: {relative_path}")
            return 1
        print(f"{name}: found {os.path.relpath(source, REPO_DIR)}")
    print("Done.")
    return 0


# Run main() when the script is started directly
if __name__ == "__main__":
    sys.exit(main())
