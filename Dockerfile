# ---------------------------------------------------------------------------
# Docker image for the URDF / Xacro sanity linter.
#
# Build:   docker build -t urdf-linter .
# Test:    docker run --rm urdf-linter python -m pytest
# Lint:    docker run --rm -v "$PWD:/work" urdf-linter urdf-lint /work --target mujoco gazebo
#
# Everything in here is free and open source.
# ---------------------------------------------------------------------------

# Official ROS 2 Jazzy image (Ubuntu 24.04).  "ros-core" is the smallest one.
# It is a build argument, so the same image can be downloaded from another
# registry when Docker Hub is busy:
#   docker build --build-arg BASE_IMAGE=public.ecr.aws/docker/library/ros:jazzy-ros-core .
ARG BASE_IMAGE=ros:jazzy-ros-core
FROM ${BASE_IMAGE}

# Do not ask questions during "apt-get install"
ENV DEBIAN_FRONTEND=noninteractive

# Install system packages:
#   python3-pip / python3-venv : to install Python libraries
#   ros-jazzy-xacro            : the xacro tool with ROS support ($(find pkg))
#   ros-jazzy-gz-tools-vendor  : the "gz" command of Gazebo
#   ros-jazzy-sdformat-vendor  : "gz sdf", Gazebo's own URDF -> SDF converter
#                                and validator (about 60 MB).  The simulator
#                                itself (gz sim) would add 1.5 GB, so it is
#                                left out; that one live check shows SKIP here.
#   git                        : scripts/fetch_robots.py downloads robots with it
#   libgl1 / libglib2.0-0      : small system libraries some mesh loaders need
# Acquire::Retries=3 repeats a download that failed (flaky network).
# The last line deletes the apt cache to keep the image small.
RUN apt-get -o Acquire::Retries=3 update \
    && apt-get -o Acquire::Retries=3 install -y --no-install-recommends \
        python3-pip python3-venv ros-jazzy-xacro \
        ros-jazzy-gz-tools-vendor ros-jazzy-sdformat-vendor git \
        libgl1 libglib2.0-0 \
    && rm -rf /var/lib/apt/lists/*

# Ubuntu 24.04 does not allow "pip install" into the system Python, so we
# create a virtual environment.  --system-site-packages lets it also see
# the Python packages that apt installed.
RUN python3 -m venv --system-site-packages /opt/venv

# Put the virtual environment first on the PATH, so "python" and "urdf-lint"
# are found without typing the full path
ENV PATH="/opt/venv/bin:${PATH}"

# Tell matplotlib to draw without a screen and where it may store its cache
# (the folder must be writable for every user, CI runs as a non-root user)
ENV MPLBACKEND=Agg \
    MPLCONFIGDIR=/tmp/matplotlib

# Copy the project into the image
COPY . /opt/urdf-linter

# Install the linter, its test tools (dev) and MuJoCo (sim) into the virtual
# environment.  pycollada lets trimesh read .dae mesh files, which many robots use.
RUN pip install --no-cache-dir "/opt/urdf-linter[dev,sim]" pycollada

# The dashboard listens on this port (see "Dashboard in Docker" in the README)
EXPOSE 8765

# Start in the project folder, so "python -m pytest" finds the tests
WORKDIR /opt/urdf-linter

# The ROS image already has an entrypoint that loads the ROS environment
# before every command.  Without arguments the container lints the examples.
CMD ["urdf-lint", "examples/good_arm.urdf", "examples/two_link.urdf.xacro"]
