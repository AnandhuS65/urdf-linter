#!/usr/bin/env bash
# ---------------------------------------------------------------------------
# Runs a command inside the urdf-linter Docker image, with the current folder
# mounted at /work.  Used by the CI workflow and handy on your own machine.
#
#   docker build -t urdf-linter .
#   scripts/in-docker.sh python -m pytest
#   scripts/in-docker.sh urdf-lint examples
# ---------------------------------------------------------------------------

# Stop at the first error, at unset variables and at errors inside pipes
set -euo pipefail

# Name of the Docker image (CI sets IMAGE, the default is "urdf-linter")
IMAGE="${IMAGE:-urdf-linter}"

# --rm                : delete the container when the command has finished
# --user              : run as the current user, so files written into the
#                       mounted folder are not owned by root
# -e HOME=/tmp        : that user has no home folder inside the container
# -v "$PWD:/work"     : make the current folder visible inside the container
# -w /work            : start the command in that folder
# "$@"                : the command given to this script
exec docker run --rm \
    --user "$(id -u):$(id -g)" \
    -e HOME=/tmp \
    -v "$PWD:/work" \
    -w /work \
    "$IMAGE" "$@"
