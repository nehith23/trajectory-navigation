#!/bin/bash
# =============================================================================
# Helper script to run the trajectory_nav Docker container with GUI support.
#
# Forwards X11 display and GPU access for Gazebo visualization.
# =============================================================================

set -e

IMAGE_NAME="trajectory_nav"

# Allow X11 forwarding
xhost +local:docker 2>/dev/null || true

docker run -it --rm \
    --name trajectory_nav_sim \
    --env DISPLAY=$DISPLAY \
    --env QT_X11_NO_MITSHM=1 \
    --volume /tmp/.X11-unix:/tmp/.X11-unix:rw \
    --device /dev/dri:/dev/dri \
    --net=host \
    "$IMAGE_NAME" \
    "$@"
