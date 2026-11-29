#!/usr/bin/env bash
# deploy.sh - "flash" the companion: copy the built workspace into the image and rebuild it.
# Run after every `colcon build` you want on the companion.
set -e
cd "$(dirname "$0")"
# --copy-links: works even if the workspace was built with --symlink-install
rsync -a --delete --copy-links "$HOME/drone/ros2_px4_ws/install/" install/
docker compose build
echo "Image ready. Start it with:  docker compose up -d   (or MISSION=true docker compose up -d)"
