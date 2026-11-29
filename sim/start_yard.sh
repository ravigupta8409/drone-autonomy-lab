#!/usr/bin/env bash
# start_yard.sh - start Gazebo with the mapping yard, using PX4's Gazebo setup.
#
#   ~/drone/sim/start_yard.sh               # simulator + GUI
#   HEADLESS=1 ~/drone/sim/start_yard.sh    # no GUI (lighter on the laptop)
#
# Then attach PX4 to the drone that is already in the world:
#   cd ~/drone/PX4-Autopilot
#   PX4_GZ_STANDALONE=1 PX4_GZ_WORLD=mapping_yard PX4_SYS_AUTOSTART=4001 PX4_GZ_MODEL_NAME=x500_rgbd_0 \
#       ./build/px4_sitl_default/bin/px4
set -e
PX4_DIR="$HOME/drone/PX4-Autopilot"
SIM_DIR="$(cd "$(dirname "$0")" && pwd)"

# PX4's model/world/plugin paths, plus its server.config, which loads the
# physics, IMU, barometer, magnetometer, GPS and camera systems.
source "$PX4_DIR/build/px4_sitl_default/gz_env.sh"
export GZ_SIM_RESOURCE_PATH="$SIM_DIR/models:$SIM_DIR/worlds:$GZ_SIM_RESOURCE_PATH"

if [ -n "$HEADLESS" ]; then
	exec gz sim -r -s "$SIM_DIR/worlds/mapping_yard.sdf"
else
	exec gz sim -r "$SIM_DIR/worlds/mapping_yard.sdf"
fi
