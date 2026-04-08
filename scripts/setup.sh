#!/usr/bin/env bash
#
# setup.sh
#
# Prepares the workspace so fanuc_pilz can run:
#   1. Installs the Pilz industrial motion planner ROS 2 package
#   2. Copies the required Pilz config files into fanuc_moveit_config
#
# Usage:
#   bash src/fanuc_pilz/scripts/setup.sh

set -e

SCRIPT_DIR="$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)"
CONFIG_DIR="$SCRIPT_DIR/../config"

# --- 1. Install the Pilz planner apt package ---
echo "Installing ros-humble-pilz-industrial-motion-planner..."
sudo apt install -y ros-humble-pilz-industrial-motion-planner

# --- 2. Locate fanuc_moveit_config in the workspace ---
# Walk up from this script to find the workspace src directory
WS_SRC="$SCRIPT_DIR"
while [ "$WS_SRC" != "/" ]; do
    if [ -d "$WS_SRC/fanuc_driver/fanuc_moveit_config/config" ]; then
        break
    fi
    WS_SRC="$(dirname "$WS_SRC")"
done

MOVEIT_CONFIG_DIR="$WS_SRC/fanuc_driver/fanuc_moveit_config/config"

if [ ! -d "$MOVEIT_CONFIG_DIR" ]; then
    echo "ERROR: Could not find fanuc_driver/fanuc_moveit_config/config in the workspace."
    echo "Make sure fanuc_driver is cloned into your workspace src/ directory."
    exit 1
fi

echo "Found fanuc_moveit_config at: $MOVEIT_CONFIG_DIR"

# --- 3. Copy Pilz config files ---
for yaml in pilz_industrial_motion_planner_planning.yaml pilz_cartesian_limits.yaml; do
    if [ -f "$MOVEIT_CONFIG_DIR/$yaml" ]; then
        echo "  $yaml already exists, skipping."
    else
        cp "$CONFIG_DIR/$yaml" "$MOVEIT_CONFIG_DIR/$yaml"
        echo "  Copied $yaml"
    fi
done

echo ""
echo "Setup complete. Now rebuild the affected packages:"
echo "  cd <your_workspace>"
echo "  colcon build --packages-select fanuc_moveit_config fanuc_pilz"
echo "  source install/setup.bash"
