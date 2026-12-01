#!/bin/bash
# Install the LUCID (Arena) camera driver for ROS 2 Jazzy / Ubuntu 24.04.
#
# Usage:
#   ./install-lucid-jazzy.sh [path/to/ArenaSDK_<ver>_Linux_x64.tar.gz]
#
# Steps:
#   1. ArenaSDK (proprietary, login required): download the "Arena SDK - x64
#      Ubuntu 22.04/24.04" tarball from https://thinklucid.com/downloads-hub/
#      and pass it as the first argument. It is extracted to ~/ and LUCID's own
#      Arena_SDK_*.conf script registers it in /etc/ld.so.conf.d/Arena_SDK.conf
#      (needs sudo). The driver's CMake finds the SDK through that file.
#      Skipped if the SDK is already registered.
#   2. Clones the Mcity driver fork (PTP + scheduled action-command sync, needed
#      by lucid-drivers-sync-trigger.sh) to ~/arena_camera_ros2.
#   3. rosdep + colcon build in ~/arena_camera_ros2/ros2_ws. This is a separate
#      workspace from ~/ros_ws because the repo root ships a COLCON_IGNORE.
#   4. Adds the workspace's setup.bash to ~/.bashrc.
set -e

ROS_DISTRO_NAME=jazzy
DRIVER_REPO=https://github.com/vincebel7/arena_camera_ros2.git
DRIVER_DIR=~/arena_camera_ros2
SDK_CONF=/etc/ld.so.conf.d/Arena_SDK.conf

# --- 1. ArenaSDK -------------------------------------------------------------
if [ -f "$SDK_CONF" ]; then
  echo "ArenaSDK already registered: $(head -n 1 $SDK_CONF)"
else
  SDK_TARBALL="$1"
  if [ -z "$SDK_TARBALL" ] || [ ! -f "$SDK_TARBALL" ]; then
    echo "ArenaSDK is not installed ($SDK_CONF missing)."
    echo "Download the x64 Linux ArenaSDK tarball from https://thinklucid.com/downloads-hub/"
    echo "then run: $0 /path/to/ArenaSDK_<ver>_Linux_x64.tar.gz"
    exit 1
  fi
  # The tarball also holds a top-level README, so locate the SDK directory by
  # its Arena_SDK_*.conf script rather than by the first entry.
  SDK_SCRIPT_REL=$(tar -tzf "$SDK_TARBALL" | grep -m 1 -E '^[^/]+/Arena_SDK[^/]*\.conf$' || true)
  if [ -z "$SDK_SCRIPT_REL" ]; then
    echo "No <dir>/Arena_SDK*.conf found in $SDK_TARBALL; is this the x64 Linux ArenaSDK?"
    exit 1
  fi
  SDK_DIR=~/$(dirname "$SDK_SCRIPT_REL")
  tar -xzf "$SDK_TARBALL" -C ~ "$(dirname "$SDK_SCRIPT_REL")"
  echo "Registering ArenaSDK in $SDK_DIR (sudo)"
  (cd "$SDK_DIR" && sudo sh "$(basename "$SDK_SCRIPT_REL")")
fi

# --- 2. Driver source -----------------------------------------------------------
if [ ! -d "$DRIVER_DIR" ]; then
  git clone "$DRIVER_REPO" "$DRIVER_DIR"
fi

# --- 3. Build ---------------------------------------------------------------------
source /opt/ros/$ROS_DISTRO_NAME/setup.bash
cd "$DRIVER_DIR/ros2_ws"
rosdep update --rosdistro=$ROS_DISTRO_NAME
rosdep install --from-paths src --ignore-src -r -y --rosdistro=$ROS_DISTRO_NAME
colcon build --symlink-install

# --- 4. Shell environment -------------------------------------------------------
SETUP_LINE="source $DRIVER_DIR/ros2_ws/install/setup.bash"
if ! grep -qxF "$SETUP_LINE" ~/.bashrc; then
  echo "$SETUP_LINE" >> ~/.bashrc
  echo "Added to ~/.bashrc: $SETUP_LINE"
fi

echo
echo "Done. Open a new terminal, then verify with:"
echo "  ros2 pkg executables arena_camera_node"
echo "  ./test-driver.sh   (single camera)"
