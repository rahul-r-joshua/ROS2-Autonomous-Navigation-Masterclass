#!/usr/bin/env bash
# ==============================================================================
# 01. Install System, ROS 2, and Python Dependencies for Workshop 3
# ------------------------------------------------------------------------------
# Author & Maintainer: Rahul Ramasamy
# GitHub: https://github.com/rahul-r-joshua
# Portfolio: https://rahul-r-joshua.github.io/portfolio/
# LinkedIn: https://www.linkedin.com/in/rahul-ramasamy-in/
# Email: rahul.r.joshua123@gmail.com
#
# Workshop Edition for ROS 2 Mobile Robotics Workshop.
# ==============================================================================

set -uo pipefail

CHECK_ONLY=0
if [ "${1:-}" = "--check" ]; then
  CHECK_ONLY=1
fi

APT_UPDATED=0
APT_UPDATE_FAILED=0
run_apt_update() {
  if [ "$APT_UPDATED" -eq 1 ]; then
    return
  fi
  APT_UPDATED=1
  if ! sudo apt-get update; then
    APT_UPDATE_FAILED=1
    echo ""
    echo "[WARNING] 'sudo apt-get update' reported repository errors (continuing with available package indexes)."
    echo "          If you see a 404 for 'packages.ros.org/ros/ubuntu' (an old ROS 1 repo),"
    echo "          remove or disable that ROS 1 entry in /etc/apt/sources.list* and re-run."
    echo ""
  fi
}

[ "$CHECK_ONLY" -eq 0 ] && echo "=========================================================="
[ "$CHECK_ONLY" -eq 0 ] && echo "Installing Dependencies for ROS 2 Autonomous Navigation WS"
[ "$CHECK_ONLY" -eq 0 ] && echo "=========================================================="

# Check base ROS 2 Humble installation cleanly
if [ ! -f /opt/ros/humble/setup.bash ]; then
  echo "[ERROR] /opt/ros/humble/setup.bash not found."
  echo "        Install ROS 2 Humble first: https://docs.ros.org/en/humble/Installation/Ubuntu-Install-Debians.html"
  exit 1
fi

REQUIRED_APT_PACKAGES=(
  build-essential
  cmake
  curl
  git
  psmisc
  python3-pip
  python3-numpy
  python3-scipy
  python3-yaml
  python3-colcon-common-extensions
  python3-rosdep
  ros-humble-desktop
  ros-humble-ros2cli-common-extensions
  ros-humble-gazebo-ros-pkgs
  ros-humble-ros-gz-sim
  ros-humble-ros-gz-bridge
  ros-humble-ros2-control
  ros-humble-ros2-controllers
  ros-humble-gazebo-ros2-control
  ros-humble-ign-ros2-control
  ros-humble-gz-ros2-control
  ros-humble-xacro
  ros-humble-robot-state-publisher
  ros-humble-joint-state-publisher
  ros-humble-joint-state-publisher-gui
  ros-humble-urdfdom
  ros-humble-twist-mux
  ros-humble-joy
  ros-humble-teleop-twist-joy
  ros-humble-teleop-twist-keyboard
  ros-humble-navigation2
  ros-humble-nav2-bringup
  ros-humble-nav2-simple-commander
  ros-humble-nav2-map-server
  ros-humble-nav2-amcl
  ros-humble-nav2-controller
  ros-humble-nav2-planner
  ros-humble-nav2-behaviors
  ros-humble-nav2-bt-navigator
  ros-humble-nav2-lifecycle-manager
  ros-humble-nav2-rviz-plugins
  ros-humble-slam-toolbox
  ros-humble-robot-localization
  ros-humble-behaviortree-cpp-v3
  ros-humble-tf2-tools
  ros-humble-tf-transformations
  ros-humble-rmw-cyclonedds-cpp
)

# Optional real-hardware packages (installed when missing, non-blocking for --check builds)
OPTIONAL_HARDWARE_APT=(
  ros-humble-rplidar-ros
)

MISSING_APT=()
for pkg in "${REQUIRED_APT_PACKAGES[@]}"; do
  if dpkg -s "$pkg" &>/dev/null; then
    [ "$CHECK_ONLY" -eq 0 ] && echo "  [OK] $pkg"
  else
    echo "  [MISSING] $pkg"
    MISSING_APT+=("$pkg")
  fi
done

MISSING_PY_PKGS=()
if ! python3 -c "import transforms3d" &>/dev/null; then
  MISSING_PY_PKGS+=("transforms3d")
  echo "  [MISSING] python3 package: transforms3d"
elif [ "$CHECK_ONLY" -eq 0 ]; then
  echo "  [OK] python3 package: transforms3d"
fi
if ! python3 -c "import serial" &>/dev/null; then
  MISSING_PY_PKGS+=("pyserial")
  echo "  [MISSING] python3 package: pyserial"
elif [ "$CHECK_ONLY" -eq 0 ]; then
  echo "  [OK] python3 package: pyserial"
fi

if [ "$CHECK_ONLY" -eq 1 ]; then
  if [ ${#MISSING_APT[@]} -ne 0 ] || [ ${#MISSING_PY_PKGS[@]} -ne 0 ]; then
    exit 1
  fi
  exit 0
fi

FAILED_APT=()
if [ ${#MISSING_APT[@]} -ne 0 ]; then
  run_apt_update
  echo "Installing ${#MISSING_APT[@]} missing apt package(s)..."
  if ! sudo apt-get install -y "${MISSING_APT[@]}"; then
    echo ""
    echo "[WARNING] Bulk apt install encountered an error. Retrying each missing package individually..."
    for pkg in "${MISSING_APT[@]}"; do
      if dpkg -s "$pkg" &>/dev/null; then
        echo "  [OK] $pkg (already installed)"
      elif sudo apt-get install -y "$pkg"; then
        echo "  [INSTALLED] $pkg"
      else
        echo "  [FAILED] $pkg"
        FAILED_APT+=("$pkg")
      fi
    done
  fi
fi

# Upgrade existing TF2, RViz2, and message_filters packages to latest Humble patch
# (prevents older ros-humble-tf2 BufferCore::addTransformableRequest deadlocks)
APT_UPGRADE_WARN=0
run_apt_update
echo "Upgrading existing ROS 2 TF2, RViz2, and message_filters packages..."
if ! sudo apt-get install -y --only-upgrade \
  'ros-humble-tf2*' 'ros-humble-rviz*' ros-humble-message-filters; then
  APT_UPGRADE_WARN=1
  echo "[WARNING] Package upgrade check for TF2/RViz2/message_filters reported an error (continuing)."
  echo "          Retry manually: sudo apt-get update && sudo apt-get install -y --only-upgrade 'ros-humble-tf2*' 'ros-humble-rviz*' ros-humble-message-filters"
fi

# Install optional hardware sensor driver packages when available (non-fatal)
for opt_pkg in "${OPTIONAL_HARDWARE_APT[@]}"; do
  if dpkg -s "$opt_pkg" &>/dev/null; then
    echo "  [OK] $opt_pkg (optional hardware)"
  else
    run_apt_update
    echo "Installing optional hardware package: $opt_pkg..."
    sudo apt-get install -y "$opt_pkg" || echo "  [WARNING] Optional package '$opt_pkg' unavailable (only needed for physical RPLiDAR hardware)."
  fi
done

FAILED_PY=()
if [ ${#MISSING_PY_PKGS[@]} -ne 0 ]; then
  echo "Installing missing Python package(s): ${MISSING_PY_PKGS[*]}..."
  for py_pkg in "${MISSING_PY_PKGS[@]}"; do
    if ! pip3 install --no-input "$py_pkg"; then
      echo "  [FAILED] pip3 package: $py_pkg"
      FAILED_PY+=("$py_pkg")
    fi
  done
fi

# Initialize and update rosdep if needed (non-fatal if offline or already configured)
ROSDEP_WARN=0
if [ ! -f /etc/ros/rosdep/sources.list.d/20-default.list ]; then
  if ! sudo rosdep init; then
    ROSDEP_WARN=1
    echo "[WARNING] 'sudo rosdep init' failed (continuing)."
  fi
fi
if ! rosdep update; then
  ROSDEP_WARN=1
  echo "[WARNING] 'rosdep update' failed (check network/DNS if you need rosdep later)."
fi

if [ ${#FAILED_APT[@]} -ne 0 ] || [ ${#FAILED_PY[@]} -ne 0 ]; then
  echo ""
  echo "=========================================================="
  echo "[ERROR] Some dependencies could not be installed automatically:"
  for pkg in "${FAILED_APT[@]}"; do
    echo "  - apt package: $pkg"
  done
  for py_pkg in "${FAILED_PY[@]}"; do
    echo "  - pip package: $py_pkg"
  done
  if [ "$APT_UPDATE_FAILED" -eq 1 ]; then
    echo "Note: 'sudo apt-get update' also had errors; check /etc/apt/sources.list* (e.g., stale ROS 1 repo) and retry."
  fi
  echo "You can retry manually with:"
  if [ ${#FAILED_APT[@]} -ne 0 ]; then
    echo "  sudo apt-get update && sudo apt-get install -y ${FAILED_APT[*]}"
  fi
  if [ ${#FAILED_PY[@]} -ne 0 ]; then
    echo "  pip3 install ${FAILED_PY[*]}"
  fi
  echo "=========================================================="
  exit 1
fi

if [ "$ROSDEP_WARN" -eq 1 ] || [ "$APT_UPDATE_FAILED" -eq 1 ] || [ "$APT_UPGRADE_WARN" -eq 1 ]; then
  echo "✅ Required packages are installed (with non-fatal warnings above)."
else
  echo "✅ All dependencies installed successfully!"
fi
