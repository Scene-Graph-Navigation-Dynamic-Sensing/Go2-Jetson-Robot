#!/usr/bin/env bash
# One-time setup on the Jetson. Needs internet. Safe to run again: finished steps are skipped.
#   ./setup.sh               everything
#   ./setup.sh --skip-zed    keep the installed ZED SDK
#   ./setup.sh --reinstall-zed
# ZED_SDK_VERSION=5.6 ./setup.sh   picks another ZED SDK version (default 5.6).
set -eo pipefail
repo="$(cd "$(dirname "$0")" && pwd)"
skip_zed=0; reinstall_zed=0
for a in "$@"; do
  case "$a" in
    --skip-zed) skip_zed=1 ;;
    --reinstall-zed) reinstall_zed=1 ;;
    *) echo "Unknown option $a"; exit 1 ;;
  esac
done
step() { printf '\n== %s\n' "$*"; }
die() { printf '\nSetup stopped: %s\n' "$*" >&2; exit 1; }

step "Checking the Jetson"
[[ -f /etc/nv_tegra_release ]] || die "this is not a Jetson (/etc/nv_tegra_release missing)."
. /etc/os-release
case "$VERSION_ID" in
  22.04) distro=humble ;;   # JetPack 6
  24.04) distro=jazzy ;;    # JetPack 7
  *) die "needs Ubuntu 22.04 (JetPack 6) or 24.04 (JetPack 7). Found $PRETTY_NAME." ;;
esac
l4t_major=$(sed -nE 's/^# R([0-9]+) .*/\1/p' /etc/nv_tegra_release)
l4t_rev=$(sed -nE 's/.*REVISION: ([0-9]+)\..*/\1/p' /etc/nv_tegra_release)
l4t="${l4t_major}.${l4t_rev}"
echo "L4T $l4t, $PRETTY_NAME, $(uname -m), ROS 2 $distro"

step "ROS 2 $distro"
if [[ ! -d /opt/ros/$distro ]]; then
  sudo apt-get update
  sudo apt-get install -y software-properties-common curl
  sudo add-apt-repository -y universe
  sudo curl -sSL https://raw.githubusercontent.com/ros/rosdistro/master/ros.key \
    -o /usr/share/keyrings/ros-archive-keyring.gpg
  echo "deb [arch=$(dpkg --print-architecture) signed-by=/usr/share/keyrings/ros-archive-keyring.gpg] http://packages.ros.org/ros2/ubuntu $UBUNTU_CODENAME main" |
    sudo tee /etc/apt/sources.list.d/ros2.list >/dev/null
  sudo apt-get update
  sudo apt-get install -y ros-$distro-ros-base
else
  echo "already installed"
fi

step "Packages"
sudo apt-get update
sudo apt-get install -y --no-install-recommends \
  python3-colcon-common-extensions python3-rosdep python3-vcstool python3-pip python3-venv \
  git rsync zstd \
  ros-$distro-navigation2 ros-$distro-slam-toolbox \
  ros-$distro-pointcloud-to-laserscan ros-$distro-twist-mux ros-$distro-foxglove-bridge \
  ros-$distro-rosbag2-storage-mcap ros-$distro-image-transport-plugins \
  ros-$distro-xacro ros-$distro-robot-state-publisher \
  ros-$distro-tf2-ros ros-$distro-joy ros-$distro-teleop-twist-joy
# zed_msgs is an apt package on Humble; elsewhere it may need building from source.
sudo apt-get install -y ros-$distro-zed-msgs || zed_msgs_from_source=1
# The ZED ROS wrapper needs the CUDA toolkit to build (zed-ros2-wrapper README, JetPack 6).
if [[ ! -d /usr/local/cuda ]]; then
  echo "CUDA toolkit missing: installing nvidia-jetpack-dev (large download)."
  sudo apt-get install -y nvidia-jetpack-dev
fi

step "ZED SDK"
zed_header=/usr/local/zed/include/sl/Camera.hpp
if [[ -f "$zed_header" && $reinstall_zed == 0 ]] || [[ $skip_zed == 1 ]]; then
  if [[ -f "$zed_header" ]]; then
    echo "installed: $(grep -E '#define ZED_SDK_(MAJOR|MINOR|PATCH)_VERSION' "$zed_header" | awk '{print $3}' | paste -sd.)"
  else
    echo "skipped, and not installed: the camera will not work"
  fi
else
  version="${ZED_SDK_VERSION:-5.6}"
  url="https://download.stereolabs.com/zedsdk/$version/l4t$l4t/jetsons"
  final=$(curl -sSIL -o /dev/null -w '%{url_effective}' "$url")
  [[ "$final" == *.run ]] || die "Stereolabs has no ZED SDK $version for L4T $l4t ($url).
  Upgrade to JetPack 6.2 (L4T 36.4), or pick a version for L4T $l4t at
  https://www.stereolabs.com/developers/release and run: ZED_SDK_VERSION=<version> ./setup.sh"
  mkdir -p "$HOME/Downloads"
  installer="$HOME/Downloads/$(basename "$final")"
  [[ -f "$installer" ]] || curl -fL --retry 3 -o "$installer" "$final"
  chmod +x "$installer"
  "$installer" -- silent skip_tools
fi

step "Zenoh bridge (server link)"
if ! command -v zenoh-bridge-ros2dds >/dev/null; then
  # Eclipse's documented apt source for Zenoh.
  echo "deb [trusted=yes] https://download.eclipse.org/zenoh/debian-repo/ /" |
    sudo tee /etc/apt/sources.list.d/zenoh.list >/dev/null
  sudo apt-get update
  sudo apt-get install -y zenoh-bridge-ros2dds
else
  echo "already installed"
fi

step "Settings"
if [[ ! -f "$repo/robot.env" ]]; then
  cp "$repo/robot.env.example" "$repo/robot.env"
  echo "Created robot.env. Edit ROBOT_IP, SERVER and ZED_MOUNT before the first run."
fi
set -a; source "$repo/robot.env"; set +a
ROBOT_WS="${ROBOT_WS:-$HOME/robot_ws}"

step "Go2 driver (go2_ros2_sdk)"
source /opt/ros/$distro/setup.bash
if [[ -z "$GO2_WS" ]]; then
  # Look for the go2_ros2_sdk build that is already on this Jetson.
  found=$(find "$HOME" -maxdepth 4 -type d -path "*/install/go2_robot_sdk" 2>/dev/null |
          grep -v "^$ROBOT_WS/" | head -1)
  [[ -n "$found" ]] && GO2_WS="${found%/install/go2_robot_sdk}"
  if [[ -n "$GO2_WS" ]]; then
    sed -i "s#^GO2_WS=.*#GO2_WS=$GO2_WS#" "$repo/robot.env"
  fi
fi
if [[ -n "$GO2_WS" ]]; then
  echo "using the existing build in $GO2_WS"
  source "$GO2_WS/install/setup.bash"
else
  echo "no existing build found: cloning into $ROBOT_WS/src"
  mkdir -p "$ROBOT_WS/src"
  [[ -d "$ROBOT_WS/src/go2_ros2_sdk" ]] ||
    git clone --recurse-submodules https://github.com/abizovnuralem/go2_ros2_sdk.git "$ROBOT_WS/src/go2_ros2_sdk"
  sudo apt-get install -y portaudio19-dev clang
  # A venv keeps the driver's pinned packages (numpy 1.26) away from the system ones.
  venv="$HOME/go2_driver_venv"
  [[ -d "$venv" ]] || python3 -m venv --system-site-packages "$venv"
  "$venv/bin/pip" install -r "$ROBOT_WS/src/go2_ros2_sdk/requirements.txt"
  sed -i "s#^DRIVER_VENV=.*#DRIVER_VENV=$venv#" "$repo/robot.env"
fi

step "Workspace $ROBOT_WS"
mkdir -p "$ROBOT_WS/src"
ln -sfn "$repo/go2_jetson" "$ROBOT_WS/src/go2_jetson"
[[ -d "$ROBOT_WS/src/zed-ros2-wrapper" ]] ||
  git clone https://github.com/stereolabs/zed-ros2-wrapper.git "$ROBOT_WS/src/zed-ros2-wrapper"
if [[ -n "$zed_msgs_from_source" && ! -d "$ROBOT_WS/src/zed-ros2-interfaces" ]]; then
  git clone https://github.com/stereolabs/zed-ros2-interfaces.git "$ROBOT_WS/src/zed-ros2-interfaces"
fi
[[ -f /etc/ros/rosdep/sources.list.d/20-default.list ]] || sudo rosdep init
rosdep update
cd "$ROBOT_WS"
rosdep install --from-paths src --ignore-src -r -y
colcon build --symlink-install --cmake-args=-DCMAKE_BUILD_TYPE=Release --packages-skip zed_debug

step "Done"
"$repo/scripts/check.sh" || true
cat <<EOF

Next:
  1. Edit $repo/robot.env (ROBOT_IP, SERVER, SERVER_SSH, ZED_MOUNT).
  2. scripts/start.sh robot        test the driver and camera
  3. scripts/start.sh record room  first run, offline
EOF
