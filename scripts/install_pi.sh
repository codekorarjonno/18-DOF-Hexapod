#!/usr/bin/env bash
# One-command setup of the RASPBERRY PI 5 side: Ubuntu 24.04 + ROS 2 Jazzy (no desktop),
# RPLIDAR C1, rf2o, Pi camera (libcamera + camera_ros), the hexapod packages.
#   git clone https://github.com/codekorarjonno/18-DOF-Hexapod.git
#   bash 18-DOF-Hexapod/scripts/install_pi.sh
# Building libcamera on the Pi takes a while (about 20-30 min).
set -e
REPO="$(cd "$(dirname "$0")/.." && pwd)"
WS="$HOME/ros2_ws"
source "$REPO/scripts/common.sh"

install_ros ros-jazzy-ros-base
# libcamera (Raspberry Pi fork) is built from source with meson
sudo apt install -y python3-colcon-meson meson ninja-build pkg-config \
                    python3-jinja2 python3-ply python3-yaml libyaml-dev \
                    libgnutls28-dev openssl libssl-dev libudev-dev libevent-dev \
                    libdrm-dev libjpeg-dev libtiff-dev libdw-dev libunwind-dev tmux

echo "== Linking the hexapod packages into $WS/src"
link_packages "$REPO/raspberry_pi/ros2_ws/src" "$WS"
# libcamera has no package.xml (colcon builds it with meson): keep rosdep from
# installing the apt libcamera on top of it
import_and_build "$REPO/raspberry_pi/hexapod_pi.repos" "$WS" "--skip-keys=libcamera"

echo "== Serial / USB access for the ESP32 and the lidar"
sudo usermod -aG dialout "$USER"

echo "== Shortcuts (hexapod, hexmap, hexnav, hexstream ...)"
grep -E '^(alias hex|export ROS_DOMAIN_ID)' "$REPO/raspberry_pi/scripts/pi_bashrc.sh" > ~/.hexapod_aliases.sh
[ -f "$REPO/raspberry_pi/scripts/pi_bash_aliases.sh" ] && \
  grep -E '^alias hex' "$REPO/raspberry_pi/scripts/pi_bash_aliases.sh" >> ~/.hexapod_aliases.sh
mkdir -p ~/.local/bin ~/hexapod_models
cp "$REPO/raspberry_pi/scripts/hexfetch" ~/.local/bin/hexfetch && chmod +x ~/.local/bin/hexfetch
[ -f "$REPO/object_training/models/object.onnx" ] && cp "$REPO/object_training/models/object.onnx" ~/hexapod_models/
add_to_bashrc 'export PATH="$HOME/.local/bin:$PATH"'
sudo apt install -y python3-pip && pip install --break-system-packages onnxruntime
[ -f ~/stream.py ] || cp "$REPO/raspberry_pi/scripts/picam_stream.py" ~/stream.py   # used by hexstream
cp -n "$REPO/raspberry_pi/scripts/hexrun.sh" ~/hexrun.sh 2>/dev/null || true
add_to_bashrc "source /opt/ros/jazzy/setup.bash"
add_to_bashrc "source $WS/install/setup.bash"
add_to_bashrc "export ROS_DOMAIN_ID=42"
add_to_bashrc "source ~/.hexapod_aliases.sh"
mkdir -p ~/maps && cp -n "$REPO"/raspberry_pi/maps/* ~/maps/ 2>/dev/null || true

echo
echo "Done. Log out and back in (for serial access), then try:  hexmap"
