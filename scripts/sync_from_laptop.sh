#!/usr/bin/env bash
# Copies the robot model, the Gazebo package and the trained detector from this
# Ubuntu laptop into the repo. It does not commit or push anything.
#   cd ~/18-DOF-Hexapod && git pull && bash scripts/sync_from_laptop.sh
set -e
REPO="$(cd "$(dirname "$0")/.." && pwd)"
SRC="$HOME/ros2_ws/src"
X=(--exclude build --exclude install --exclude log --exclude __pycache__ --exclude .git --exclude '*.bak*')
copy() {   # $1 = package, $2 = destination folder in the repo
  if [ ! -d "$SRC/$1" ]; then echo "skipped: $SRC/$1 not found"; return; fi
  if [ "$(realpath "$SRC/$1")" = "$(realpath "$2/$1")" ]; then echo "already linked to the repo: $1"; return; fi
  rsync -a "${X[@]}" "$SRC/$1/" "$2/$1/"
  echo "copied: $1"
}
copy hexapod_description "$REPO/ros2_ws/src"
copy hexapod_gazebo      "$REPO/ros2_ws/src"
copy hexapod_description "$REPO/raspberry_pi/ros2_ws/src"
M="$HOME/object_training/models/object.onnx"
if [ -f "$M" ]; then mkdir -p "$REPO/object_training/models"; cp "$M" "$REPO/object_training/models/"; echo "copied: object.onnx"
else echo "skipped: $M not found"; fi
cd "$REPO" && git status --short
