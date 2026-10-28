#!/usr/bin/env bash
# Holt die offiziellen AgileX-ROS-2-Pakete (Humble) in einer festen Version nach ros2_ws/src/agilex.
set -euo pipefail
COMMIT=017ffefa64511bc6325bd77ddc4e16065c152051   # piper_ros, Branch humble, Stand 16.12.2025
ROOT="$(cd "$(dirname "$0")/.." && pwd)"
DEST="$ROOT/ros2_ws/src/agilex"
TMP="$(mktemp -d)"
git clone -q https://github.com/agilexrobotics/piper_ros.git "$TMP/piper_ros"
git -C "$TMP/piper_ros" checkout -q "$COMMIT"
rm -rf "$DEST" && mkdir -p "$DEST"
cp -r "$TMP/piper_ros/src/piper_description" "$DEST/"
cp -r "$TMP/piper_ros/src/piper_moveit/piper_with_gripper_moveit" "$DEST/"
cp -r "$TMP/piper_ros/src/piper_msgs" "$DEST/"
cp -r "$TMP/piper_ros/src/piper" "$DEST/"          # Treiber fuer den echten Arm (spaeter)
cp -r "$TMP/piper_ros/src/piper_sim/piper_gazebo" "$DEST/"   # wird von piper_description.xacro referenziert
rm -rf "$TMP"
echo "AgileX-Pakete (Commit ${COMMIT:0:7}) liegen in $DEST"
