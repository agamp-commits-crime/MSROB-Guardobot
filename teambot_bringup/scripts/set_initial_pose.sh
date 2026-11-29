#!/usr/bin/env bash
# Setzt die AMCL-Pose zur Laufzeit (gleich wie "2D Pose Estimate" in RViz).
#
# Aufruf, während localization.launch.py läuft:
#   ros2 run teambot_bringup set_initial_pose.sh                 # (0.0, 0.0, 0) = Spawnpunkt beim Mapping
#   ros2 run teambot_bringup set_initial_pose.sh 1.5 -0.4 1.57   # x [m], y [m], yaw [rad] im map-Frame
#
# Nützlich nach einem Kartenwechsel (/map_server/load_map) oder wenn AMCL
# sich verschätzt hat.
set -euo pipefail

X="${1:-0.0}"
Y="${2:-0.0}"
YAW="${3:-0.0}"

# Quaternion für eine Drehung um z
read -r QZ QW < <(python3 -c "import math,sys; y=float(sys.argv[1]); print(math.sin(y/2), math.cos(y/2))" "$YAW")

echo "Setze Initialpose: x=$X  y=$Y  yaw=$YAW (Frame map)"

# -w 1: wartet, bis AMCL das Topic abonniert hat, sonst geht die Nachricht verloren
ros2 topic pub --once -w 1 /initialpose geometry_msgs/msg/PoseWithCovarianceStamped "{
  header: {frame_id: map},
  pose: {
    pose: {position: {x: $X, y: $Y, z: 0.0}, orientation: {x: 0.0, y: 0.0, z: $QZ, w: $QW}},
    covariance: [0.25, 0.0, 0.0, 0.0, 0.0, 0.0,
                 0.0, 0.25, 0.0, 0.0, 0.0, 0.0,
                 0.0, 0.0, 0.0, 0.0, 0.0, 0.0,
                 0.0, 0.0, 0.0, 0.0, 0.0, 0.0,
                 0.0, 0.0, 0.0, 0.0, 0.0, 0.0,
                 0.0, 0.0, 0.0, 0.0, 0.0, 0.0685]
  }
}"
