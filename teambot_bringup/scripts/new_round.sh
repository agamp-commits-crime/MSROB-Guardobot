#!/usr/bin/env bash
# Neue Runde (Extra-Schwierigkeit "jede Runde neu kartieren"), vollautomatisch:
#
#   1. Kartierrunde: SLAM Toolbox + Nav2 + mapping_tour.py (mapping.launch.py auto:=true).
#      Der Roboter fährt das Museum ab, kehrt zum Start zurück und speichert die Karte.
#   2. Danach startet die Navigation (teambot_navigation/navigation.launch.py) auf der
#      neuen Karte. AMCL beginnt an der Pose, die save_map.sh beim Speichern notiert hat.
#
# Voraussetzung: Die Simulation läuft schon in einem eigenen Terminal und bleibt offen,
# damit der Nullpunkt der Karte (odom = Spawnpunkt) in allen Runden gleich bleibt:
#   Terminal 1:  ros2 launch teambot_bringup sim.launch.py rviz:=false teleop:=false
#   Terminal 2:  cd ~/msrob_ws && ros2 run teambot_bringup new_round.sh
# Navigation/Lokalisierung einer früheren Runde vorher mit Strg+C beenden.
#
# Optionen (Umgebungsvariablen):
#   NAV=0      nur kartieren, Navigation nicht starten
#   RVIZ=0     kein Mapping-RViz während der Kartierrunde
#   NAV_ARGS="start_mission:=false"   zusätzliche Argumente für navigation.launch.py
set -euo pipefail

source_ws_hint() {
  echo "Tipp: aus dem Workspace-Root starten und vorher 'source install/setup.bash'." >&2
}

# AMCL und SLAM dürfen nie gleichzeitig laufen (beide veröffentlichen map -> odom)
if ros2 node list 2>/dev/null | grep -qE '^/(amcl|slam_toolbox)$'; then
  echo "FEHLER: /amcl oder /slam_toolbox läuft noch. Erst Navigation/Lokalisierung bzw." >&2
  echo "        Mapping der letzten Runde beenden (Strg+C), dann neu starten." >&2
  exit 1
fi

if ! ros2 topic list 2>/dev/null | grep -qx '/scan'; then
  echo "FEHLER: Kein /scan – läuft die Simulation (sim.launch.py) schon?" >&2
  source_ws_hint
  exit 1
fi

# Kartenordner im Quellcode bestimmen (wie save_map.sh). Die Navigation bekommt die
# Karte von dort, so ist sie auch ohne neues "colcon build" die frische.
MAP_DIR="$(find "$PWD" -maxdepth 5 -type d -path '*/teambot_bringup/maps' \
            -not -path '*/install/*' -not -path '*/build/*' 2>/dev/null | head -n1)"
if [ -z "$MAP_DIR" ]; then
  PREFIX="$(ros2 pkg prefix teambot_bringup 2>/dev/null || true)"
  INST_MAP="$PREFIX/share/teambot_bringup/maps/museum_map.yaml"
  if [ -n "$PREFIX" ] && [ -L "$INST_MAP" ]; then
    MAP_DIR="$(dirname "$(realpath "$INST_MAP")")"
  fi
fi
if [ -z "$MAP_DIR" ]; then
  echo "FEHLER: Ordner teambot_bringup/maps nicht gefunden." >&2
  source_ws_hint
  exit 1
fi
MAP_DIR="$(realpath "$MAP_DIR")"
MAP_YAML="$MAP_DIR/museum_map.yaml"
POSE_FILE="$MAP_DIR/museum_map_pose.yaml"

START="$(date +%s)"
echo "=== Kartierrunde startet ($(date +%H:%M:%S)), Karte -> $MAP_DIR ==="
RVIZ_ARG="true"
[ "${RVIZ:-1}" = "0" ] && RVIZ_ARG="false"
ros2 launch teambot_bringup mapping.launch.py sim:=false auto:=true \
  shutdown_when_done:=true slam_delay:=0.0 map_rviz:="$RVIZ_ARG" map_dir:="$MAP_DIR" || true

# Erfolg erkennen: save_map.sh hat eine frische museum_map_pose.yaml geschrieben
if [ ! -f "$POSE_FILE" ] || [ "$(stat -c %Y "$POSE_FILE")" -lt "$START" ]; then
  echo "FEHLER: Keine neue Karte gespeichert (siehe Ausgabe oben)." >&2
  echo "        Die bisherige Karte ist unverändert." >&2
  exit 1
fi
echo "=== Neue Karte: $MAP_YAML ==="
cat "$POSE_FILE"

if [ "${NAV:-1}" = "0" ]; then
  echo "NAV=0: Navigation wird nicht gestartet."
  exit 0
fi

echo "=== Navigation auf der neuen Karte startet ==="
# use_saved_pose wird von navigation.launch.py an localization.launch.py durchgereicht
# (ROS 2 Launch gibt Argumente der Kommandozeile an alle eingebundenen Dateien weiter).
# shellcheck disable=SC2086
exec ros2 launch teambot_navigation navigation.launch.py sim:=false start_delay:=0.0 \
  map:="$MAP_YAML" use_saved_pose:=true ${NAV_ARGS:-}
