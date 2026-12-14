#!/usr/bin/env bash
# Speichert die aktuelle SLAM-Karte nach teambot_bringup/maps/ (Quellordner).
#
#   <name>.pgm / .yaml         Karte für Map Server und AMCL
#   <name>_pose.yaml           Roboterpose beim Speichern (für use_saved_pose:=true)
#   <name>.posegraph / .data   Pose-Graph von SLAM Toolbox
#
# Danach trägt apply_map_fixes.py die Hindernisse aus config/map_fixes.yaml ein
# (abschalten mit MAP_FIXES=0). Eine vorhandene Karte gleichen Namens wird erst
# nach erfolgreichem Speichern nach maps/archiv/ verschoben.
#
# Aufruf aus dem Workspace-Root, während mapping.launch.py läuft:
#   ros2 run teambot_bringup save_map.sh                 # museum_map
#   ros2 run teambot_bringup save_map.sh test_runde3     # anderer Name
#   ros2 run teambot_bringup save_map.sh museum_map /pfad/zu/maps
# Eine neue Datei (neuer Name) braucht danach einmal colcon build.
set -euo pipefail

NAME="${1:-museum_map}"
OUT_DIR="${2:-}"

if [ -z "$OUT_DIR" ]; then
  # Quellordner, nicht install/ oder build/
  OUT_DIR="$(find "$PWD" -maxdepth 5 -type d -path '*/teambot_bringup/maps' \
             -not -path '*/install/*' -not -path '*/build/*' 2>/dev/null | head -n1)"
fi

if [ -z "$OUT_DIR" ]; then
  # Bei --symlink-install zeigt die installierte Karte auf den Quellordner
  PREFIX="$(ros2 pkg prefix teambot_bringup 2>/dev/null || true)"
  INST_MAP="$PREFIX/share/teambot_bringup/maps/museum_map.yaml"
  if [ -n "$PREFIX" ] && [ -L "$INST_MAP" ]; then
    CAND="$(dirname "$(realpath "$INST_MAP")")"
    case "$CAND" in
      */install/*|*/build/*) ;;
      *) OUT_DIR="$CAND" ;;
    esac
  fi
fi

if [ -z "$OUT_DIR" ]; then
  echo "Kein teambot_bringup/maps-Ordner unter $PWD gefunden." >&2
  echo "Aus dem Workspace-Root aufrufen oder Zielordner als 2. Argument angeben." >&2
  exit 1
fi

OUT_DIR="$(realpath "$OUT_DIR")"
TMP="$OUT_DIR/.neu_$NAME"            # Zwischenname bis alles gespeichert ist
rm -f "$TMP".pgm "$TMP".yaml "$TMP".posegraph "$TMP".data "$TMP"_pose.yaml

echo "Speichere Karte nach: $OUT_DIR/$NAME"

# 1) Belegungskarte (.pgm + .yaml). Die Standard-Wartezeit von 2 s reicht bei
#    langsamer Simulation nicht.
if ! ros2 run nav2_map_server map_saver_cli -f "$TMP" --fmt pgm \
       --ros-args -p use_sim_time:=true -p save_map_timeout:=15.0; then
  echo "FEHLER: Karte konnte nicht gespeichert werden. Läuft mapping.launch.py noch?" >&2
  echo "Die bisherige Karte ist unverändert." >&2
  rm -f "$TMP".pgm "$TMP".yaml
  exit 1
fi

# 2) Pose-Graph von SLAM Toolbox (ohne Dateiendung angeben)
SER_OUT="$(ros2 service call /slam_toolbox/serialize_map \
             slam_toolbox/srv/SerializePoseGraph "{filename: '$TMP'}" 2>&1 || true)"
echo "$SER_OUT"
if ! grep -q "result=0" <<<"$SER_OUT"; then
  echo "WARNUNG: Pose-Graph nicht gespeichert (nur für SLAM Toolbox nötig, nicht für Nav2)." >&2
fi

# 3) Roboterpose beim Speichern (TF map -> base_link) für die AMCL-Startpose
POSE="$(python3 - <<'PY' 2>/dev/null
import math
import time

import rclpy
from rclpy.time import Time
from tf2_ros import Buffer, TransformListener

rclpy.init()
node = rclpy.create_node('save_map_pose')
buf = Buffer()
TransformListener(buf, node)
end = time.monotonic() + 10.0
while time.monotonic() < end:
    rclpy.spin_once(node, timeout_sec=0.1)
    try:
        t = buf.lookup_transform('map', 'base_link', Time())
    except Exception:
        continue
    q = t.transform.rotation
    yaw = math.atan2(2 * (q.w * q.z + q.x * q.y), 1 - 2 * (q.y * q.y + q.z * q.z))
    print(f'{t.transform.translation.x:.3f} {t.transform.translation.y:.3f} {yaw:.4f}')
    break
node.destroy_node()
rclpy.shutdown()
PY
)" || true
SAVED_AT="$(date +%Y-%m-%d_%H-%M-%S)"
if [ -n "$POSE" ]; then
  read -r PX PY PYAW <<<"$POSE"
  cat > "$TMP"_pose.yaml <<EOF
# Roboterpose beim Speichern der Karte, map-Frame (Meter, Radiant).
# Geschrieben von save_map.sh, gelesen von localization.launch.py use_saved_pose:=true
x: $PX
y: $PY
yaw: $PYAW
saved: $SAVED_AT
EOF
  echo "Roboterpose beim Speichern: x=$PX y=$PY yaw=$PYAW"
else
  # Ohne x/y/yaw nimmt localization.launch.py die Werte aus initial_x/y/yaw
  cat > "$TMP"_pose.yaml <<EOF
# Roboterpose beim Speichern war nicht lesbar (kein TF map -> base_link).
# localization.launch.py use_saved_pose:=true nimmt deshalb initial_x/y/yaw.
saved: $SAVED_AT
EOF
  echo "WARNUNG: Roboterpose (TF map -> base_link) nicht lesbar." >&2
fi

# 4) Feste Hindernisse eintragen
if [ "${MAP_FIXES:-1}" != "0" ]; then
  HERE="$(dirname "$(realpath "$0")")"
  FIXES="$OUT_DIR/../config/map_fixes.yaml"
  [ -f "$FIXES" ] || FIXES=""
  # shellcheck disable=SC2086  # FIXES leer = apply_map_fixes.py sucht selbst
  if ! python3 "$HERE/apply_map_fixes.py" "$TMP.yaml" $FIXES; then
    echo "WARNUNG: apply_map_fixes.py fehlgeschlagen, Karte bleibt ohne Nachbesserung." >&2
  fi
fi

# 5) alte Karte archivieren
if [ -f "$OUT_DIR/$NAME.yaml" ]; then
  STAMP="$(date +%Y-%m-%d_%H-%M-%S)"
  ARCH="$OUT_DIR/archiv"
  mkdir -p "$ARCH"
  for ext in pgm yaml posegraph data; do
    if [ -f "$OUT_DIR/$NAME.$ext" ]; then
      cp "$OUT_DIR/$NAME.$ext" "$ARCH/${NAME}_$STAMP.$ext"
    fi
  done
  if [ -f "$OUT_DIR/${NAME}_pose.yaml" ]; then
    cp "$OUT_DIR/${NAME}_pose.yaml" "$ARCH/${NAME}_${STAMP}_pose.yaml"
  fi
  # Bildverweis der Archivkopie anpassen
  sed -i "s|^image: .*|image: ${NAME}_$STAMP.pgm|" "$ARCH/${NAME}_$STAMP.yaml"
  echo "Alte Karte archiviert: $ARCH/${NAME}_$STAMP.*"
fi

# 6) neue Karte an ihren Platz
for ext in pgm yaml posegraph data; do
  if [ -f "$TMP.$ext" ]; then
    mv -f "$TMP.$ext" "$OUT_DIR/$NAME.$ext"
  fi
done
mv -f "$TMP"_pose.yaml "$OUT_DIR/${NAME}_pose.yaml"
sed -i "s|^image: .*|image: $NAME.pgm|" "$OUT_DIR/$NAME.yaml"

echo "Fertig:"
ls -la "$OUT_DIR"/"$NAME"* || true
