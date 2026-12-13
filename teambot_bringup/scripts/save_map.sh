#!/usr/bin/env bash
# Speichert die aktuelle SLAM-Karte in den Quellordner teambot_bringup/maps/.
#
#   museum_map.pgm / .yaml     -> für Nav2 Map Server + AMCL (Exercise 2, Kriterium A)
#   museum_map_pose.yaml       -> Roboterpose (map-Frame) beim Speichern; daraus
#                                 nimmt localization.launch.py use_saved_pose:=true
#                                 die AMCL-Startpose (neue Runde bei laufender Simulation)
#   museum_map.posegraph/.data -> für SLAM Toolbox (Karte später weiterführen
#                                 oder im Localization-Modus laden)
#
# Nach dem Speichern trägt apply_map_fixes.py die festen Hindernisse aus
# config/map_fixes.yaml ein (Ausstellungs-Podeste und Kollisionskörper, die das
# Lidar nicht vollständig sieht). Abschalten: MAP_FIXES=0 ros2 run teambot_bringup save_map.sh
#
# museum_map.* ist immer die AKTUELLE Karte. Diesen Namen lädt
# localization.launch.py standardmäßig. Gibt es schon eine Karte mit dem Namen,
# wird sie nach maps/archiv/<name>_<Datum_Uhrzeit>.* kopiert – aber erst, wenn
# die neue Karte vollständig gespeichert ist. Schlägt das Speichern fehl, bleibt
# alles, wie es war.
#
# Aufruf aus dem Workspace-Root (dort, wo src/ liegt), während mapping.launch.py läuft:
#   ros2 run teambot_bringup save_map.sh                 # -> museum_map (aktuelle Karte)
#   ros2 run teambot_bringup save_map.sh test_runde3     # eigener Name, museum_map bleibt unberührt
#   ros2 run teambot_bringup save_map.sh museum_map /pfad/zu/maps
# Von woanders aufgerufen (z. B. aus mapping_tour.py) findet das Skript den
# Quellordner über die installierte Karte, wenn mit --symlink-install gebaut wurde.
#
# Danach einmal "colcon build" laufen lassen, falls die Karte NEU ist (erster
# Speichervorgang oder neuer Name). Mit --symlink-install sind Überschreibungen
# einer schon gebauten Karte sofort auch in install/ sichtbar.
set -euo pipefail

NAME="${1:-museum_map}"
OUT_DIR="${2:-}"

if [ -z "$OUT_DIR" ]; then
  # Quellordner suchen, nicht install/ oder build/ – sonst ist die Karte
  # nach dem nächsten Build wieder weg und landet nicht im Git.
  OUT_DIR="$(find "$PWD" -maxdepth 5 -type d -path '*/teambot_bringup/maps' \
             -not -path '*/install/*' -not -path '*/build/*' 2>/dev/null | head -n1)"
fi

if [ -z "$OUT_DIR" ]; then
  # Nicht aus dem Workspace-Root gestartet: Bei "colcon build --symlink-install"
  # zeigt die installierte Karte auf den Quellordner – dann den nehmen.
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
TMP="$OUT_DIR/.neu_$NAME"            # Zwischenname, damit nichts halb überschrieben wird
rm -f "$TMP".pgm "$TMP".yaml "$TMP".posegraph "$TMP".data "$TMP"_pose.yaml

echo "Speichere Karte nach: $OUT_DIR/$NAME"

# 1) Belegungskarte (.pgm + .yaml) für Nav2.
#    save_map_timeout: Standard sind 2 s echte Zeit – auf einem ausgelasteten
#    Rechner mit langsamer Simulation reicht das nicht ("Failed to spin map subscription").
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

# 4) Feste Hindernisse (Podeste, Kollisionskörper) eintragen, solange die Karte noch den Zwischennamen hat
if [ "${MAP_FIXES:-1}" != "0" ]; then
  HERE="$(dirname "$(realpath "$0")")"
  FIXES="$OUT_DIR/../config/map_fixes.yaml"
  [ -f "$FIXES" ] || FIXES=""
  # shellcheck disable=SC2086  # FIXES leer = apply_map_fixes.py sucht selbst
  if ! python3 "$HERE/apply_map_fixes.py" "$TMP.yaml" $FIXES; then
    echo "WARNUNG: apply_map_fixes.py fehlgeschlagen, Karte bleibt ohne Nachbesserung." >&2
  fi
fi

# 5) Erst jetzt: alte Karte archivieren ...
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
  # Die YAML verweist relativ auf ihr Bild -> Verweis auf die Archivkopie umbiegen
  sed -i "s|^image: .*|image: ${NAME}_$STAMP.pgm|" "$ARCH/${NAME}_$STAMP.yaml"
  echo "Alte Karte archiviert: $ARCH/${NAME}_$STAMP.*"
fi

# 6) ... und die neue an ihren Platz schieben
for ext in pgm yaml posegraph data; do
  if [ -f "$TMP.$ext" ]; then
    mv -f "$TMP.$ext" "$OUT_DIR/$NAME.$ext"
  fi
done
mv -f "$TMP"_pose.yaml "$OUT_DIR/${NAME}_pose.yaml"
sed -i "s|^image: .*|image: $NAME.pgm|" "$OUT_DIR/$NAME.yaml"

echo "Fertig:"
ls -la "$OUT_DIR"/"$NAME"* || true
