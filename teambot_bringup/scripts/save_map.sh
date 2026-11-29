#!/usr/bin/env bash
# Speichert die aktuelle SLAM-Karte in den Quellordner teambot_bringup/maps/.
#
#   museum_map.pgm / .yaml     -> für Nav2 Map Server + AMCL (Exercise 2, Kriterium A)
#   museum_map.posegraph/.data -> für SLAM Toolbox (Karte später weiterführen
#                                 oder im Localization-Modus laden)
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
  echo "Kein teambot_bringup/maps-Ordner unter $PWD gefunden." >&2
  echo "Aus dem Workspace-Root aufrufen oder Zielordner als 2. Argument angeben." >&2
  exit 1
fi

OUT_DIR="$(realpath "$OUT_DIR")"
TMP="$OUT_DIR/.neu_$NAME"            # Zwischenname, damit nichts halb überschrieben wird
rm -f "$TMP".pgm "$TMP".yaml "$TMP".posegraph "$TMP".data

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

# 3) Erst jetzt: alte Karte archivieren ...
if [ -f "$OUT_DIR/$NAME.yaml" ]; then
  STAMP="$(date +%Y-%m-%d_%H-%M-%S)"
  ARCH="$OUT_DIR/archiv"
  mkdir -p "$ARCH"
  for ext in pgm yaml posegraph data; do
    if [ -f "$OUT_DIR/$NAME.$ext" ]; then
      cp "$OUT_DIR/$NAME.$ext" "$ARCH/${NAME}_$STAMP.$ext"
    fi
  done
  # Die YAML verweist relativ auf ihr Bild -> Verweis auf die Archivkopie umbiegen
  sed -i "s|^image: .*|image: ${NAME}_$STAMP.pgm|" "$ARCH/${NAME}_$STAMP.yaml"
  echo "Alte Karte archiviert: $ARCH/${NAME}_$STAMP.*"
fi

# 4) ... und die neue an ihren Platz schieben
for ext in pgm yaml posegraph data; do
  if [ -f "$TMP.$ext" ]; then
    mv -f "$TMP.$ext" "$OUT_DIR/$NAME.$ext"
  fi
done
sed -i "s|^image: .*|image: $NAME.pgm|" "$OUT_DIR/$NAME.yaml"

echo "Fertig:"
ls -la "$OUT_DIR" | grep "$NAME" || true
