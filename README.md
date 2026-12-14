# Museum Simulation – Gazebo Harmonic

## Beschreibung

Diese Simulation enthält eine Museumswelt mit einem großen Raum für die autonome Navigation eines TurtleBot4.

Das Museum wurde in Sweet Home 3D erstellt, in Blender bearbeitet und als COLLADA-Modell (`museum.dae`) für Gazebo exportiert.

## Voraussetzungen

- Ubuntu 24.04
- Gazebo Harmonic
- ROS 2 Jazzy für die spätere Roboterintegration

## Museum starten

Im Projektordner folgenden Befehl ausführen: 
(Ins Projektordner Terminal kommt man wenn man im Ordner Rechtsklick auf den Hintergrund macht und "in Terminal öffnen" anklickt falls dus nicht wusstest)

./scripts/start_museum.sh

Das Skript setzt den benötigten Gazebo-Modellpfad und startet die Museumswelt.

## Startposition des Roboters

Vorgesehene Startkoordinaten:
ALT NICHT MEHR AKTUELL
- X: 3.5933 m
- Y: -1.7835 m
- Yaw: 0.0 rad

Die Z-Koordinate muss passend zum verwendeten TurtleBot4-Modell bestimmt werden.
Die Werte sind zusätzlich in `config/spawn_positions.yaml` dokumentiert.

Die Startposition wurde noch nicht mit dem tatsächlichen Roboter getestet.
## Kommandos Käfig bewegen

ros2 topic pub --once \
/model/security_cage_01/joint/cage_joint/0/cmd_pos \
std_msgs/msg/Float64 "{data: -4.8}"
ist zum absenken auf gewünschte Position 

ros2 topic pub --once \
/model/security_cage_01/joint/cage_joint/0/cmd_pos \
std_msgs/msg/Float64 "{data: 0.0}"
zum wieder anheben
ROS integration und Verbindung mit Senksignal fehlen noch, sowie die anderen Käfige.


## Projektstruktur

- `worlds/museum_world.sdf` – Gazebo-Welt
- `models/museum/model.sdf` – Museumsmodell und Kollisionsgeometrie
- `models/museum/model.config` – Modellbeschreibung
- `models/museum/meshes/` – 3D-Modell und Texturen
- `config/spawn_positions.yaml` – Roboter-Startkoordinaten
- `scripts/start_museum.sh` – Startskript

## Bisherige Tests

- Die Museumswelt wird erfolgreich in Gazebo geladen.
- Das Startskript funktioniert.
- Die Größe wurde visuell mit einem 1-Meter-Würfel verglichen.
- Bodenkollisionen und weitere ausgewählte Kollisionen wurden erfolgreich getestet.

## Zuständigkeiten

Die Museumswelt wird als statische Simulationsumgebung bereitgestellt.

Die Integration des TurtleBot3, seiner Sensoren, der ROS-Gazebo-Bridge, SLAM und Nav2 erfolgt separat.

## Noch zu testen

- TurtleBot4 in der Museumswelt spawnen
- Tatsächliche Roboter-Startposition überprüfen
- LiDAR und Kamera testen
- Navigation mit SLAM und Nav2 testen
- Geeignete Positionen für Suchobjekte festlegen

## Mapping (SLAM Toolbox)

Zuständig: Köcher · Stand 13.12. (angepasst an Museum3, Zufalls-Layout und fünf Käfige)

> **Die Karte im Repo ist veraltet.** Sie wurde im alten Museum (Museum2, mit Paletten
> und Klavier) erstellt. Museum3 ist anders: rechte Wand ca. 0,4 m weiter außen, Einbauten
> verschoben, Klavier weg, dafür fünf Podeste und eine Bank. Bitte einmal neu kartieren
> (unten, „Karte erstellen“) und `scripts/fix_piano.py` **nicht** mehr auf neue Karten
> anwenden: Es würde direkt neben dem Startpunkt eine Wand einzeichnen.

### Installation

```bash
sudo apt install ros-jazzy-slam-toolbox ros-jazzy-nav2-map-server \
                 ros-jazzy-nav2-amcl ros-jazzy-nav2-lifecycle-manager ros-jazzy-nav2-bringup
cd ~/<workspace> && colcon build --symlink-install && source install/setup.bash
```

`--symlink-install` ist wichtig: Dann sieht `install/` jede neu gespeicherte Karte sofort.

### Karte erstellen

**Von Hand** (Standard, Exercise-2-Meilenstein):

```bash
ros2 launch teambot_bringup mapping.launch.py
```

Startet Gazebo mit Museum und TurtleBot4, SLAM Toolbox mit `config/slam_toolbox_mapping.yaml`,
RViz (Fixed Frame `map`) und ein Teleop-Fenster. Langsam (ca. 0,2 m/s) einmal an allen
Wänden entlang durch die Halle fahren, an den fünf Podesten vorbei, und am Ende zum
Startpunkt zurück (Loop Closure). Speichern, solange das Launch noch läuft:

```bash
ros2 run teambot_bringup save_map.sh            # aus dem Workspace-Root
```

**Automatisch** (Extra-Schwierigkeit, ohne Teleop):

```bash
ros2 launch teambot_bringup mapping.launch.py auto:=true
```

Zusätzlich starten Nav2 (Parameter aus `teambot_navigation/config/nav2.yaml`, ohne Map
Server und AMCL) und `mapping_tour.py`. Der Roboter fährt die zehn Wegpunkte aus
`config/mapping_tour.yaml` ab (ca. 39 m, an allen fünf Ausstellungsplätzen vorbei, jeweils ca. 1 m
vor dem ArUco-Ständer), kehrt zum Startpunkt zurück und speichert die Karte selbst.
Fortschritt auf `/mapping/status`: `WAYPOINT i/n …`, am Ende `MAP_READY` oder `MAP_FAILED: …`.

`save_map.sh` erzeugt in `teambot_bringup/maps/`:

| Datei | Inhalt |
|---|---|
| `museum_map.pgm` + `.yaml` | Karte für Nav2 Map Server + AMCL (geht ins Repo) |
| `museum_map_pose.yaml` | Roboterpose beim Speichern (map-Frame), für die AMCL-Startpose |
| `museum_map.posegraph` + `.data` | Pose-Graph von SLAM Toolbox (bleibt lokal, `.gitignore`) |
| `archiv/museum_map_<Datum>.*` | die vorherige Karte (bleibt lokal) |

Danach trägt `apply_map_fixes.py` die festen Hindernisse aus `config/map_fixes.yaml` in die
Karte ein, damit sie alles zeigt, woran der Roboter anstößt:

- die fünf Ausstellungs-Podeste: 0,20 m hoch, das Lidar sitzt bei ca. 0,19 m und sieht sie nur knapp;
- die Kollisionskörper aus `Museum3collision.dae`: Bei den Säulenpaaren ist der Kollisionsblock
  bis zu 0,18 m größer als das, was das Lidar sieht.

Ersetzt `scripts/fix_piano.py`. Abschalten mit `MAP_FIXES=0`.

### Lokalisierung auf der gespeicherten Karte (Nav2 Map Server + AMCL)

```bash
ros2 launch teambot_bringup localization.launch.py
```

Startet Simulation, Map Server mit `maps/museum_map.yaml`, AMCL und RViz. AMCL startet an
(0, 0, 0) = Spawnpunkt. Andere Startpose: `initial_x:=… initial_y:=… initial_yaw:=…`,
`use_saved_pose:=true` (Pose aus `museum_map_pose.yaml`), zur Laufzeit
`ros2 run teambot_bringup set_initial_pose.sh x y yaw` oder „2D Pose Estimate“ in RViz.

### Schnittstelle für Navigation, Mission und Perception

| Was | Wert |
|---|---|
| Karte | `teambot_bringup/maps/museum_map.yaml` + `.pgm` (Nav2-Format, 0,05 m/Zelle) |
| Frames | `map` → `odom` → `base_link` |
| `map` → `odom` | AMCL (`localization.launch.py`), beim Kartieren SLAM Toolbox – nie beide gleichzeitig |
| `odom` → `base_link` | Simulation (Create3 `odom_base_tf_bridge`) |
| Karten-Ursprung | Spawnpunkt aus `sim.launch.py`: Gazebo x = 13.38, y = −7.11, yaw = 0 |
| Umrechnung | `map_x = gazebo_x − 13.38`, `map_y = gazebo_y + 7.11` |
| Startpose AMCL | `initial_x/y/yaw`, `use_saved_pose:=true`, `set_initial_pose.sh`, RViz |
| Einbinden | `localization.launch.py` mit `sim:=false map_rviz:=false start_delay:=0.0` |
| Status Kartierrunde | `/mapping/status` (`std_msgs/String`, transient local) |

Ausstellungsplätze aus `MUSEUM_INTERFACE.md` im **map-Frame** (x / y in Metern):

| Platz | Exponat | ArUco-Ständer | Podest-Mitte (1 × 1 m) | Käfig |
|---|---|---|---|---|
| 1 | 0.56 / 5.09 | 0.99 / 4.68 | 0.63 / 5.10 | 01 |
| 2 | 8.04 / 4.60 | 7.57 / 4.22 | 8.01 / 4.60 | 02 |
| 3 | 3.88 / −1.33 | 3.48 / −0.88 | 3.86 / −1.31 | 03 |
| 4 | −8.90 / −1.33 | −8.44 / −0.93 | −8.87 / −1.31 | 04 |
| 5 | −6.15 / 4.58 | −5.82 / 4.19 | −6.21 / 4.60 | 05 |

Die Karte bleibt bei jedem Zufalls-Layout gültig: Die fünf Plätze sind fest, die Exponate
stehen auf den Podesten über der Lidar-Ebene. Der Nullpunkt ändert sich auch über mehrere
Runden nicht, solange die Simulation läuft (SLAM übernimmt den `odom`-Ursprung). Marker,
die `aruco_detector` während der Kartierrunde erfasst, stimmen also auch danach mit AMCL.

### Neue Runde (Extra-Schwierigkeit „jede Runde neu kartieren“)

```bash
# Terminal 1: Simulation, bleibt offen
ros2 launch teambot_bringup sim.launch.py rviz:=false teleop:=false
# Terminal 2: aus dem Workspace-Root, Navigation der letzten Runde vorher beenden
ros2 run teambot_bringup new_round.sh
```

`new_round.sh` startet die automatische Kartierrunde (`mapping.launch.py sim:=false auto:=true`),
wartet, bis die Karte gespeichert ist, und startet dann
`navigation.launch.py sim:=false map:=<neue Karte> use_saved_pose:=true`.
`NAV=0` nur kartieren, `RVIZ=0` ohne Mapping-RViz, `NAV_ARGS="start_mission:=false"` für Extra-Argumente.

Von Hand geht es genauso: `mapping.launch.py sim:=false` (oder `auto:=true`), `save_map.sh`,
Mapping beenden, dann `localization.launch.py sim:=false start_delay:=0.0 use_saved_pose:=true`
bzw. das Navigations-Launch.

**Wichtig seit dem Zufalls-Layout:** `sim.launch.py` würfelt die Ausstellung schon beim
Laden neu und überschreibt `~/.ros/museum/current_layout.yaml`. `mapping.launch.py` und
`localization.launch.py` laden es deshalb nur noch bei `sim:=true`. Vorher wurde die
Layout-Datei auch mit `sim:=false` neu geschrieben (auch aus `navigation.launch.py`) und passte
dann nicht mehr zur laufenden Simulation.

### Bekannte Punkte

- Das Lidar (gpu_lidar) sieht die **visuelle** Geometrie (`Museum3.dae`), der Roboter kollidiert
  mit `Museum3collision.dae`. Wände, Vitrinen und Podeste passen auf ca. 5 cm zusammen, die
  Säulenpaare nicht (bis 0,18 m). `map_fixes.yaml` gleicht das aus. Ändert jemand das Museum,
  muss die Liste mitwachsen.
- Die Käfige sind hochgefahren (Standard) für das Lidar unsichtbar. Abgesenkt erscheinen sie
  als Ring mit ca. 1,05 m Durchmesser um das Podest im Scan. Nav2 erkennt sie live; in der
  gespeicherten Karte sind sie nicht.
- Die Ladestation wird beim Kartieren wie beim Navigieren entfernt (`remove_dock:=false` lässt sie stehen).
- Lidar-Höhe ca. 0,19 m: Alles, was nur darüber liegt (Exponate, Ständer, Vitrinenglas),
  fehlt in der Karte.
  
## 3D Model Sources and Credits

To generate the ArUco markers the following site was used: 
https://chev.me/arucogen/
by Oleg Kalachev and Andrei Korigodski

The following third-party 3D assets are used in the
museum simulation.

| Asset | Author | Source | License | Modifications |
|---|---|---|---|---|
| Banana | Alexander  Shulha | [Poly Haven Bananas 1K]([URL](https://polyhaven.com/a/bananas)) | CC0 | Adapted for Gazebo |
| Cat Statue | Riley Queen | [Poly Haven Concrete Cat Statue 1K]([URL](https://polyhaven.com/a/concrete_cat_statue)) | CC0 | Adapted for Gazebo |
| Low Poly Earth | Craig Forster | [blendswap.com Low Poly Earth]([URL](https://blendswap.com/blend/18286)) | CC0 | Adapted for Gazebo |
| Garden Gnome | Bhargav Kubal | [Poly Haven Garden Gnome 1K]([URL](https://polyhaven.com/a/garden_gnome)) | CC0 | Adapted for Gazebo |
| Vase 01 | Cole | [Gazebosim Sunken Vase]([URL](https://app.gazebosim.org/Cole/fuel/models/Sunken%20Vase)) | CC 4.0 | Adapted for Gazebo |
| Vase 02 | Cole | [Gazebosim Sunken Vase 02]([URL](https://app.gazebosim.org/Cole/fuel/models/Sunken%20Vase%2002)) | CC 4.0 | Adapted for Gazebo |

All third-party assets remain subject to their
respective original licenses.
