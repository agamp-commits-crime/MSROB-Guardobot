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
### Installation

```bash
sudo apt install ros-jazzy-slam-toolbox ros-jazzy-nav2-map-server \
                 ros-jazzy-nav2-amcl ros-jazzy-nav2-lifecycle-manager ros-jazzy-nav2-bringup
cd ~/<workspace> && colcon build --symlink-install && source install/setup.bash
```

Mit `--symlink-install` ist eine neu gespeicherte Karte sofort auch in `install/` sichtbar.

### Karte erstellen

**Von Hand:**

```bash
ros2 launch teambot_bringup mapping.launch.py
```

Startet Gazebo mit Museum und TurtleBot4, SLAM Toolbox (`config/slam_toolbox_mapping.yaml`),
RViz und ein Teleop-Fenster. Langsam (ca. 0,2 m/s) durch die Halle fahren, an den fünf
Podesten vorbei, und am Ende zum Startpunkt zurück (Loop Closure). Speichern, solange das
Launch noch läuft:

```bash
ros2 run teambot_bringup save_map.sh            # aus dem Workspace-Root
```

**Automatisch:**

```bash
ros2 launch teambot_bringup mapping.launch.py auto:=true
```

Zusätzlich starten Nav2 (Parameter aus `teambot_navigation/config/nav2.yaml`, ohne Map
Server und AMCL) und `mapping_tour.py`. Der Roboter erkundet das Museum selbst
(Frontier-Exploration, `scripts/frontier_search.py`), fährt zum Startpunkt zurück und
speichert die Karte. Koordinaten des Museums braucht er dafür nicht.

Zielauswahl, etwa alle 2 s auf der aktuellen SLAM-Karte:

1. Frontier = Rand zwischen freiem und unbekanntem Gebiet. Schmale unbekannte Streifen
   zwischen weit entfernten Lidar-Strahlen zählen nicht.
2. Breitensuche vom Roboter über Zellen mit mindestens 0,22 m Abstand zu Hindernissen,
   damit nur Frontiers in Frage kommen, zu denen der Roboter durchpasst.
3. Je Frontier ein Ziel mit ca. 0,5 m Abstand zu Hindernissen, bewertet nach
   `Weglänge − 0,3 × Frontierlänge`. Nav2 fährt das günstigste an.
4. Ist die Frontier unterwegs schon kartiert, nimmt er die nächste. Gescheiterte Ziele
   und solche ohne Fortschritt (30 s) kommen auf eine Sperrliste.
5. Keine erreichbare Frontier mehr: zurück zum Start und speichern.

Status auf `/mapping/status`: `FRONTIER i (x, y) …`, `EXPLORATION_DONE …`, am Ende
`MAP_READY` oder `MAP_FAILED: …`. Parameter in `config/mapping_tour.yaml`.

Feste Runde (zehn Wegpunkte, an allen fünf Ausstellungsplätzen vorbei):

```bash
ros2 launch teambot_bringup mapping.launch.py auto:=true strategy:=waypoints
```

**Offline-Test** ohne ROS und Gazebo (numpy, scipy, opencv): `mapping_tour.py` mit
simuliertem Lidar, SLAM und Nav2 auf `maps/museum_map.pgm`.

```bash
python3 teambot_bringup/test/frontier_offline_sim.py --png exploration.png
python3 teambot_bringup/test/frontier_offline_sim.py --world rooms   # Flur mit Räumen
```

`save_map.sh` erzeugt in `teambot_bringup/maps/`:

| Datei | Inhalt |
|---|---|
| `museum_map.pgm` + `.yaml` | Karte für Map Server und AMCL (im Repo) |
| `museum_map_pose.yaml` | Roboterpose beim Speichern (map-Frame), für die AMCL-Startpose |
| `museum_map.posegraph` + `.data` | Pose-Graph von SLAM Toolbox (lokal, `.gitignore`) |
| `archiv/museum_map_<Datum>.*` | vorherige Karte (lokal) |

Danach trägt `apply_map_fixes.py` die festen Hindernisse aus `config/map_fixes.yaml` ein:

- die fünf Podeste: 0,20 m hoch, das Lidar sitzt bei ca. 0,19 m und sieht sie nur knapp;
- die Kollisionskörper aus `Museum3collision.dae`: Bei den Säulenpaaren ist der
  Kollisionsblock bis zu 0,18 m größer als das, was das Lidar sieht.

Abschalten mit `MAP_FIXES=0`.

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
| `map` → `odom` | AMCL (`localization.launch.py`), beim Kartieren SLAM Toolbox, nie beide |
| `odom` → `base_link` | Simulation (Create3 `odom_base_tf_bridge`) |
| Karten-Ursprung | Spawnpunkt aus `sim.launch.py`: Gazebo x = 13.38, y = −7.11, yaw = 0 |
| Umrechnung | `map_x = gazebo_x − 13.38`, `map_y = gazebo_y + 7.11` |
| Startpose AMCL | `initial_x/y/yaw`, `use_saved_pose:=true`, `set_initial_pose.sh`, RViz |
| Einbinden | `localization.launch.py` mit `sim:=false map_rviz:=false start_delay:=0.0` |
| Status Kartierrunde | `/mapping/status` (`std_msgs/String`, transient local) |

Ausstellungsplätze im **map-Frame** (x / y in Metern):

| Platz | Exponat | ArUco-Ständer | Podest-Mitte (1 × 1 m) | Käfig |
|---|---|---|---|---|
| 1 | 0.56 / 5.09 | 0.99 / 4.68 | 0.63 / 5.10 | 01 |
| 2 | 8.04 / 4.60 | 7.57 / 4.22 | 8.01 / 4.60 | 02 |
| 3 | 3.88 / −1.33 | 3.48 / −0.88 | 3.86 / −1.31 | 03 |
| 4 | −8.90 / −1.33 | −8.44 / −0.93 | −8.87 / −1.31 | 04 |
| 5 | −6.15 / 4.58 | −5.82 / 4.19 | −6.21 / 4.60 | 05 |

Die Karte gilt für jedes Zufalls-Layout: Die Plätze sind fest, die Exponate stehen über der
Lidar-Ebene. Solange die Simulation läuft, bleibt der Nullpunkt über alle Runden gleich.

### Neue Runde

```bash
# Terminal 1: Simulation, bleibt offen
ros2 launch teambot_bringup sim.launch.py rviz:=false teleop:=false
# Terminal 2: aus dem Workspace-Root, Navigation der letzten Runde vorher beenden
ros2 run teambot_bringup new_round.sh
```

`new_round.sh` startet die automatische Kartierrunde (`mapping.launch.py sim:=false auto:=true`),
wartet auf die gespeicherte Karte und startet dann
`navigation.launch.py sim:=false map:=<neue Karte> use_saved_pose:=true`.
Optionen: `NAV=0` nur kartieren, `STRATEGY=waypoints` feste Runde, `RVIZ=0` ohne RViz,
`NAV_ARGS="…"` zusätzliche Argumente für die Navigation.

`sim.launch.py` würfelt das Layout beim Laden neu. `mapping.launch.py` und
`localization.launch.py` laden es deshalb nur mit `sim:=true`.

### Bekannte Punkte

- Das Lidar sieht die visuelle Geometrie (`Museum3.dae`), der Roboter kollidiert mit
  `Museum3collision.dae`. Bei den Säulenpaaren weichen beide bis 0,18 m ab, `map_fixes.yaml`
  gleicht das in der gespeicherten Karte aus. Ändert sich das Museum, die Liste anpassen.
- Während der Erkundung kennt Nav2 nur die Live-Karte ohne `map_fixes.yaml`. Deshalb halten
  die Ziele 0,5 m Abstand (`goal_clearance`).
- Die Zeitlimits der Kartierrunde zählen Echtzeit. Läuft Gazebo deutlich langsamer als
  Echtzeit, `frontier_goal_timeout` und `max_explore_time` erhöhen.
- Hochgefahrene Käfige sieht das Lidar nicht. Abgesenkt erscheinen sie als Ring mit ca. 1,05 m
  Durchmesser um das Podest; Nav2 erkennt sie live, in der gespeicherten Karte fehlen sie.
- Die Ladestation wird beim Kartieren und Navigieren entfernt (`remove_dock:=false` lässt sie stehen).
- Lidar-Höhe ca. 0,19 m: Alles, was nur darüber liegt (Exponate, Ständer, Vitrinenglas),
  fehlt in der Karte.

## Quellen (Mapping)
## Algorithmus
- B. Yamauchi, „A Frontier-Based Approach for Autonomous Exploration“, *Proc. IEEE
  International Symposium on Computational Intelligence in Robotics and Automation
  (CIRA)*, 1997, S. 146–151, doi:10.1109/CIRA.1997.613851.
  Grundidee der Exploration. Eigene Erweiterungen: Entfernen schmaler grauer Streifen
  (morphologisches Öffnen), Erreichbarkeit per Breitensuche, Ziel mit Abstand zu
  Hindernissen, Kosten `Weglänge − 0,3 × Frontierlänge`.

## Parameter-Vorlagen
- `config/slam_toolbox_mapping.yaml`: basiert auf `config/mapper_params_online_async.yaml`
  aus SLAM Toolbox (Jazzy), https://github.com/SteveMacenski/slam_toolbox
- `config/amcl_localization.yaml`: basiert auf den Parametern aus `turtlebot4_navigation`
  (Jazzy), https://github.com/turtlebot/turtlebot4

## Verwendete Software
- S. Macenski, I. Jambrecic, „SLAM Toolbox: SLAM for the dynamic world“,
  *Journal of Open Source Software* 6(61), 2021, doi:10.21105/joss.02783.
- Nav2 (Map Server, AMCL, NavigateToPose), https://docs.nav2.org

## Verglichen, nicht verwendet
- m-explore-ros2 (ROS-2-Port von explore_lite), https://github.com/robo-friends/m-explore-ros2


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

## Perception (ArUco-Erkennung)

Paket `teambot_perception`, Node `aruco_detector`. Erkennt die ArUco-Marker an den Ständern
im Kamerabild, berechnet ihre Position im `map`-Frame und meldet sie an die Missionslogik.
Klassische Bildverarbeitung mit OpenCV (kein KI-Detektor).

### Starten

Startet automatisch mit `navigation.launch.py` (Standard `dummy_perception:=false`). Der
`mission_controller` ruft zu Beginn `/perception/reset` auf und fährt mit `scout:=true` erst
alle Plätze an, damit jeder Marker gesehen wird. Einzeln (z. B. zum Testen):

```bash
ros2 run teambot_perception aruco_detector --ros-args \
  --params-file $(ros2 pkg prefix --share teambot_perception)/config/aruco.yaml
```

Ohne `map`-Frame (nur `sim.launch.py`): zusätzlich `-p target_frame:=odom`.

### Ablauf

1. Kamerabild (320 × 240) und Kalibrierung (`camera_info`) empfangen.
2. `cv2.aruco.detectMarkers` findet Marker aus `DICT_4X4_50` und liest die ID.
3. `estimatePoseSingleMarkers` (solvePnP) berechnet aus der Kantenlänge 0,10 m die Position
   relativ zur Kamera.
4. TF rechnet die Position zum Zeitstempel des Bildes in den `map`-Frame um. Messungen warten
   bis zu `tf_wait` Sekunden, bis die passende Roboterpose vorliegt.
5. Je Marker-ID werden alle Messungen gemittelt. Gemeldet wird ein Ständer erst nach
   `min_detections` Sichtungen.

Test (automatische Kartierfahrt, map-Frame): erkannte Positionen weniger als 10 cm von den
Ständer-Koordinaten in der Tabelle „Ausstellungsplätze im map-Frame“ entfernt.

### Schnittstelle

| Was | Wert |
|---|---|
| Ausgabe | `/perception/exhibits`, `vision_msgs/Detection3DArray`, Frame `map`, 1 Hz, komplette Liste |
| Felder | `id` = `stand00` … `stand09`, `results[0].hypothesis.class_id` = Klasse, `results[0].pose.pose.position` = Position, `score` = Sichtungen / 10 (max. 1) |
| Zuordnung | Marker-ID N = Ständer `standNN` (wie `random_spawn.py`) |
| Werte | je Klasse in `config/aruco.yaml` (`class_names`, `class_values`) |
| Reset | Service `/perception/reset` (`std_srvs/srv/Trigger`) |
| RViz | `/perception/exhibits_markers` (`MarkerArray`): Zylinder + Name je Ständer |
| Kontrollbild | `/perception/debug_image`: Kamerabild mit umrandeten Markern |

### Parameter (`config/aruco.yaml`)

| Parameter | Wert | Bedeutung |
|---|---|---|
| `marker_size` | 0.10 | Kantenlänge des Markers in m |
| `dictionary` | `DICT_4X4_50` | ArUco-Dictionary |
| `max_distance` | 3.0 | weiter entfernte Marker werden verworfen (m) |
| `min_detections` | 3 | Sichtungen, bis ein Ständer gemeldet wird |
| `tf_wait` | 3.0 | max. Wartezeit auf die Roboterpose (s, Simulationszeit) |
| `marker_ids` | 0–9 | nur diese IDs werden angenommen |

Im Code fest eingestellt gegen Fehlerkennungen: `minMarkerPerimeterRate = 0.1` (Standard 0.03)
und `errorCorrectionRate = 0.3` (Standard 0.6).

### Prüfen

```bash
ros2 topic echo /perception/exhibits --once | grep "id: stand"   # gefundene Ständer
ros2 run rqt_image_view rqt_image_view                            # /perception/debug_image
ros2 service call /perception/reset std_srvs/srv/Trigger          # alles vergessen
```

Das erste Bild jeder erkannten ID wird zur Kontrolle in `~/perception_snapshots/` gespeichert.
