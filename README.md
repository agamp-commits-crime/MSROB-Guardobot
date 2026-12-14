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

## Mapping and Localization (Johannes)

### What it does

The robot maps the museum by itself in every round. It explores with frontier exploration (SLAM Toolbox + Nav2) and needs no museum coordinates for this. At the end it drives back to the start and saves the map. Nav2 Map Server and AMCL then localize the robot on the saved map. Navigation, mission and perception all use this map.

### Reused vs. own contribution

**Reused (not written by us):**

| Component | Used for | Source |
|---|---|---|
| SLAM Toolbox | Online SLAM while mapping | S. Macenski, I. Jambrecic, „SLAM Toolbox: SLAM for the dynamic world“, *JOSS* 6(61), 2021, doi:10.21105/joss.02783 |
| Nav2 (Map Server, AMCL, NavigateToPose, lifecycle manager) | Localization, driving to exploration goals | https://docs.nav2.org |
| `config/slam_toolbox_mapping.yaml` | Parameter template | based on `config/mapper_params_online_async.yaml` from SLAM Toolbox (Jazzy), https://github.com/SteveMacenski/slam_toolbox |
| `config/amcl_localization.yaml` | Parameter template | based on the parameters from `turtlebot4_navigation` (Jazzy), https://github.com/turtlebot/turtlebot4 |
| Frontier exploration (idea) | Basis of `frontier_search.py` | B. Yamauchi, „A Frontier-Based Approach for Autonomous Exploration“, *Proc. IEEE CIRA*, 1997, pp. 146–151, doi:10.1109/CIRA.1997.613851 |

Compared, but not used: m-explore-ros2 (https://github.com/robo-friends/m-explore-ros2).

**Own contribution:**

- `mapping.launch.py`, `localization.launch.py`. SLAM Toolbox and AMCL parameters tuned for the museum.
- Frontier exploration (`scripts/frontier_search.py`, `scripts/mapping_tour.py`). These extensions go beyond Yamauchi's idea:
  - thin unknown stripes between far-apart lidar beams are removed (morphological opening);
  - a breadth-first search over cells with ≥ 0.22 m clearance keeps only frontiers the robot fits through;
  - each goal keeps about 0.5 m from obstacles;
  - goals are rated by `path length − 0.3 × frontier length`;
  - failed or stalled goals (30 s without progress) go on a blacklist.
- `save_map.sh`: saves the map and the robot pose and archives the previous map.
- `apply_map_fixes.py` + `config/map_fixes.yaml`: add the pedestals and collision bodies that the lidar does not see correctly.
- `new_round.sh`: maps, then starts navigation on the new map, in one command.
- `set_initial_pose.sh`, `rviz/mapping.rviz`.
- Offline test `test/frontier_offline_sim.py`: simulated lidar, SLAM and Nav2 without ROS/Gazebo.

### AI tools used

| Tool | Used for | How the result was checked |
|---|---|---|
| Claude (Anthropic, claude.ai) | Implementation and revising the mapping code, choosing and tuning SLAM Toolbox/AMCL parameters, debugging (TF tree, layout re-randomizing on every launch, map offsets at the column pairs), setup guides | Every change was run in Gazebo on our Ubuntu machine and the maps were checked in RViz. The exploration was also tested with the offline simulator. Changes went through pull requests in the team. |

### Installation

```bash
sudo apt install ros-jazzy-slam-toolbox ros-jazzy-nav2-map-server \
                 ros-jazzy-nav2-amcl ros-jazzy-nav2-lifecycle-manager ros-jazzy-nav2-bringup \
                 python3-numpy python3-scipy python3-opencv
cd ~/msrob_ws && colcon build --symlink-install && source install/setup.bash
```

With `--symlink-install`, a newly saved map is visible in `install/` straight away.

### Creating a map

**Autonomous (default):**

```bash
ros2 launch teambot_bringup mapping.launch.py auto:=true
```

This starts Gazebo with the museum and the TurtleBot4, SLAM Toolbox, Nav2 (parameters from `teambot_navigation/config/nav2.yaml`, without Map Server and AMCL), RViz and `mapping_tour.py`. The robot explores the museum, returns to the start and saves the map.

How goals are chosen (about every 2 s, on the current SLAM map):

1. A frontier is the border between free and unknown space. Thin unknown stripes between far-apart lidar beams do not count.
2. A breadth-first search from the robot over cells with at least 0.22 m clearance keeps only frontiers the robot can reach.
3. For each frontier there is one goal about 0.5 m from obstacles, rated by `path length − 0.3 × frontier length`. Nav2 drives to the best one.
4. If the frontier gets mapped on the way, the robot takes the next one. Failed goals and goals without progress (30 s) go on a blacklist.
5. When no reachable frontier is left, the robot drives back to the start and saves the map.

Status on `/mapping/status`: `FRONTIER i (x, y) …`, `EXPLORATION_DONE …`, and at the end `MAP_READY` or `MAP_FAILED: …`. Parameters are in `config/mapping_tour.yaml`.

Fixed tour (ten waypoints past all five exhibition places), as a fallback:

```bash
ros2 launch teambot_bringup mapping.launch.py auto:=true strategy:=waypoints
```

**By hand:**

```bash
ros2 launch teambot_bringup mapping.launch.py
```

Drive slowly (about 0.2 m/s) with the teleop window past the five pedestals and back to the start (loop closure). Save while the launch is still running:

```bash
ros2 run teambot_bringup save_map.sh            # from the workspace root
```

**Offline test** without ROS and Gazebo (numpy, scipy, opencv):

```bash
python3 teambot_bringup/test/frontier_offline_sim.py --png exploration.png
python3 teambot_bringup/test/frontier_offline_sim.py --world rooms   # corridor with rooms
```

`save_map.sh` writes to `teambot_bringup/maps/`:

| File | Content |
|---|---|
| `museum_map.pgm` + `.yaml` | Map for Map Server and AMCL (in the repo) |
| `museum_map_pose.yaml` | Robot pose when saving (map frame), used as the AMCL start pose |
| `museum_map.posegraph` + `.data` | SLAM Toolbox pose graph (local only, `.gitignore`) |
| `archiv/museum_map_<date>.*` | Previous map (local only) |

Afterwards `apply_map_fixes.py` adds the fixed obstacles from `config/map_fixes.yaml`. Turn this off with `MAP_FIXES=0`.

### Localization on the saved map

```bash
ros2 launch teambot_bringup localization.launch.py
```

This starts the simulation, Map Server with `maps/museum_map.yaml`, AMCL and RViz. AMCL starts at (0, 0, 0), which is the spawn point. To start elsewhere, use one of these:
- `initial_x:=… initial_y:=… initial_yaw:=…`
- `use_saved_pose:=true` (pose from `museum_map_pose.yaml`)
- `ros2 run teambot_bringup set_initial_pose.sh x y yaw` at runtime
- „2D Pose Estimate“ in RViz

### New round (map, then navigate)

```bash
# Terminal 1: simulation, stays open
ros2 launch teambot_bringup sim.launch.py rviz:=false teleop:=false
# Terminal 2: from the workspace root; stop the previous navigation first
ros2 run teambot_bringup new_round.sh
```

`new_round.sh` starts the autonomous mapping run and waits for the saved map. Then it starts `navigation.launch.py sim:=false map:=<new map> use_saved_pose:=true`.

Options:
- `NAV=0`: map only
- `STRATEGY=waypoints`: fixed tour
- `RVIZ=0`: no RViz
- `NAV_ARGS="…"`: extra arguments for the navigation launch

### Interface for navigation, mission and perception

| What | Value |
|---|---|
| Map | `teambot_bringup/maps/museum_map.yaml` + `.pgm` (Nav2 format, 0.05 m/cell) |
| Frames | `map` → `odom` → `base_link` |
| `map` → `odom` | AMCL (`localization.launch.py`); while mapping, SLAM Toolbox. Never both at once |
| `odom` → `base_link` | Simulation (Create3 `odom_base_tf_bridge`) |
| Map origin | Spawn point from `sim.launch.py`: Gazebo x = 13.38, y = −7.11, yaw = 0 |
| Conversion | `map_x = gazebo_x − 13.38`, `map_y = gazebo_y + 7.11` |
| Including it elsewhere | `localization.launch.py` with `sim:=false map_rviz:=false start_delay:=0.0` |
| Mapping status | `/mapping/status` (`std_msgs/String`, transient local) |

Exhibition places in the **map frame** (x / y in m):

| Place | Exhibit | ArUco stand | Pedestal centre (1 × 1 m) | Cage |
|---|---|---|---|---|
| 1 | 0.56 / 5.09 | 0.99 / 4.68 | 0.63 / 5.10 | 01 |
| 2 | 8.04 / 4.60 | 7.57 / 4.22 | 8.01 / 4.60 | 02 |
| 3 | 3.88 / −1.33 | 3.48 / −0.88 | 3.86 / −1.31 | 03 |
| 4 | −8.90 / −1.33 | −8.44 / −0.93 | −8.87 / −1.31 | 04 |
| 5 | −6.15 / 4.58 | −5.82 / 4.19 | −6.21 / 4.60 | 05 |

The map is valid for every random layout: the places are fixed, and the exhibits stand above the lidar plane. While the simulation keeps running, the origin stays the same across rounds.

### Test status

- A full exploration run in Gazebo (14.12.2026) produced the map in `teambot_bringup/maps/`.
- Offline, the exploration covered 100 % of the museum from three different start points. In a different test world (corridor with rooms) it covered 99.6 % of the drivable area. A room behind a 0.3 m gap is correctly left out.

### Known limitations (mapping)

- The lidar sees the visual mesh (`Museum3.dae`), but the robot collides with `Museum3collision.dae`. At the column pairs the two differ by up to 0.18 m. `map_fixes.yaml` corrects this in the saved map, so the list has to be updated whenever the museum changes.
- The lidar sits about 0.19 m high. Anything only above that (exhibits, stands, display-case glass) is missing from the map. The 0.20 m pedestals are seen only partly and are added by `map_fixes.yaml`.
- While exploring, Nav2 only knows the live map without the map fixes. That is why goals keep 0.5 m clearance (`goal_clearance`), and narrow passages next to pedestals can stay unexplored.
- The time limits of the mapping run count wall-clock time. If Gazebo runs much slower than real time, increase `frontier_goal_timeout` and `max_explore_time`.
- Raised cages are invisible to the lidar. Lowered cages show up as a ring of about 1.05 m around the pedestal: Nav2 sees them live, but they are not in the saved map.
- SLAM Toolbox and AMCL must never run at the same time (both publish `map → odom`). `new_round.sh` checks this.
- The map frame is tied to the spawn point. If the spawn point changes, the map, `map_fixes.yaml` and `spawn_x/y` in mission and perception must change too.
- `sim.launch.py` randomizes the layout on every start. `mapping.launch.py` and `localization.launch.py` therefore load it only with `sim:=true`.
- The docking station is removed for mapping (`remove_dock:=false` keeps it).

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

## AI Tools

### AI Tools – Perception

Claude (Anthropic) was used to draft `aruco_detector.py` and to debug the TF extrapolation error
(which led to the pending buffer with `tf_wait`). All code was tested in simulation: detected
positions are within 10 cm of the known stand coordinates.

Testing revealed issues the AI did not anticipate. Details of the museum geometry, such as an
arch, were falsely interpreted as markers with IDs outside the valid range (e.g. 16, 17, 37).
These were eliminated with an ID whitelist (0–9) and stricter detector parameters
(`minMarkerPerimeterRate` 0.1, `errorCorrectionRate` 0.3). Claude also wrongly assumed that
z-fighting caused two slots to go undetected. The real cause was insufficient lighting.
