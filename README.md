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

Zuständig: Köcher

### Installation

```bash
sudo apt install ros-jazzy-slam-toolbox ros-jazzy-nav2-map-server \
                 ros-jazzy-nav2-amcl ros-jazzy-nav2-lifecycle-manager
cd ~/<workspace> && colcon build --packages-select teambot_bringup && source install/setup.bash
```

### Karte erstellen (manuell, für den Exercise-2-Meilenstein)

```bash
ros2 launch teambot_bringup mapping.launch.py
```

Startet Gazebo mit Museum und TurtleBot4, SLAM Toolbox mit `config/slam_toolbox_mapping.yaml`,
RViz (Fixed Frame `map`) und ein Teleop-Fenster. Mit dem Teleop einmal komplett durch die Halle
fahren, langsam drehen und am Ende zum Startpunkt zurückkehren (Loop Closure).

Speichern, solange das Launch noch läuft, aus dem Workspace-Root:

```bash
ros2 run teambot_bringup save_map.sh            # -> teambot_bringup/maps/museum_map.*
colcon build --packages-select teambot_bringup  # damit die Karte auch in install/ liegt
```

Erzeugt `museum_map.pgm/.yaml` (für Nav2 + AMCL) und `museum_map.posegraph/.data` (SLAM Toolbox).

### Lokalisierung auf der gespeicherten Karte (Nav2 Map Server + AMCL)

```bash
ros2 launch teambot_bringup localization.launch.py
```

Startet Simulation, Map Server mit `maps/museum_map.yaml`, AMCL und RViz. AMCL startet an
der Initialpose (0, 0, 0) = Spawnpunkt beim Mapping. Andere Startpose:
`initial_x:=… initial_y:=… initial_yaw:=…` oder zur Laufzeit
`ros2 run teambot_bringup set_initial_pose.sh x y yaw` bzw. „2D Pose Estimate“ in RViz.

### Schnittstelle für die Navigation

| Was | Wert |
|---|---|
| Karte | `teambot_bringup/maps/museum_map.yaml` + `.pgm` (Nav2-Format, im Repo) |
| Pfad im Launch-File | `os.path.join(get_package_share_directory('teambot_bringup'), 'maps', 'museum_map.yaml')` |
| Frames | `map` → `odom` → `base_link` |
| `map` → `odom` | AMCL (`localization.launch.py`), beim Kartieren SLAM Toolbox – nie beide gleichzeitig |
| `odom` → `base_link` | Simulation (Create3 `odom_base_tf_bridge`) |
| Karten-Ursprung | Spawnpunkt beim Mapping = Default aus `sim.launch.py`: Gazebo-Welt x = 13.38, y = −7.11, yaw = 0 |
| Initialpose | Launch-Argumente `initial_x/y/yaw`, Skript `set_initial_pose.sh`, RViz „2D Pose Estimate“ |
| Einbinden | `localization.launch.py` mit `sim:=false map_rviz:=false start_delay:=0.0` |

### Neue Runde (Extra-Schwierigkeit)

1. Simulation läuft weiter. Navigation/Lokalisierung beenden (Strg+C).
2. `ros2 launch teambot_bringup mapping.launch.py sim:=false` → Museum abfahren, zum Startpunkt zurück.
3. `ros2 run teambot_bringup save_map.sh` → überschreibt `museum_map.*`, die alte Karte wird nach
   `maps/archiv/museum_map_<Datum_Uhrzeit>.*` kopiert.
4. Mapping beenden (Strg+C), dann `localization.launch.py sim:=false` bzw. das Navigations-Launch
   neu starten – es lädt automatisch die neue `museum_map.yaml`.

Ohne Neustart der Lokalisierung: `ros2 service call /map_server/load_map nav2_msgs/srv/LoadMap "{map_url: '<pfad>/museum_map.yaml'}"`,
danach `set_initial_pose.sh`.

### Bekannte Punkte

- Das Lidar (gpu_lidar) sieht die **visuelle** Geometrie (`Museum2.dae`), der Roboter kollidiert
  mit der **Kollisions**geometrie (`Museum2collisionfr.dae`). Weichen beide voneinander ab, kann die
  Karte frei zeigen, wo der Roboter trotzdem anstößt (oder umgekehrt).
- Sicherheitskäfig `security_cage_01` (um `museum_vase_02`): hochgefahren (Standard, z = 5 m) ist er
  für das Lidar unsichtbar. Abgesenkt (`cmd_pos -4.8`) steht er ca. 0.2–0.7 m hoch und erscheint als
  Ring mit ca. 1 m Durchmesser im Scan und in jeder Karte, die in diesem Zustand gespeichert wird.
  Die Standardkarte wird mit hochgefahrenem Käfig erstellt; einen abgesenkten Käfig erkennt Nav2
  live über den Scan als Hindernis.
- Lidar-Höhe ca. 0.29 m: alles, was nur darüber ist (z. B. Vitrinenglas auf dünnen Beinen),
  erscheint nicht oder nur als Beine in der Karte.
