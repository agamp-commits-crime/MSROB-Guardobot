# MSROB Guardobot

Autonomous museum exploration and exhibit security in a **ROS 2 Jazzy / Gazebo Harmonic** simulation using a **TurtleBot4**.


## Project overview

Guardobot is a simulated museum security robot. Its environment contains five fixed exhibition locations, dynamically selected ArUco marker stands, randomized exhibits and five individually controllable security cages. At simulation startup, five of ten marker stands and five of six exhibit models are selected and placed at the exhibition locations. Each marker ID has a predefined monetary value, independent of the model placed beside it.

The project combines museum simulation, SLAM, autonomous exploration, localization, Nav2 navigation, camera-based ArUco detection and a mission controller. The intended autonomous workflow is to discover marked exhibition locations, rank detected exhibits by their associated values, drive to appropriate viewpoints and command the corresponding security cages to lower. A configurable detour mechanism may secure a nearby exhibit on the way to a higher-priority target.

The code also includes a **dummy-perception mode** that publishes configured detections for testing without camera-based ArUco detection. End-to-end runs of the complete chain are reported under *Tests and verification*; reliability is limited by the known limitations below.

## Main features

| Area | Implemented in the repository |
| --- | --- |
| Museum simulation | Gazebo museum world, models, visual and collision geometry |
| Randomized setup | Five selected ArUco stands, five selected exhibits and `~/.ros/museum/current_layout.yaml` |
| Security cages | Five controllable prismatic joints, bridged from ROS 2 to Gazebo |
| Mapping | SLAM Toolbox; manual, frontier-based and fixed-waypoint mapping |
| Map handling | Saved occupancy grid, optional fixed-obstacle corrections, saved robot pose |
| Localization | Nav2 Map Server and AMCL |
| Navigation | Nav2 `NavigateToPose` via a custom ROS 2 navigation wrapper |
| Perception | Camera-based ArUco detection, map-frame observations and RViz markers; alternative dummy publisher |
| Mission | Scouting, value-based exhibit selection, navigation retries, cage commands and mission status |

## Repository structure

```text
MSROB-Guardobot/
├── README.md
├── MUSEUM_INTERFACE.md               # Detailed museum/marker/cage contract
├── scripts/                          # Standalone helper scripts
├── config/                           # Legacy/root-level spawn configuration
├── teambot_bringup/
│   ├── launch/                        # sim, mapping, localization
│   ├── config/                        # SLAM, AMCL, cage bridge, map fixes, values
│   ├── scripts/                       # Randomization, exploration, map management
│   ├── maps/                          # Occupancy map and saved pose
│   ├── models/                        # Museum, exhibits, stands, cages
│   ├── worlds/                        # Gazebo museum world
│   ├── rviz/                          # RViz layouts
│   └── test/                          # Offline frontier simulation
├── teambot_interfaces/               # NavigationGoal / NavigationStatus messages
├── teambot_navigation/
│   ├── launch/navigation.launch.py
│   ├── config/nav2.yaml
│   └── teambot_navigation/            # Navigation node and mission controller
└── teambot_perception/
    ├── config/                        # ArUco and dummy-detection parameters
    └── teambot_perception/            # Detector and dummy publisher
```

## Requirements

The project documentation and ROS packages target:

- **Ubuntu 24.04**
- **ROS 2 Jazzy**
- **Gazebo Harmonic** (`gz sim`)
- TurtleBot4 simulation packages (`turtlebot4_gz_bringup`, `turtlebot4_description`, `turtlebot4_viz`)
- Nav2, SLAM Toolbox, RViz, ROS–Gazebo Bridge and standard ROS interfaces
- Python packages used by the nodes, including PyYAML, NumPy, OpenCV, `cv_bridge`, and TF2
- `gnome-terminal` for the optional teleoperation terminal opened by the simulation launch file

The declared ROS dependencies are in the four `package.xml` files. **TODO:** Verify that all required Ubuntu/ROS packages are covered by the installation procedure below on a fresh machine.

## Installation and build

Create a ROS 2 workspace and clone this repository into its `src` directory:

```bash
source /opt/ros/jazzy/setup.bash
mkdir -p ~/msrob_ws/src
cd ~/msrob_ws/src
git clone https://github.com/agamp-commits-crime/MSROB-Guardobot.git
cd ~/msrob_ws
```

Install available dependencies via `rosdep` (requires `rosdep` to be installed and initialized on the system):

```bash
rosdep install --from-paths src --ignore-src -r -y --rosdistro jazzy
```

The mapping contributor also documents the following explicit dependencies (including SciPy for offline testing):

```bash
sudo apt install ros-jazzy-slam-toolbox ros-jazzy-nav2-map-server \
  ros-jazzy-nav2-amcl ros-jazzy-nav2-lifecycle-manager ros-jazzy-nav2-bringup \
  python3-numpy python3-scipy python3-opencv
```

Build and source the workspace:

```bash
colcon build --symlink-install
source install/setup.bash
```

For **each new terminal**, source the ROS distribution and this workspace before running ROS commands:

```bash
source /opt/ros/jazzy/setup.bash
source ~/msrob_ws/install/setup.bash
```

**TODO:** Test the entire installation and build process from a clean Ubuntu 24.04 environment; document any additional required system packages or manual fixes. The example workspace directory is a convention, not a hardcoded repository requirement.

## Run the project

### Option A — Complete navigation and mission launch

After building, start the integrated launch file:

```bash
ros2 launch teambot_navigation navigation.launch.py
```

By default, this launch is configured to start the simulation, localization (using the included `museum_map.yaml`), Nav2, camera-based ArUco detector, navigation wrapper and mission controller. It also removes the TurtleBot4 dock after startup. The robot's default simulation spawn pose is **Gazebo x = 13.38 m, y = −7.11 m, z = 0.01 m, yaw = 0 rad**.

Useful launch options:

```bash
# Run with configured dummy detections instead of the camera detector:
ros2 launch teambot_navigation navigation.launch.py dummy_perception:=true

# Start navigation components without the autonomous mission controller:
ros2 launch teambot_navigation navigation.launch.py start_mission:=false

# Use nearest-viewpoint scouting rather than the default 'optimal' order:
ros2 launch teambot_navigation navigation.launch.py scout_order:=nearest

# Disable the optional en-route detour logic:
ros2 launch teambot_navigation navigation.launch.py detour_limit:=0.0
```

New navigation launch options:

| Argument | Default | Purpose |
| --- | --- | --- |
| `delayed_nav2` | `true` | Start Nav2 through its lifecycle manager after localization TF becomes available. |
| `start_perception` | `true` | Start the camera detector (when dummy perception is disabled); set false if a detector is already running. |
| `reset_perception` | `true` | Clear accumulated detections at mission startup; set false to retain detections in an existing detector. |
| `view_from_marker` | `false` | Calculate approach poses from detected marker positions rather than using fixed viewpoints for nearby known places. |

Retaining observations requires a detector that remains running and a consistent map frame; the standard mapping launch does not itself start the detector.

Other launch parameters include `scout`, `sim`, `map`, `use_sim_time`, `initial_x`, `initial_y`, `initial_yaw`, `set_initial_pose` and `start_delay`. The default launch uses `dummy_perception:=false`, `scout:=true`, `scout_order:=optimal` and `detour_limit:=2.0`.

**Important:** The dummy configuration contains two fixed vase detections and does not represent the newly randomized exhibits. Use it for component tests, not as evidence of correct live camera detection or complete randomized-world integration.

Five of the full runs reported under *Tests and verification* were started with Option F (`new_round.sh`: frontier mapping, then navigation and mission). One run used this Option A command with the saved map from the repository and secured all five exhibits.

### Option B — Simulation only

```bash
ros2 launch teambot_bringup sim.launch.py
```

This launch generates a randomized world, starts Gazebo, spawns the TurtleBot4, starts the clock and cage ROS–Gazebo bridges, and (by default) opens RViz and teleoperation. To disable the additional windows:

```bash
ros2 launch teambot_bringup sim.launch.py rviz:=false teleop:=false
```


### Option C — Manual mapping

```bash
ros2 launch teambot_bringup mapping.launch.py
```

This starts the museum simulation, TurtleBot4, SLAM Toolbox, RViz and teleoperation. Drive slowly through the museum, past the exhibition locations, and return near the starting point to support loop closure. While mapping is still running, save the map from the workspace root in another sourced terminal:

```bash
cd ~/msrob_ws
ros2 run teambot_bringup save_map.sh
```

The resulting files are written to `teambot_bringup/maps/` in the source checkout. The save script writes the occupancy-grid map (`.pgm`/`.yaml`), a saved pose (`_pose.yaml`) and, if successful, SLAM Toolbox pose-graph data (`.posegraph`/`.data`). It archives earlier maps and applies `config/map_fixes.yaml` by default. To omit the fixed-obstacle corrections:

```bash
MAP_FIXES=0 ros2 run teambot_bringup save_map.sh
```

### Option D — Automatic mapping

```bash
# Frontier-based exploration:
ros2 launch teambot_bringup mapping.launch.py auto:=true

# Predefined waypoint tour instead:
ros2 launch teambot_bringup mapping.launch.py auto:=true strategy:=waypoints
```

The automatic mode runs Nav2 against the live SLAM map, explores the museum, returns toward the start and attempts to save the map. Exploration progress is published on `/mapping/status`, including `MAP_READY` or `MAP_FAILED` terminal status strings.

Frontier selection uses reachable free cells, obstacle-clearance checks and a cost combining path length with frontier size. Thin unknown stripes are filtered by morphological opening; BFS requires at least 0.22 m clearance, goals aim for 0.5 m clearance, and the score is `path length − 0.3 × frontier length`. Stalled goals (30 s without progress) are blacklisted. With `skip_tight_goals: true` (default), goals that cannot meet the clearance requirement are skipped. After two consecutive failures, the robot attempts to retreat to one of its last four safe poses, with `recovery_timeout: 60.0` seconds per retreat goal. If recovery fails, exploration terminates. A failed return to the start also triggers a recovery attempt. The parameters are configured in `teambot_bringup/config/mapping_tour.yaml`.

### Option E — Localization on a saved map

```bash
ros2 launch teambot_bringup localization.launch.py
```

To initialize AMCL from a previously saved mapping pose:

```bash
ros2 launch teambot_bringup localization.launch.py use_saved_pose:=true
```

The transform chain is `map → odom → base_link`. **Do not run SLAM Toolbox and AMCL simultaneously as publishers of `map → odom`.**

### Option F — Start a new mapping/navigation round in an already running simulation

In the first sourced terminal, leave the simulation running:

```bash
ros2 launch teambot_bringup sim.launch.py rviz:=false teleop:=false
```

In another sourced terminal, start from the workspace root:

```bash
cd ~/msrob_ws
ros2 run teambot_bringup new_round.sh
```

The script starts automatic mapping without restarting the museum, checks for a newly saved map, and then launches navigation using that map and saved pose. Optional environment variables include `NAV=0` (mapping only), `STRATEGY=waypoints`, `RVIZ=0` and `NAV_ARGS="..."`. Stop the previous navigation/localization process before beginning a new round. The script warns if the saved pose is more than 1 m from the start; navigation uses the saved pose and the map should be checked in RViz.

The repository includes a saved map (`teambot_bringup/maps/museum_map.*`, created by frontier mapping) so that navigation and mission can be demonstrated without a new mapping run (see Option A and Option E).

## Museum randomization and exhibit values

The simulation generates a new layout on startup using `teambot_bringup/scripts/random_spawn.py`:

- Five distinct marker stands are chosen from IDs **0–9**.
- Five exhibits are chosen from six models: `banana`, `Cat`, `earth`, `gnome`, `Pot01`, `Pot02`.
- Markers and exhibits are assigned independently to five fixed exhibition positions.
- Cage locations are fixed, and each exhibition position has an associated cage.
- The current marker-to-location and marker-to-cage assignment is written to `~/.ros/museum/current_layout.yaml`.

The marker's assigned value comes from `teambot_bringup/config/exhibit_values.yaml`:

| ArUco ID | Value (EUR) | ArUco ID | Value (EUR) |
| ---: | ---: | ---: | ---: |
| 0 | 5,000 | 5 | 30,000 |
| 1 | 10,000 | 6 | 40,000 |
| 2 | 15,000 | 7 | 50,000 |
| 3 | 20,000 | 8 | 75,000 |
| 4 | 25,000 | 9 | 100,000 |

**Marker ID, exhibition position and cage number are not interchangeable.** The current layout file records their assignment. For the full data format, Gazebo-world coordinates and the ROS cage control interface, see [MUSEUM_INTERFACE.md](MUSEUM_INTERFACE.md).

### Exhibition reference positions (map frame)

Coordinates are in metres, relative to the default spawn point (`map_x = gazebo_x − 13.38`, `map_y = gazebo_y + 7.11`).

| Place | Exhibit (x / y) | ArUco stand (x / y) | Pedestal centre (x / y) | Cage |
|---|---|---|---|---|
| 1 | 0.56 / 5.09 | 0.99 / 4.68 | 0.63 / 5.10 | 01 |
| 2 | 8.04 / 4.60 | 7.57 / 4.22 | 8.01 / 4.60 | 02 |
| 3 | 3.88 / −1.33 | 3.48 / −0.88 | 3.86 / −1.31 | 03 |
| 4 | −8.90 / −1.33 | −8.44 / −0.93 | −8.87 / −1.31 | 04 |
| 5 | −6.15 / 4.58 | −5.82 / 4.19 | −6.21 / 4.60 | 05 |

## Perception, navigation and mission

### Camera-based ArUco detection

The `aruco_detector` node in `teambot_perception` detects ArUco markers attached to the exhibition stands, estimates their positions in the `map` frame and reports them to the mission controller. It uses classical computer vision with OpenCV, not an AI-based object detector.

#### Starting the detector

The detector starts automatically with `navigation.launch.py` (`dummy_perception:=false` by default). At mission startup, the mission controller attempts to call `/perception/reset`. With `scout:=true`, it visits exhibition viewpoints to discover the markers.

For standalone testing:

```bash
ros2 run teambot_perception aruco_detector --ros-args \
  --params-file $(ros2 pkg prefix --share teambot_perception)/config/aruco.yaml
```

When running only `sim.launch.py` without a `map` frame, append `-p target_frame:=odom`.

#### Processing pipeline

1. Receive the camera image (320 × 240 pixels) and camera calibration from `/oakd/rgb/preview/image_raw` and `/oakd/rgb/preview/camera_info`.
2. Detect markers and decode their IDs using the `DICT_4X4_50` dictionary, with the legacy `cv2.aruco.detectMarkers` API or the newer `ArucoDetector.detectMarkers` API.
3. Estimate the marker position relative to the camera using the known marker side length of 0.10 m. Use `estimatePoseSingleMarkers` when available, otherwise `cv2.solvePnP` with `SOLVEPNP_IPPE_SQUARE`.
4. Transform each position into the `map` frame using TF at the image timestamp. Measurements wait up to `tf_wait` seconds for the corresponding transform.
5. Average accumulated position measurements for each marker ID. Publish a stand only after at least `min_detections` observations.

#### ROS interfaces

| Interface | Description |
|---|---|
| `/perception/exhibits` | `vision_msgs/msg/Detection3DArray`, target frame `map` by default, complete detection list at 1 Hz |
| Detection fields | `id`: `stand00`–`stand09`; `results[0].hypothesis.class_id`: class; `results[0].pose.pose.position`: position; `results[0].hypothesis.score`: observation count divided by 10, capped at 1 (not a calibrated probability) |
| Marker association | Marker ID N corresponds to `standNN`, as in `random_spawn.py` |
| Values | Class values in `aruco.yaml` are used for perception visualization; the mission controller uses marker-specific monetary values from `teambot_bringup/config/exhibit_values.yaml` for recognized stands |
| `/perception/reset` | `std_srvs/srv/Trigger`: clear accumulated detections and pending measurements |
| `/perception/exhibits_markers` | `visualization_msgs/msg/MarkerArray`: cylinders and labels for RViz |
| `/perception/debug_image` | Camera image with detected marker outlines |

#### Parameters

Configuration: `teambot_perception/config/aruco.yaml`. Some defaults are declared directly in the node.

| Parameter | Default/configured value | Description |
|---|---|---|
| `marker_size` | 0.10 | Marker side length in metres |
| `dictionary` | `DICT_4X4_50` | ArUco dictionary |
| `max_distance` | 3.0 | Maximum accepted detection distance in metres |
| `min_detections` | 3 | Minimum observations before publication |
| `tf_wait` | 3.0 | Maximum wait for the corresponding transform, in simulation seconds when simulation time is enabled (node default) |
| `marker_ids` | 0–9 | Accepted marker IDs |

To reduce false detections, the implementation sets `minMarkerPerimeterRate = 0.1` (reported standard default: 0.03) and `errorCorrectionRate = 0.3` (reported standard default: 0.6).

#### Verification and debugging

```bash
ros2 topic echo /perception/exhibits --once | grep "id: stand"
ros2 run rqt_image_view rqt_image_view
ros2 service call /perception/reset std_srvs/srv/Trigger
```

Select `/perception/debug_image` in `rqt_image_view`. With snapshot saving enabled (default), the first image of each detected ID is saved in `~/perception_snapshots/` for inspection.

**OpenCV compatibility:** The detector selects the legacy API (OpenCV 4.6) or the newer API (4.7+) at runtime. The perception contributor reports equivalent results with OpenCV 4.6 and 5.0. The package descriptions in `package.xml` and `setup.py` now describe the ArUco detector; `exhibits.yaml` explicitly labels the fixed dummy detections as a test-only configuration.

**Reported perception test (13 December 2026):** Automatic mapping using `strategy:=waypoints`, comparing detected positions in the `map` frame against stand reference coordinates:

| Exhibition place | Position deviation |
|---|---:|
| 1 | 3 cm |
| 4 | 8 cm |
| 5 | 7 cm |

The mean of these three reported deviations is 6 cm. False detections with IDs 17 and 37 were rejected by the whitelist. After correcting insufficient lighting, all five stands were detected. These results are specific to the reported test, not a general accuracy guarantee.

### Navigation interface

The custom `teambot_interfaces` package declares `NavigationGoal` (`goal_id`, `PoseStamped`) and `NavigationStatus` (`goal_id`, `status`). The `navigation_node` subscribes to `/navigation/goal`, validates map-frame goals, forwards them to Nav2 `NavigateToPose` and publishes status on `/navigation/status`. It waits for Nav2 and AMCL lifecycle readiness. With `delayed_nav2:=true` (the default), Nav2 autostart is disabled and the navigation node requests lifecycle startup after two consecutive successful `map` to `base_link` TF checks, or after a 90-second wall-clock timeout. If Nav2 does not become active within the configured 60-second timeout, the node attempts lifecycle reset and restart, with a nominal limit of three startup attempts. This is a startup recovery mechanism, not a guarantee of successful localization.

### Mission control

`mission_controller.py` implements the following programmed flow:

1. Wait for a map and attempt to reset the perception state by default (`reset_perception:=true`).
2. **Scout phase:** visit exhibition viewpoints to discover the markers (default), using either a shortest straight-line tour selection or nearest-first selection.
3. **Secure phase:** assign values to detected marker IDs and select targets by descending monetary value. An optional limited detour can prioritize a nearby target en route.
4. Send map-frame navigation goals, retry failed goals up to the configured attempt limit, and skip targets that remain unreachable.
5. Use fixed viewpoints by default or marker-derived approach poses with `view_from_marker:=true`. After successful arrival at a recognized exhibition position, publish a lower command for that position's cage.
6. Publish mission status and finish with counts of secured and skipped objects.

The controller publishes on `/mission/status`. Its implemented status messages include `MISSION_STARTED`, `SCOUTING`, `NAVIGATING`, `OBJECT_SECURED`, `OBJECT_SKIPPED` and `MISSION_COMPLETED`.

**Interpretation caution:** In the implementation, an object becomes *secured* after successful navigation; the code sends a cage command but does not confirm mechanical completion. There is no suspicious-activity recognition or automatic security-threat decision in the inspected mission code.

## Security cage controls

Five cage commands are bridged from ROS 2 to Gazebo. Each uses `std_msgs/msg/Float64` on `/museum/cage_XX/cmd_pos` for `XX = 01...05`.

```bash
# Lower cage 01
ros2 topic pub --once /museum/cage_01/cmd_pos std_msgs/msg/Float64 "{data: -4.8}"

# Raise cage 01
ros2 topic pub --once /museum/cage_01/cmd_pos std_msgs/msg/Float64 "{data: 0.0}"
```

The same pattern applies to cages 02–05. The bridge configuration is `teambot_bringup/config/cage_bridge.yaml`. These are **one-way commands**; there is no position feedback or arrival confirmation from the cage system. See [MUSEUM_INTERFACE.md](MUSEUM_INTERFACE.md) for more details.

## Tests and verification

The existing project documentation reports successful tests of museum world loading, some collisions, random marker/exhibit assignment, layout generation and regeneration, and ROS control of the five security cages. The repository also contains `teambot_bringup/test/frontier_offline_sim.py` for offline exploration testing.

Example offline test commands (from the repository/workspace root; Python dependencies required):

```bash
python3 teambot_bringup/test/frontier_offline_sim.py --png exploration.png
python3 teambot_bringup/test/frontier_offline_sim.py --world rooms
```

Johannes reports the following mapping validation:

- A complete Gazebo exploration run on 14 December 2026 produced the map in `teambot_bringup/maps/`.
- Offline exploration covered 100% of the museum from three different starting points.
- In a separate corridor-and-rooms test world, offline exploration covered 99.6% of the drivable area; a room behind a 0.3 m gap was correctly excluded.

The perception contributor reports deviations of 3, 8 and 7 cm for three reference positions during the waypoint mapping test on 13 December 2026, and detection of all five stands after the lighting correction. See the perception section for details and OpenCV compatibility tests.

These are **reported/documented tests**, not tests independently executed while preparing this README.

**End-to-end runs (navigation / mission, reported by Clemens Berger):** On 15 December 2026 the complete chain (frontier mapping, saved map and pose, delayed Nav2 start, scouting, value-ordered securing with `detour_limit:=2.0`) was run five times in Gazebo using Option F, and a sixth time with only the mission on the saved map (Option A, 304 s real time, no screen recording). Three runs secured all five exhibits and sent the corresponding cage commands. In two runs only four stands were confirmed, because one marker at exhibition place 2 was seen too rarely to be published (`min_detections: 3`); the mission continued with the recognised stands and the cage of the unrecognised stand stayed up. In one run the robot stopped making progress during the securing phase; the laser scan appeared misaligned in RViz, which suggests lost localisation (cause not confirmed). The delayed Nav2 start succeeded in all six runs. The new mapping recovery (retreat to a safe pose, Nav2 restart) was not triggered in these runs, so its effect is not demonstrated. A complete run takes roughly 9-10 minutes of real time including mapping (about 4-6.5 minutes for the mission part, depending on machine load).

## Known limitations

- LiDAR height is approximately 0.19 m; 0.20 m pedestals are only partly observed and are added by map fixes. Narrow passages beside pedestals may remain unexplored because exploration goals require clearance.
- Lowered cages appear as approximately 1.05 m rings in live scans. The docking station is removed during mapping by default (`remove_dock:=false` retains it).
- The map frame is tied to the spawn point; changing it requires revisiting the map, map fixes and mission/perception spawn offsets. SLAM Toolbox and AMCL must not publish `map` to `odom` simultaneously.
- Delayed Nav2 startup can still proceed after a TF timeout and may fail despite recovery attempts.
- **Marker at exhibition place 2 (perception):** In 2 of 6 end-to-end runs one stand at place 2 was seen too rarely (fewer than `min_detections` observations) and was therefore not secured; the mission continues with the recognised stands. Lowering `min_detections` to 2 might help but was not tested.
- **Lost localisation / blocked robot:** In 1 of 3 recorded runs the robot stopped making progress during the securing phase; the scan was visibly misaligned in RViz. High CPU load (screen recording; the control loop dropped to about 8 Hz) is suspected, not confirmed. Re-setting the pose with *2D Pose Estimate* in RViz is the intended manual remedy.
- **Nav2 startup during mapping:** In one run the Nav2 lifecycle startup hung during automatic mapping and the run was aborted. `mapping_tour.py` now restarts Nav2 via the lifecycle manager after `nav2_retry_after` (45 s, up to `nav2_max_retries`); this retry has not been triggered in later runs.
- **Run time:** A full run with frontier mapping takes about 9-10 minutes of real time. For a short demonstration, use a saved map and start only navigation and mission.

- **Limited validation:** Complete autonomous runs were carried out six times in simulation (see *Tests and verification*); three secured all five exhibits. Results depend on marker detection and localisation.
- **No threat detection:** The observed mission implementation ranks and approaches exhibits by configured values; it does not detect suspicious human activity.
- **Cage feedback:** Cage commands are one-way and cages lack physical collision geometry, so a `secured` mission status is not proof of physical containment or successful movement.
- **Live perception dependencies:** ArUco identification requires suitable camera topics, calibration, visibility, sufficient detections and working camera-to-map transforms. Unobserved markers cannot be prioritized.
- **Dummy-perception mismatch:** The included dummy example uses fixed vase positions and should not be interpreted as a live observation of the randomized layout.
- **Static occupancy grid:** A saved LiDAR map omits objects above the LiDAR plane, including some exhibit geometry and raised cages. Lowered cages may appear in live scans but not in the stored map.
- **Visual/collision discrepancies:** The older mapping documentation reports differences up to **0.18 m** at some column pairs between visual and collision geometry. `map_fixes.yaml` corrects known fixed obstacles in the saved map, not in the live exploration map.
- **Simulation speed:** Exploration timeouts use wall time in relevant scripts and may need adjustment when Gazebo runs much slower than real time.
- **Dynamic layout file:** `~/.ros/museum/current_layout.yaml` is overwritten on each simulation startup, describes the initial layout, and does not confirm successful Gazebo loading or later object movements.
- **Fixed viewpoints and locations:** The mission's exhibition viewpoints are defined for the current museum geometry; changing that geometry may require updates.

## Reused components and project contributions

### Reused software and concepts

- **ROS 2 Jazzy**: nodes, topics, services, launch and custom message transport.
- **Gazebo Harmonic** and **TurtleBot4 simulation**: simulated robot/world infrastructure.
- **SLAM Toolbox**: map estimation, with configuration derived from its Jazzy parameter template.
- **Nav2 / AMCL / Map Server**: goal navigation and localization, with project-specific configuration; AMCL parameters are based on TurtleBot4 navigation examples.
- **RViz**, **ros_gz_bridge**, OpenCV ArUco, TF2 and ROS vision messages: visualization, simulation communication and perception primitives.
- **Frontier-based exploration**: concept described by B. Yamauchi (1997); the repository documents additional project-specific filters, reachability checks and target scoring.
- Third-party exhibition meshes, textures and ArUco marker generation credited below.

### Project-specific implementation present in this repository

- Museum environment preparation, collision and SDF configuration, exhibit/stand/cage placement.
- Randomized selection and per-start layout export (`random_spawn.py`).
- The five ROS–Gazebo cage bridges and their interface configuration.
- Automatic mapping tour (`mapping_tour.py`), frontier search (`frontier_search.py`), mapping configuration and obstacle-map correction (`apply_map_fixes.py`).
- Map saving, localization launch files and mapping-to-navigation round script.
- ArUco perception node, dummy perception publisher and corresponding ROS integrations.
- Custom navigation messages, Nav2 wrapper and value-prioritized mission controller.

Johannes identifies the mapping and localization launch files, tuned SLAM/AMCL parameters, frontier search extensions (morphological opening, BFS clearance, goal clearance and scoring, stalled-goal blacklist), map saving and correction scripts, new-round orchestration, initial-pose helper, mapping RViz configuration and offline simulator as his mapping contributions. The team reports comparing m-explore-ros2 without using it.

Clemens Berger identifies the navigation wrapper (`navigation_node.py`), the `NavigationGoal` / `NavigationStatus` interfaces, the integrated `navigation.launch.py` (including the delayed Nav2 start), the Nav2 configuration adaptations, and the mission controller (scouting, value-ordered target selection, en-route detour, navigation retries, cage commands and timing log) as his contributions, together with the mapping robustness fixes in `mapping_tour.py` (log crash, Nav2 restart). Nav2, AMCL and the TurtleBot4 stack are reused.



## AI tool usage

The team reports the following development-time AI usage. The runtime ArUco detector uses classical computer vision, not a learned AI detector.

| Tool | Component / contributor | Actual use | Verification reported |
| --- | --- | --- | --- |
| ChatGPT (OpenAI) | Museum / README contributor | Code assistance for world generation, cage movement and random spawns, explanations of Blender workflows, drafting and revising the README | Not separately documented. |
| Claude (Anthropic) | Mapping / Johannes | Implementation and revising the mapping code, selecting and tuning SLAM Toolbox/AMCL parameters, debugging TF, layout re-randomization and column-pair map offsets, setup guides | Contributor reports running every change in Gazebo on Ubuntu, checking maps in RViz, offline exploration testing and team pull requests. |
| Claude (Anthropic) | Perception | Drafting `aruco_detector.py`, debugging TF extrapolation errors (pending buffer and `tf_wait`) | Contributor reports simulation testing, deviations of 3, 8 and 7 cm, and equivalent results with OpenCV 4.6 and 5.0. |
| Gemini (Google) | Navigation / mission (Clemens Berger) | Brief attempt at the very beginning of the navigation work. | Not helpful; no output was used. |
| ChatGPT (OpenAI) | Navigation / mission (Clemens Berger) | Longer use for the first Nav2 navigation setup and troubleshooting. It did not solve the navigation problem; the conversation ended in repeated requests for more log data. | No ChatGPT output remains in the final code. |
| Claude (Anthropic; Claude Pro, Sonnet 5.5) | Navigation / mission (Clemens Berger) | The logic and design decisions (scout-then-secure flow, value-ordered targets, en-route detour rule, which test runs to perform) came from the team and the contributor. Claude helped with the concrete implementation and revision of `navigation_node.py` and `mission_controller.py`, the delayed Nav2 start, log analysis and debugging, and the recovery fixes in `mapping_tour.py`. | Every change was run in the Gazebo simulation and evaluated from logs of complete runs (timings, secured objects, failures). Results are reported, not independently verified. |

Perception testing also exposed errors not anticipated by the AI: architectural features such as an arch were falsely detected as IDs 16, 17 and 37. The contributor reports resolving these using the ID whitelist (0–9) and stricter detector parameters; IDs 17 and 37 were explicitly rejected in the reported test. Claude incorrectly attributed missing detections at two slots to z-fighting; the contributor identified insufficient lighting as the actual cause.

## Third-party 3D assets and credits

The existing team documentation credits the following externally sourced models; source and license information should be verified before release.

| Asset | Credited author | Source | License stated in previous README | Adaptation |
| --- | --- | --- | --- | --- |
| Banana | Alexander Shulha | [Poly Haven – Bananas](https://polyhaven.com/a/bananas) | CC0 | Adapted for Gazebo |
| Cat statue | Riley Queen | [Poly Haven – Concrete Cat Statue](https://polyhaven.com/a/concrete_cat_statue) | CC0 | Adapted for Gazebo |
| Low Poly Earth | Craig Forster | [Blend Swap – Low Poly Earth](https://blendswap.com/blend/18286) | CC0 | Adapted for Gazebo |
| Garden Gnome | Bhargav Kubal | [Poly Haven – Garden Gnome](https://polyhaven.com/a/garden_gnome) | CC0 | Adapted for Gazebo |
| Vase 01 | Cole | [Gazebo Fuel – Sunken Vase](https://app.gazebosim.org/Cole/fuel/models/Sunken%20Vase) | CC 4.0 | Adapted for Gazebo |
| Vase 02 | Cole | [Gazebo Fuel – Sunken Vase 02](https://app.gazebosim.org/Cole/fuel/models/Sunken%20Vase%2002) | CC 4.0 | Adapted for Gazebo |

ArUco markers were generated using [ArUco Marker Generator](https://chev.me/arucogen/), credited in the previous documentation to Oleg Kalachev and Andrei Korigodski. Third-party assets remain subject to their own licenses.

## References

- B. Yamauchi (1997), *A Frontier-Based Approach for Autonomous Exploration*, CIRA, pp. 146–151, [DOI: 10.1109/CIRA.1997.613851](https://doi.org/10.1109/CIRA.1997.613851).
- S. Macenski and I. Jambrecic (2021), *SLAM Toolbox: SLAM for the dynamic world*, Journal of Open Source Software 6(61), [DOI: 10.21105/joss.02783](https://doi.org/10.21105/joss.02783).
- [SLAM Toolbox](https://github.com/SteveMacenski/slam_toolbox) — upstream mapping configuration.
- [TurtleBot4 repository](https://github.com/turtlebot/turtlebot4) — upstream navigation parameter reference.
- [Nav2 documentation](https://docs.nav2.org/).
- [m-explore-ros2](https://github.com/robo-friends/m-explore-ros2) — evaluated in earlier project documentation, **not used** as the exploration implementation.

## Backup demonstration video

https://cloud.technikum-wien.at/s/Z6GcPEQ7L6RFqnE

Sped-up compilation of complete runs (frontier mapping followed by the mission, random exhibit placement). Screen capture of Gazebo, RViz and the terminal.
In the last run one cage stays up because one marker was not confirmed (see Known limitations).

## Additional documentation

- [Museum simulation interface](MUSEUM_INTERFACE.md) — randomized layout, marker values, cage topics and museum-world positions.
- Package-specific parameters and source files are located in the directories listed under [Repository structure](#repository-structure).
