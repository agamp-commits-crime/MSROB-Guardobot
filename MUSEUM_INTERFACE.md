# Museum Simulation Interface

## 1. Overview

The museum simulation provides the environment and infrastructure
for the Guardobot security robot.

The simulation includes:

- Museum building with collision geometry
- Six different exhibit models
- Ten ArUco marker stands (IDs 0-9)
- Five fixed exhibition positions
- Randomized exhibit and marker distribution
- Five independently controllable security cages
- Automatic ROS 2 / Gazebo bridge
- Permanent exhibit value configuration
- Dynamic marker, exhibit and cage assignment

## 2. Simulation Startup

Requirements:

- Ubuntu 24.04
- ROS 2 Jazzy
- Gazebo Harmonic
- TurtleBot4 simulation packages

Build and launch:

```bash
cd ~/turtlebot4_ws
source /opt/ros/jazzy/setup.bash
colcon build --symlink-install
source install/setup.bash
ros2 launch teambot_bringup sim.launch.py
```

The randomized museum world and the cage bridge are
initialized automatically.

## 3. Randomization

At every simulation startup:

- Five out of ten ArUco stands are randomly selected.
- Five out of six exhibit models are randomly selected.
- Both groups are independently assigned to five fixed positions.
- Every exhibition position has one marker, one exhibit and one cage.
- Security cage positions remain fixed.

Available exhibit models:

- banana
- Cat
- earth
- gnome
- Pot01
- Pot02

Randomization script:

`teambot_bringup/scripts/random_spawn.py`

## 4. ArUco Marker Values

Configuration file:

`teambot_bringup/config/exhibit_values.yaml`

Each ArUco marker ID has a predefined monetary value in EUR.

| Marker ID | Value (EUR) |
|-----------|------------:|
| 0 | 5000 |
| 1 | 10000 |
| 2 | 15000 |
| 3 | 20000 |
| 4 | 25000 |
| 5 | 30000 |
| 6 | 40000 |
| 7 | 50000 |
| 8 | 75000 |
| 9 | 100000 |

The value belongs to the marker ID, not to the exhibit mesh
or exhibition position.

Values can be modified in the configuration file.

## 5. Dynamic Museum Layout

The following file is generated automatically at every
simulation startup:

`~/.ros/museum/current_layout.yaml`

It contains the current assignment of all five active markers.

Each marker entry contains:

- Marker ID
- Stand model name
- Exhibition position number
- Stand pose
- Exhibit model
- Exhibit pose
- Security cage name
- Initial security cage pose
- Gazebo command topic
- ROS 2 command topic

Example:

```yaml
world: museum_world
coordinate_frame: gazebo_world
markers:
  7:
    stand: stand07
    position: 1
    exhibit_model: model://earth
    cage: security_cage_01
    cage_ros_topic: /museum/cage_01/cmd_pos
```

The actual file also contains the complete pose information.

IMPORTANT:

The marker ID does not correspond directly to the cage number.
Always use the current layout file to determine the assigned cage.

The layout file describes the generated initial world.
It does not track subsequent object movements.

## 6. Exhibition Positions

All coordinates are expressed in the Gazebo world frame.
Distances are in meters and angles are in radians.

| Position | Stand X | Stand Y | Exhibit X | Exhibit Y | Cage |
|----------|--------:|--------:|----------:|----------:|------|
| 1 | 14.37 | -2.43 | 13.94 | -2.02 | 01 |
| 2 | 20.95 | -2.89 | 21.42 | -2.51 | 02 |
| 3 | 16.86 | -7.99 | 17.26 | -8.44 | 03 |
| 4 | 4.94 | -8.04 | 4.48 | -8.44 | 04 |
| 5 | 7.56 | -2.92 | 7.23 | -2.53 | 05 |

A coordinate transformation may be required when using
these positions with the ROS 2 map frame.

## 7. Security Cage ROS 2 Interface

All five cages can be controlled independently.

Message type:

`std_msgs/msg/Float64`

| Cage | ROS 2 Topic |
|------|-------------|
| 01 | /museum/cage_01/cmd_pos |
| 02 | /museum/cage_02/cmd_pos |
| 03 | /museum/cage_03/cmd_pos |
| 04 | /museum/cage_04/cmd_pos |
| 05 | /museum/cage_05/cmd_pos |

Command values:

| Value | Action |
|------:|--------|
| -4.8 | Lower cage |
| 0.0 | Raise cage |

The command represents the relative prismatic joint
position in meters.

Initial cage height: 5.0 m

Nominal lowered cage height: 0.2 m

Example: Lower cage 01

```bash
ros2 topic pub --once /museum/cage_01/cmd_pos \
std_msgs/msg/Float64 "{data: -4.8}"
```

Example: Raise cage 01

```bash
ros2 topic pub --once /museum/cage_01/cmd_pos \
std_msgs/msg/Float64 "{data: 0.0}"
```

## 8. ROS 2 / Gazebo Bridge

Bridge configuration:

`teambot_bringup/config/cage_bridge.yaml`

Bridge node:

`/cage_bridge`

The bridge starts automatically through:

`teambot_bringup/launch/sim.launch.py`

Communication direction:

ROS 2 -> Gazebo

Message conversion:

`std_msgs/msg/Float64` -> `gz.msgs.Double`

## 9. Python Integration Example

The following function retrieves the monetary value,
exhibit position and assigned cage topic for a detected marker.

```python
import yaml
from pathlib import Path
from ament_index_python.packages import get_package_share_directory


def get_exhibit_info(marker_id):

    package_path = Path(
        get_package_share_directory("teambot_bringup")
    )

    values_path = package_path / "config/exhibit_values.yaml"

    layout_path = (
        Path.home() / ".ros/museum/current_layout.yaml"
    )

    with values_path.open() as file:
        values = yaml.safe_load(file)

    with layout_path.open() as file:
        layout = yaml.safe_load(file)

    marker_id = int(marker_id)

    marker = layout["markers"].get(marker_id)

    if marker is None:
        return None

    value = values["marker_values"].get(marker_id)

    if value is None:
        return None

    return {
        "marker_id": marker_id,
        "value": value,
        "currency": values["currency"],
        "position": marker["position"],
        "stand_pose": marker["stand_pose"],
        "exhibit_pose": marker["exhibit_pose"],
        "exhibit_model": marker["exhibit_model"],
        "cage": marker["cage"],
        "cage_topic": marker["cage_ros_topic"]
    }
```

The robot can use the returned cage topic to create a
Float64 publisher and send the required position command.

Publishers should be kept alive and the connection to the
bridge should be established before sending commands.

## 10. Intended Robot Workflow

1. Detect an ArUco marker using the robot camera.
2. Extract the marker ID.
3. Retrieve the monetary value from exhibit_values.yaml.
4. Retrieve the current assignment from current_layout.yaml.
5. Determine the monitoring priority.
6. Monitor the assigned exhibition area.
7. Detect suspicious activity.
8. Send a command to the assigned security cage.

Robot perception, navigation, monitoring and security
decision logic are separate from the museum infrastructure.

## 11. Known Limitations

- Security cages intentionally have no physical collision geometry.
- Cages provide visual protection, not physical containment.
- The cage bridge does not provide position feedback.
- Sending a command does not confirm that a cage reached its target.
- Cage movement duration depends on the simulation real-time factor.
- The dynamic layout file is stored locally on the simulation host.
- A robot node on another computer requires access to the layout data.
- The layout file is overwritten at every simulation startup.
- The layout file does not confirm that Gazebo successfully loaded
  every generated model.
- Camera-based ArUco detection and autonomous security logic
  still require integration and testing.

## 12. Validation Status

Tested successfully:

- Randomized marker selection and placement
- Randomized exhibit selection and placement
- Dynamic layout generation
- Layout regeneration after simulation restart
- Automatic cage bridge startup
- ROS 2 control of all five security cages
- Raising and lowering all five security cages

Remaining integration tasks:

- Camera-based ArUco detection
- Navigation and monitoring logic
- Automatic cage activation
- Full autonomous system validation

