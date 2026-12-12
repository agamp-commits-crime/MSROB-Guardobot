import random
import yaml
import tempfile
import xml.etree.ElementTree as ET
from pathlib import Path


# ==========================================
# FIXED STAND POSITIONS
# ==========================================

STAND_POSITIONS = [
    (14.37, -2.43, 0.2, 0, 0, 0),
    (20.95, -2.89, 0.2, 0, 0, -1.59),
    (16.86, -7.99, 0.2, 0, 0, 3.02),
    (4.94, -8.04, 0.2, 0, 0, 1.54),
    (7.56, -2.92, 0.2, 0, 0, 0),
]


# ==========================================
# FIXED EXHIBIT POSITIONS
# ==========================================

EXHIBIT_POSITIONS = [
    (13.94, -2.02, 0.2, 0, 0, 0),
    (21.42, -2.51, 0.2, 0, 0, -1.59),
    (17.26, -8.44, 0.2, 0, 0, 3.02),
    (4.48, -8.44, 0.2, 0, 0, 1.54),
    (7.23, -2.53, 0.2, 0, 0, 0),
]


# ==========================================
# CONFIGURATION
# ==========================================

MAX_STANDS = 5

# Enable later when all exhibits are ready
RANDOMIZE_EXHIBITS = True

EXHIBIT_MODELS = [
    "model://banana",
    "model://Cat",
    "model://earth",
    "model://gnome",
    "model://Pot01",
    "model://Pot02",
]


# ==========================================
# HELPER FUNCTION
# ==========================================

def add_model(world, uri, name, pose):

    include = ET.SubElement(world, "include")

    ET.SubElement(include, "uri").text = uri
    ET.SubElement(include, "name").text = name

    ET.SubElement(include, "pose").text = " ".join(
        str(value) for value in pose
    )


# ==========================================
# RANDOM WORLD GENERATION
# ==========================================

def generate_random_world(package_path):

    package_path = Path(package_path)

    original_world = (
        package_path / "worlds" / "museum_world.sdf"
    )

    tree = ET.parse(original_world)
    root = tree.getroot()
    world = root.find("world")

    if world is None:
        raise RuntimeError("No world found in SDF file")

    # Remove existing stand includes

    for include in list(world.findall("include")):

        uri = include.findtext("uri", "").strip()

        if uri.startswith("model://stands/"):
            world.remove(include)

    # Detect available stand models automatically

    stands_directory = (
        package_path / "models" / "stands"
    )

    available_stands = sorted([
        folder.name
        for folder in stands_directory.iterdir()
        if folder.is_dir()
        and (folder / "model.config").is_file()
        and (folder / "model.sdf").is_file()
    ])

    # Select up to five different stands

    number_of_stands = min(
        MAX_STANDS,
        len(available_stands),
        len(STAND_POSITIONS)
    )

    selected_stands = random.sample(
        available_stands,
        number_of_stands
    )

    selected_slots = random.sample(
        range(len(STAND_POSITIONS)),
        number_of_stands
    )

    print("\n========== RANDOM SPAWN ==========")

    # Spawn selected stands

    for stand, slot in zip(
        selected_stands,
        selected_slots
    ):

        add_model(
            world,
            f"model://stands/{stand}",
            stand,
            STAND_POSITIONS[slot]
        )

        print(
            f"{stand} -> Position {slot + 1}",
            flush=True
        )

    exhibits_by_slot = {}

    # Random exhibit distribution

    if RANDOMIZE_EXHIBITS:

        for include in list(world.findall("include")):

            uri = include.findtext("uri", "").strip()

            if uri in EXHIBIT_MODELS:
                world.remove(include)

        number_of_exhibits = min(
            len(EXHIBIT_MODELS),
            len(EXHIBIT_POSITIONS)
        )

        selected_exhibits = random.sample(
            EXHIBIT_MODELS,
            number_of_exhibits
        )

        exhibit_slots = random.sample(
            range(len(EXHIBIT_POSITIONS)),
            number_of_exhibits
        )

        for index, (uri, slot) in enumerate(
            zip(selected_exhibits, exhibit_slots)
        ):

            exhibits_by_slot[slot] = uri

            add_model(
                world,
                uri,
                f"random_exhibit_{slot + 1:02d}",
                EXHIBIT_POSITIONS[slot]
            )

            print(
                f"{uri} -> Position {slot + 1}",
                flush=True
            )

    print("==================================\n")


    # CURRENT LAYOUT EXPORT

    layout = {
        "world": "museum_world",
        "coordinate_frame": "gazebo_world",
        "markers": {}
    }

    for stand, slot in zip(selected_stands, selected_slots):

        marker_id = int(stand.replace("stand", ""))
        position_id = slot + 1

        stand_pose = STAND_POSITIONS[slot]
        exhibit_pose = EXHIBIT_POSITIONS[slot]

        cage_name = f"security_cage_{position_id:02d}"

        layout["markers"][marker_id] = {
            "stand": stand,
            "position": position_id,

            "stand_pose": {
                "x": stand_pose[0],
                "y": stand_pose[1],
                "z": stand_pose[2],
                "roll": stand_pose[3],
                "pitch": stand_pose[4],
                "yaw": stand_pose[5]
            },

            "exhibit_model": exhibits_by_slot.get(slot),

            "exhibit_pose": {
                "x": exhibit_pose[0],
                "y": exhibit_pose[1],
                "z": exhibit_pose[2],
                "roll": exhibit_pose[3],
                "pitch": exhibit_pose[4],
                "yaw": exhibit_pose[5]
            },

            "cage": cage_name,

            "cage_pose": {
                "x": exhibit_pose[0],
                "y": exhibit_pose[1],
                "z": 5.0,
                "roll": 0.0,
                "pitch": 0.0,
                "yaw": 0.0
            },

            "cage_gz_topic": (
                f"/model/{cage_name}/joint/cage_joint/0/cmd_pos"
            ),

            "cage_ros_topic": (
                f"/museum/cage_{position_id:02d}/cmd_pos"
            )
        }

    layout_directory = Path.home() / ".ros" / "museum"
    layout_directory.mkdir(parents=True, exist_ok=True)

    layout_file = layout_directory / "current_layout.yaml"
    temporary_file = layout_directory / "current_layout.yaml.tmp"

    with temporary_file.open("w", encoding="utf-8") as file:
        yaml.safe_dump(
            layout,
            file,
            sort_keys=False,
            allow_unicode=True
        )

    temporary_file.replace(layout_file)

    print(f"Current layout saved: {layout_file}", flush=True)

    # Save generated world in temporary directory

    temporary_directory = Path(
        tempfile.mkdtemp(prefix="museum_sim_")
    )

    random_world = (
        temporary_directory / "museum_world_random.sdf"
    )

    ET.indent(tree, space="  ")

    tree.write(
        random_world,
        encoding="utf-8",
        xml_declaration=True
    )

    return str(random_world)
