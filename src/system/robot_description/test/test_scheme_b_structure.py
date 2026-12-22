"""Structural tests for the modular Scheme B robot description."""

from pathlib import Path
import xml.etree.ElementTree as ET

import yaml


PACKAGE = Path(__file__).resolve().parents[1]
URDF = PACKAGE / "urdf"
CONFIG = PACKAGE / "config"


def read(path: Path) -> str:
    """Return UTF-8 file contents."""
    return path.read_text(encoding="utf-8")


def test_modular_xacro_entry_point_exists_and_includes_components():
    entry = URDF / "robot.urdf.xacro"
    text = read(entry)
    for fragment in (
        "common/materials.xacro",
        "components/base.xacro",
        "components/chassis_equipment.xacro",
        "components/binding_mechanism.xacro",
        "components/arm.xacro",
        "components/sensors.xacro",
        "components/wrist_camera.xacro",
        "components/binding_gun.xacro",
        "gazebo/gazebo_properties.xacro",
        "gazebo/gazebo_sensors.xacro",
        "control/arm.ros2_control.xacro",
    ):
        assert fragment in text
    assert "use_arm_control" in text
    assert "use_robot_collision" in text


def test_all_description_sources_use_portable_mesh_paths():
    candidates = list(URDF.rglob("*.xacro")) + list(URDF.rglob("*.urdf"))
    assert candidates
    for path in candidates:
        text = read(path)
        assert "file:///home/" not in text, path
        for mesh in ET.fromstring(text).iter("mesh"):
            assert mesh.get("filename", "").startswith("package://robot_description/meshes/"), path


def test_arm_has_six_controlled_joints_and_tool_frames():
    arm_text = read(URDF / "components" / "arm.xacro")
    for index in range(1, 7):
        assert f'name="joint{index}"' in arm_text
        link = ET.fromstring(arm_text).find(f".//link[@name='link{index}']")
        meshes = link.findall('visual/geometry/mesh')
        assert meshes and all((PACKAGE / m.get('filename').split('robot_description/', 1)[1]).is_file()
                              for m in meshes)
    assert 'name="tool0"' in arm_text
    gun_text = read(URDF / "components" / "binding_gun.xacro")
    assert 'name="binding_tip_link"' in gun_text
    assert 'name="link6_to_tool0"' in arm_text
    assert 'name="mount_to_binding_gun"' in gun_text
    assert 'name="binding_gun_to_tip"' in gun_text


def test_ros2_control_separates_commanded_arm_from_state_only_joints():
    text = read(URDF / "control" / "arm.ros2_control.xacro")
    for name in [f"joint{i}" for i in range(1, 7)]:
        block = text.split(f'<joint name="{name}">', 1)[1].split("</joint>", 1)[0]
        assert '<command_interface name="position"' in block
        assert '<state_interface name="position"' in block
        assert '<state_interface name="velocity"' in block
    for name in ["J-lun1", "J-lun2", "J-lun3", "J-lun4", "J-DG1", "J-qigang"]:
        block = text.split(f'<joint name="{name}">', 1)[1].split("</joint>", 1)[0]
        assert "command_interface" not in block
        assert '<state_interface name="position"' in block


def test_controller_and_home_yaml_are_consistent():
    controller = yaml.safe_load(read(CONFIG / "arm_controllers.yaml"))
    home = yaml.safe_load(read(CONFIG / "arm_home.yaml"))
    expected = [f"joint{i}" for i in range(1, 7)]
    params = controller["arm_controller"]["ros__parameters"]
    assert params["joints"] == expected
    assert all(name in params["constraints"] for name in expected)
    assert params["command_interfaces"] == ["position"]
    assert params["state_interfaces"] == ["position", "velocity"]
    home_params = home["arm_home_publisher"]["ros__parameters"]
    assert home_params["joint_names"] == expected
    assert len(home_params["positions"]) == 6
    assert max(map(abs, home_params["positions"])) < home_params["move_duration_sec"] * 1.0


def test_sensor_fragments_keep_verified_topics_and_frames():
    text = read(URDF / "gazebo" / "gazebo_sensors.xacro")
    assert "~/out:=/scan_raw" in text
    assert "<frame_name>laser_link</frame_name>" in text
    assert "~/out:=/imu/data" in text
    assert "<frame_name>imu_link</frame_name>" in text
    assert "<update_rate>10</update_rate>" in text
    assert "<update_rate>50</update_rate>" in text


def test_static_compatibility_urdf_remains_well_formed():
    root = ET.parse(URDF / "robot_full_abs.urdf").getroot()
    links = {link.get("name") for link in root.findall("link")}
    assert {"base", "laser_link", "imu_link"}.issubset(links)


def test_component_joint_tree_has_one_root_and_no_dangling_links():
    xacro_ns = {"xacro": "http://www.ros.org/wiki/xacro"}
    component_paths = [
        URDF / "components" / "base.xacro",
        URDF / "components" / "chassis_equipment.xacro",
        URDF / "components" / "binding_mechanism.xacro",
        URDF / "components" / "arm.xacro",
        URDF / "components" / "sensors.xacro",
        URDF / "components" / "wrist_camera.xacro",
        URDF / "components" / "binding_gun.xacro",
    ]
    links = set()
    joints = []
    for path in component_paths:
        macro = ET.parse(path).getroot().find("xacro:macro", xacro_ns)
        for link in macro.findall("link"):
            name = link.get("name")
            assert name not in links
            links.add(name)
        joints.extend(macro.findall("joint"))

    children = set()
    for joint in joints:
        parent = joint.find("parent").get("link")
        child = joint.find("child").get("link")
        assert parent in links, (joint.get("name"), parent)
        assert child in links, (joint.get("name"), child)
        assert child not in children, child
        children.add(child)

    assert links - children == {"base"}
    assert len(links) == 38
    assert len(joints) == 37


def test_xacro_sources_use_only_humble_compatible_control_tags():
    text = "\n".join(read(path) for path in URDF.rglob("*.xacro"))
    assert "<xacro:for" not in text
    assert "libgazebo_ros2_control.so" in text
    assert "gazebo_ros2_control/GazeboSystem" in text
