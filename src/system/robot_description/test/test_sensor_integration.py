#!/usr/bin/env python3
"""Structural tests for lidar and IMU integration in the active Xacro model."""

from pathlib import Path
import unittest
import xml.etree.ElementTree as ET


PACKAGE = Path(__file__).resolve().parents[1]
SENSOR_COMPONENT = PACKAGE / "urdf" / "components" / "sensors.xacro"
GAZEBO_SENSORS = PACKAGE / "urdf" / "gazebo" / "gazebo_sensors.xacro"
XACRO = {"xacro": "http://www.ros.org/wiki/xacro"}


class SensorUrdfTest(unittest.TestCase):
    @classmethod
    def setUpClass(cls):
        cls.component_root = ET.parse(SENSOR_COMPONENT).getroot()
        cls.gazebo_root = ET.parse(GAZEBO_SENSORS).getroot()
        cls.component_macro = cls.component_root.find("xacro:macro", XACRO)
        cls.gazebo_macro = cls.gazebo_root.find("xacro:macro", XACRO)

    def test_sensor_links_and_fixed_joints_exist(self):
        links = {
            element.get("name")
            for element in self.component_macro.findall("link")
        }
        self.assertIn("laser_link", links)
        self.assertIn("imu_link", links)

        joints = {
            element.get("name"): element
            for element in self.component_macro.findall("joint")
        }
        self.assertEqual(joints["base_to_laser_joint"].get("type"), "fixed")
        self.assertEqual(joints["base_to_imu_joint"].get("type"), "fixed")

    def test_lidar_plugin_uses_unified_raw_topic(self):
        sensor = self.gazebo_macro.find(
            ".//gazebo[@reference='laser_link']/sensor[@name='lidar_sensor']"
        )
        self.assertIsNotNone(sensor)
        self.assertEqual(sensor.get("type"), "ray")
        self.assertEqual(sensor.findtext("update_rate"), "10")
        self.assertEqual(sensor.findtext("./ray/scan/horizontal/samples"), "720")
        self.assertEqual(
            sensor.findtext("./plugin/ros/remapping"),
            "~/out:=/scan_raw",
        )
        self.assertEqual(sensor.findtext("./plugin/frame_name"), "laser_link")

    def test_imu_plugin_uses_unified_topic(self):
        sensor = self.gazebo_macro.find(
            ".//gazebo[@reference='imu_link']/sensor[@name='imu_sensor']"
        )
        self.assertIsNotNone(sensor)
        self.assertEqual(sensor.get("type"), "imu")
        self.assertEqual(sensor.findtext("update_rate"), "50")
        self.assertEqual(
            sensor.findtext("./plugin/ros/remapping"),
            "~/out:=/imu/data",
        )
        self.assertEqual(sensor.findtext("./plugin/frame_name"), "imu_link")
        self.assertEqual(
            sensor.findtext("./plugin/initial_orientation_as_reference"),
            "false",
        )

    def test_sensor_frames_point_forward_along_robot_positive_y(self):
        joints = {
            element.get("name"): element
            for element in self.component_macro.findall("joint")
        }
        for name in ("base_to_laser_joint", "base_to_imu_joint"):
            origin = joints[name].find("origin")
            self.assertIsNotNone(origin)
            yaw = float(origin.get("rpy").split()[2])
            self.assertAlmostEqual(yaw, 1.57079632679, places=8)


if __name__ == "__main__":
    unittest.main()
