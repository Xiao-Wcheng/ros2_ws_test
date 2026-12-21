#!/usr/bin/env python3
"""Rebuild portable static snapshots from the active Xacro with default calibration."""
from pathlib import Path
import xml.etree.ElementTree as ET

import xacro


PACKAGE = Path(__file__).resolve().parents[1]
URDF = PACKAGE / 'urdf'


def snapshot(name, collision):
    model = xacro.process_file(str(URDF / 'robot.urdf.xacro'), mappings={
        'controllers_file': str(PACKAGE / 'config/arm_controllers.yaml'),
        'calibration_file': str(PACKAGE / 'config/assembly_calibration.yaml'),
        'use_arm_control': 'false',
        'use_robot_collision': collision,
    })
    root = ET.fromstring(model.toxml())
    if name == 'robot.urdf':
        for gazebo in root.findall('gazebo'):
            root.remove(gazebo)
    root.insert(0, ET.Comment(' Generated from robot.urdf.xacro by tools/update_urdf.py. '))
    ET.indent(root, space='  ')
    target = URDF / name
    target.write_bytes(ET.tostring(root, encoding='utf-8', xml_declaration=True) + b'\n')


if __name__ == '__main__':
    snapshot('robot.urdf', 'true')
    snapshot('robot_full_abs.urdf', 'false')
