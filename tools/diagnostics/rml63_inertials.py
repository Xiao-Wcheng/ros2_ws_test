"""Check the six RML63III-B inertials in arm.xacro, or regenerate with --write.

Run from the workspace root with python3 tools/diagnostics/rml63_inertials.py
src/system/robot_description. This offline conversion never changes joint frames.
"""

import argparse
from pathlib import Path
import re
import xml.etree.ElementTree as ET

import numpy as np

from rml63_model_check import project_arm


# RealMan RML63III, link 6 standard B column. These CAD parameters exclude
# the fixed base, tool, camera and mount. Ordered by MDH output frame.
# https://develop.realman-robotics.com/robot/robotParameter/RML63OntologyParameters/
# m (kg), c (mm), L about MDH frame origin (kg mm^2): xx, xy, xz, yy, yz, zz.
LINKS = (
    (1.598, (-12.900, 0.100, -29.800),
     (3150.724, -18.047, -13.564, 4867.960, 6.612, 2833.691)),
    (2.990, (109.800, 0.100, -67.200),
     (16728.188, -17.784, 26077.237, 102753.087, 12.608, 88450.085)),
    (1.357, (14.400, -5.600, -29.400),
     (3116.708, 508.850, -1.031, 4083.881, 3.755, 2455.232)),
    (1.864, (-0.100, -23.000, -236.200),
     (128352.380, -4.255, -52.273, 125960.777, -4630.083, 3681.884)),
    (1.023, (0.100, 32.600, -15.200),
     (3299.439, -1.019, 0.0317, 1008.186, 0.336, 2745.436)),
    (0.107, (-0.506, 0.255, -10.801),
     (50.918, -3.136, -0.699, 47.420, 0.388, 60.350)),
)


def inertial_xml(mass, centre, components):
    """Shift the MDH origin tensor to the link COM and convert to SI units."""
    xx, xy, xz, yy, yz, zz = components
    original = np.array([[xx, xy, xz], [xy, yy, yz], [xz, yz, zz]])
    c = np.array(centre)
    central = original - mass * ((c @ c) * np.eye(3) - np.outer(c, c))
    com_m = c * 1e-3
    inertia = central * 1e-6
    a, b, d = np.linalg.eigvalsh(inertia)
    if not (0 < a and a + b > d):
        raise ValueError('Non-physical RML63 inertia tensor')
    xyz = ' '.join(f'{x:.12f}' for x in com_m)
    keys = ('ixx', 'ixy', 'ixz', 'iyy', 'iyz', 'izz')
    attrs = ' '.join(f'{k}="{x:.12f}"' for k, x in zip(keys, inertia[np.triu_indices(3)]))
    return ('<inertial>\n'
            f'        <origin xyz="{xyz}" rpy="0 0 0"/>\n'
            f'        <mass value="{mass:.3f}"/>\n'
            f'        <inertia {attrs}/>\n'
            '      </inertial>')


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('package', type=Path)
    parser.add_argument('--write', action='store_true',
                        help='Update the six moving link inertials in arm.xacro')
    args = parser.parse_args()
    source = args.package / 'urdf/components/arm.xacro'
    original = source.read_text()
    updated = original
    project_arm(source)  # Verify every MDH frame before applying the data.
    for i, data in enumerate(LINKS, 1):
        # Preserve the original XML and Xacro formatting everywhere else.
        pattern = rf'(<link name="link{i}">\s*)<inertial>.*?</inertial>'
        xml = inertial_xml(*data)
        updated, hits = re.subn(pattern, lambda match: match[1] + xml, updated, flags=re.S)
        if hits != 1:
            raise ValueError(f'Expected one inertial block at the start of link{i}')
    if original != updated:
        if not args.write:
            raise SystemExit('Link inertials differ from III-B. Use --write to regenerate.')
        ET.fromstring(updated)
        if source.read_text() != original:
            raise SystemExit('arm.xacro changed during calculation. Retry.')
        source.write_text(updated)
        print('Updated arm.xacro. Regenerate static URDFs with the package tools/update_urdf.py.')
    print(f'RML63III-B nominal moving links: {sum(x[0] for x in LINKS):.3f} kg')


if __name__ == '__main__':
    main()
