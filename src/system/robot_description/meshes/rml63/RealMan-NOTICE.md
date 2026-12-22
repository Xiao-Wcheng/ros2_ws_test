# RealMan RML63III-B geometry

Copyright 2024 realman-robotics. The original geometry and the derived visual partitions are distributed under the [Apache License 2.0](LICENSE-RealMan.txt).

The [source manifest](realman-source.json) records upstream paths and hashes for the standard B variant of [RealMan ROS 2 Humble](https://github.com/RealManRobot/ros2_rm_robot/tree/5f6c295d4f181c8428302e211e9cb53a4c3983bf/rm_description/meshes/rm_63_III_arm).

- The unmodified upstream meshes `base_link.STL` and `link1.STL` through `link6.STL` retain their original names and bytes.
- G-Robot split the six moving links into 21 color regions in `link*_*.STL`. The derived files preserve the original surfaces in metres and use the same local frames as the source meshes. To reproduce them, run `python3 tools/rml63_finish.py` from the `robot_description` package directory with NumPy and SciPy installed. The script writes only the derived STL files.
- The [chassis mesh](../base.STL) comes from BZ-00, with the old fixed arm housing removed. G-Robot seats the RealMan base directly on the support plate and names that fixed frame `rml63_base_nominal`.
- G-Robot uses the [manufacturer's MDH and link dynamics tables](https://develop.realman-robotics.com/robot/robotParameter/RML63OntologyParameters/). The source manifest also identifies the upstream Xacro used to check the joint frames.
