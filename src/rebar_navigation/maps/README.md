# Saved maps

Save `slam_toolbox` pose graphs and exported occupancy maps here or in another writable directory.

A localization launch expects the absolute prefix of the serialized pair, without `.posegraph` or `.data`, for example:

```bash
ros2 launch rebar_navigation gazebo_localization.launch.py \
  serialized_map:=$HOME/maps/rebar_site
```
