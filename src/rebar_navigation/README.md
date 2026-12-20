# rebar_navigation

本包把参考导航工程中的二维激光建图、定位和栅格搜索思路，改造成适合当前钢筋绑扎机器人底盘的 ROS 2 Humble 功能包。

## 真机与仿真接口

真机入口 `real_robot.launch.py` 运行 `execute_real` 与 S7 桥。指令走 `/plc/cart_command` 并带有非零请求编号，完成事件必须与当前动作匹配。真机运行时不得同时开启手动桥或第二个 S7 桥。通信细节见仓库内 `src/cart_control/README.md`。

以下避障管理器、`/cart_command` 和 `/detour_path` 说明针对仿真。仿真和真机仍有共用的传感器话题及任务服务，须分开 ROS 域。仿真的即时停车行为不适用于真机。

## 仿真设计边界

当前底盘不能旋转，也不能同时执行 X、Y 两轴运动。因此本包：

- 使用 `slam_toolbox` 处理 `/scan`、`/odom` 和 TF，提供 `/map` 与 `map -> odom`；
- 保持现有 `/scan_raw -> lidar_self_filter.py -> /scan` 雷达链，本阶段不改机械臂遮挡扇区；
- 在 `odom` 中累计已观测空间，同时对当前动态障碍后方做短距离遮挡保护，避免历史自由区穿过新障碍；
- 使用四邻域 A*，只生成 `+X/-X/+Y/-Y` 正交路径；
- 发布临时绕障路径 `/detour_path`，不发布 `/cmd_vel`；
- 不直接发布 `/cart_command`。唯一的 `/cart_command` 发布者仍是 `rebar_coverage` 的路径执行节点；
- 原覆盖路线始终保留，绕障结束后回到障碍物另一侧的原路线安全点，再继续未完成任务。

## 主要接口

### 输入

| 话题 | 类型 | 用途 |
|---|---|---|
| `/scan` | `sensor_msgs/msg/LaserScan` | 已过滤的二维雷达，使用传感器 QoS |
| `/odom` | `nav_msgs/msg/Odometry` | 当前位置与速度 |
| `/map` | `nav_msgs/msg/OccupancyGrid` | 可选静态地图障碍与已知自由空间 |
| `/coverage_state` | `std_msgs/msg/String` | `STATE:coverage` 或 `STATE:detour` |
| `/coverage_active_segment` | `nav_msgs/msg/Path` | 当前正在执行的正交线段 |
| `/coverage_original_segment` | `nav_msgs/msg/Path` | 绕障期间不可丢失的原覆盖线段 |

### 输出

| 话题 | 类型 | 用途 |
|---|---|---|
| `/detour_path` | `nav_msgs/msg/Path` | 发送给覆盖执行器的正交临时路径 |
| `/rebar_navigation/state` | `std_msgs/msg/String` | 当前避障状态 |
| `/rebar_navigation/local_grid` | `nav_msgs/msg/OccupancyGrid` | RViz 调试用滚动局部栅格 |
| `/rebar_navigation/footprint` | `geometry_msgs/msg/PolygonStamped` | HOME 姿态规划安全外廓 |
| `/rebar_navigation/safety_corridor` | `geometry_msgs/msg/PolygonStamped` | 当前方向动态停车保护区域 |
| `/rebar_navigation/safety_status` | `std_msgs/msg/String` | 雷达新鲜度、hazard、净空与 lookahead 诊断 |

本包调用 `/coverage_pause` 与 `/coverage_resume`，但不会绕过覆盖执行器直接驱动底盘。

## 已采用的初始安全参数

HOME 姿态实测后加 0.10 m 固定余量：

```text
X: -0.4379 m ～ +0.8447 m
Y: -0.4325 m ～ +0.4325 m
```

当前仿真配置的动态额外余量为 0.10 m；安全检查 20 Hz，并结合当前速度、反应时间、制动距离和固定缓冲生成动态停车包络。障碍出现后先暂停并确认底盘真正停住，再等待 5 s；连续清空 1 s 则恢复，否则开始绕行。局部栅格以 1 Hz 发布，窗口为 6 m。配置 `unknown_is_blocked: false` 允许栅格搜索考虑未知区域，不能用来判定真机通道安全。

## 启动入口

仅启动避障节点：

```bash
ros2 launch rebar_navigation avoidance.launch.py
```

启动现有 Gazebo、覆盖执行器和避障：

```bash
ros2 launch rebar_navigation gazebo_avoidance.launch.py
```

启动 Gazebo、避障、建图和 RViz：

```bash
ros2 launch rebar_navigation gazebo_mapping.launch.py
```

完整“停车 → 等待 → 正交绕障 → 回归原覆盖路线”验收：

```bash
ros2 launch rebar_navigation gazebo_navigation_demo.launch.py
```

该入口会自动在第一段 +Y 路线上放置一个不会与出生 footprint 重叠的测试障碍。离线测试覆盖执行器和接口逻辑，不含实机停车验收。

加载序列化位姿图定位：

```bash
ros2 launch rebar_navigation gazebo_localization.launch.py \
  serialized_map:=/absolute/path/rebar_site
```

环境及验证命令见工作空间根目录的 `README.md`。
