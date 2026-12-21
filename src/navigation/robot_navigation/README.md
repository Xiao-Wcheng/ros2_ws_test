# robot_navigation

本包提供 ROS 2 Humble 下的二维激光建图、定位、正交路径规划和仿真避障管理器。真机执行器复用这里的外廓、激光几何与绕障算法。

## 真机与仿真接口

`robot_bringup` 的 `real_robot.launch.py` 启动 [robot_executor](../../tasks/robot_executor/README.md) 的 `execute_real` 和 [chassis_control](../../control/chassis_control/README.md) 的 S7 桥。真机指令发往 `/plc/chassis_command`，完成事件必须与当前动作的非零请求编号和运动轴匹配。真机运行时不得同时开启手动桥或第二个 S7 桥。

以下避障管理器、`/chassis_command` 和 `/detour_path` 说明针对仿真。仿真和真机仍有共用的传感器话题及任务服务，须分开 ROS 域。仿真的即时停车行为不适用于真机。

## 仿真设计边界

当前底盘不能旋转，也不能同时执行 X、Y 两轴运动。因此本包：

- 使用 `slam_toolbox` 处理 `/scan`、`/odom` 和 TF，提供 `/map` 与 `map -> odom`；
- 使用 `robot_sensors` 的 `lidar_self_filter.py` 将 `/scan_raw` 过滤为 `/scan`；
- 在 `odom` 中累计已观测空间，同时对当前动态障碍后方做短距离遮挡保护，避免历史自由区穿过新障碍；
- 使用四邻域 A*，只生成 `+X/-X/+Y/-Y` 正交路径；
- 发布临时绕障路径 `/detour_path`，不发布 `/cmd_vel`；
- 不直接发布 `/chassis_command`。唯一的 `/chassis_command` 发布者仍是 `rebar_coverage` 的路径执行节点；
- 原覆盖路线始终保留，绕障结束后回到障碍物另一侧的原路线安全点，再继续未完成任务。

## 主要接口

### 输入

| 话题 | 类型 | 用途 |
|---|---|---|
| `/scan` | `sensor_msgs/msg/LaserScan` | 已过滤的二维雷达，使用传感器 QoS |
| `/odom` | `nav_msgs/msg/Odometry` | 当前位置与速度 |
| `/map` | `nav_msgs/msg/OccupancyGrid` | 可选静态地图障碍与已知自由空间 |
| `/chassis_command` | `robot_interfaces/msg/ChassisCommand` | 观察仿真执行器下发的底盘指令 |
| `/coverage_state` | `std_msgs/msg/String` | `STATE:coverage` 或 `STATE:detour` |
| `/coverage_active_segment` | `nav_msgs/msg/Path` | 当前正在执行的正交线段 |
| `/coverage_original_segment` | `nav_msgs/msg/Path` | 绕障期间不可丢失的原覆盖线段 |

### 输出

| 话题 | 类型 | 用途 |
|---|---|---|
| `/detour_path` | `nav_msgs/msg/Path` | 发送给覆盖执行器的正交临时路径 |
| `/robot_navigation/state` | `std_msgs/msg/String` | 当前避障状态 |
| `/robot_navigation/local_grid` | `nav_msgs/msg/OccupancyGrid` | RViz 调试用滚动局部栅格 |
| `/robot_navigation/footprint` | `geometry_msgs/msg/PolygonStamped` | HOME 姿态规划安全外廓 |
| `/robot_navigation/safety_corridor` | `geometry_msgs/msg/PolygonStamped` | 当前方向动态停车保护区域 |
| `/robot_navigation/safety_status` | `std_msgs/msg/String` | 雷达新鲜度、hazard、净空与 lookahead 诊断 |

避障管理器调用 `/coverage_pause` 和 `/coverage_resume` 控制任务，在仿真中也可调用 `/sim_stop` 请求停车。

## 已采用的初始安全参数

下列数值沿用历史外廓并加了 0.10 m 固定余量。最新装配在显示 HOME 下的连接件约到 +X 0.7555 m，超出原始外廓的 +X 0.7447 m 约 11 mm。固定余量包含在下方数值中。实机外廓和姿态仍需[重新测量](../../../docs/architecture/RML63-D435i.md)。

```text
X: -0.4379 m ～ +0.8447 m
Y: -0.4325 m ～ +0.4325 m
```

当前仿真配置的动态额外余量为 0.10 m；安全检查 20 Hz，并结合当前速度、反应时间、制动距离和固定缓冲生成动态停车包络。障碍出现后先暂停并确认底盘真正停住，再等待 5 s；连续清空 1 s 则恢复，否则开始绕行。局部栅格以 1 Hz 发布，窗口为 6 m。配置 `unknown_is_blocked: false` 允许栅格搜索考虑未知区域，不能用来判定真机通道安全。

## 启动入口

已有仿真时钟和传感器输入时，可单独启动避障、建图或定位。避障节点读取 `config/robot_navigation.yaml`。

```bash
ros2 launch robot_navigation avoidance.launch.py
ros2 launch robot_navigation mapping.launch.py
ros2 launch robot_navigation localization.launch.py \
  serialized_map:=/absolute/path/robot_site
```

启动现有 Gazebo、覆盖执行器和避障：

```bash
ros2 launch robot_bringup gazebo_avoidance.launch.py
```

启动 Gazebo、避障、建图和 RViz：

```bash
ros2 launch robot_bringup gazebo_mapping.launch.py
```

完整“停车 → 等待 → 正交绕障 → 回归原覆盖路线”验收：

```bash
ros2 launch robot_bringup gazebo_navigation_demo.launch.py
```

该入口会自动在第一段 +Y 路线上放置一个不会与出生 footprint 重叠的测试障碍。离线测试覆盖执行器和接口逻辑，不含实机停车验收。

加载序列化位姿图定位：

```bash
ros2 launch robot_bringup gazebo_localization.launch.py \
  serialized_map:=/absolute/path/robot_site
```

环境及验证命令见工作空间根目录的 `README.md`。
