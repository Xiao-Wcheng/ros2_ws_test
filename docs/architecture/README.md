# G-Robot 整机目录索引

本页以工作空间根目录为起点。已有功能及通信协议见[系统框架](../系统框架.md)，现场待确认事项见[现场核对](../现场核对.md)。

## 源码分组

`src/` 下的一级目录只用于分类。ROS 2 按各包的 `package.xml` 识别包，启动时仍使用原包名。下表中的路径均相对于工作空间根目录。

| 目录 | 主要职责 | 已有 ROS 包 | 预留目录 |
|---|---|---|---|
| [system](../../src/system/) | 整机启动、接口、机械模型、诊断与 [Studio](../../src/system/robot_hmi/README.md) | `robot_bringup`、`robot_interfaces`、`robot_description` | `robot_diagnostics` |
| [control](../../src/control/) | 设备控制与共用 PLC 通信 | `chassis_control`、`arm_control`、`binding_control` | — |
| [perception](../../src/perception/) | 传感器、视觉与标定 | `ydlidar_ros2_driver`、`robot_sensors` | `camera_driver`、`robot_vision`、`robot_calibration` |
| [navigation](../../src/navigation/) | 里程计、建图、定位与避障 | `rf2o_laser_odometry`、`robot_navigation` | — |
| [tasks](../../src/tasks/) | 覆盖任务、分段执行和工位协调 | `rebar_coverage`、`robot_executor` | `robot_task_manager` |
| [simulation](../../src/simulation/) | 钢筋网场景、模拟运动与测试模型 | `rebar_gazebo` | — |

真机与仿真共用的机械模型在 `src/system/robot_description/`。组合启动入口集中在 `src/system/robot_bringup/launch/`。在工作空间根目录用 `colcon list --base-paths src` 可检查包名与源码路径。

## G-Robot Studio

[`src/system/robot_hmi/`](../../src/system/robot_hmi/) 是独立应用，无需用 colcon 注册。运行 `studio.sh` 或启用用户服务 `g-robot-studio.service`，二者共用同一个端口。浏览器连接 [本机页面](http://127.0.0.1:8765/)。

| 路径 | 职责 |
|---|---|
| `ui/` | 桌面布局、示教交互、ROS 监看、地图和扫描显示 |
| `src/` | 离线动作、整机渲染、钢筋板和虚拟腕部图像 |
| `tools/rebuild_model.py`、`resources/model.js` | 从整机 URDF 和 Gazebo 场景生成浏览器模型，构建方法见[底盘说明](BZ00-chassis.md) |
| `studio_bridge.py`、`telemetry.py` | 本机 HTTP 服务、ROS 订阅、限时缓存与逐帧取图 |
| `devices.py`、`plc_monitor.py` | 管理用户发起的驱动连接，读取 PLC 反馈 |
| `test/` | JavaScript 仿真和 Python 监看回归测试 |

## 机械结构和作业顺序

机械臂安装在移动底盘上。绑扎枪与机械臂末端固定连接，相机也装在末端，采用手眼标定。底盘与绑扎枪共用一台 PLC。两者通过 `chassis_control/s7_plc_bridge` 共用一个 Snap7 客户端。

一个工位对应多个绑扎点。计划按以下顺序组织任务。

1. 底盘到达工位，确认已停止并满足作业条件。
2. 末端相机采集图像，视觉模块定位钢筋交叉点，区分已绑、未绑和待确认的目标。
3. 使用相机内参、手眼标定和枪尖工具中心点确定目标位置。机械臂在当前工位依次处理可达点。
4. 分别记录绑扎动作反馈和每个点的作业结果。完成工位任务并确认机械臂处于允许移动的姿态后，再切换工位。

## 预留的 5 个模块

这些目录尚未注册成 ROS 2 包，没有可运行节点或硬件参数。各模块的 `src/`、`config/`、`launch/`、`test/` 分别用于实现、参数、启动和测试。空的 `.gitkeep` 用于保留目录。

| 路径 | 计划职责 |
|---|---|
| `src/perception/camera_driver/` | 对接末端相机 SDK，提供图像、采集时间与相机信息。 |
| `src/perception/robot_vision/` | 识别交叉点和绑扎状态。模型资源位置为 `models/`。 |
| `src/perception/robot_calibration/` | 在 `config/` 下分别存放 `camera_intrinsics/` 相机内参、`hand_eye/` 手眼标定和 `tool_center_point/` 枪尖标定。 |
| `src/tasks/robot_task_manager/` | 协调底盘换工位和工位内多点绑扎，跟踪工位、目标点与作业结果。 |
| `src/system/robot_diagnostics/` | 汇总底盘、机械臂、绑扎枪和相机的设备状态。 |

## 与现有工程的边界

- 全量构建包含 13 个包。新增[机械臂驱动](../../src/control/arm_control/README.md)和[绑扎模块](../../src/control/binding_control/README.md)。现有真机入口为 `src/system/robot_bringup/launch/real_robot.launch.py`，底盘执行和 S7 通信仍由 `robot_executor`、`chassis_control` 负责。
- `src/system/robot_interfaces/msg/` 保留现有消息。新增 `msg/BindingState.msg` 和 `srv/Bind.srv`，`action/` 仍保留。
- [RML63-B、D435i 与绑扎枪装配](RML63-D435i.md) 记录轴心修正、枪尖和钳口参考点、HOME 外伸量与待标定事项。
- [机械臂 SDK](../../third_party/arm_sdk/README.md) 使用项目内 Linux x86_64 版 1.1.3。[相机 SDK](../../third_party/camera_sdk/README.md) 的本机目录为 `third_party/camera_sdk/humble/`。通过项目根目录的 `setup.bash` 加载。厂商目录中的 `COLCON_IGNORE` 防止自动发现重复包。
- `docs/hardware/`、`docs/communication/`、`docs/calibration/`、`docs/testing/` 分别收纳硬件、通信、标定和测试资料。
- `tools/build/` 和 `tools/calibration/` 为预留目录。[机械臂模型检查](../../tools/diagnostics/rml63_model_check.py)位于 `tools/diagnostics/`，构建与检查入口见[根目录说明](../../README.md)。
- 两个文件名需要同时保留时，使用仓库内的相对符号链接。`rebar_field.sdf` 指向 Gazebo 使用的 `rebar_field.world`，`lun4.STL` 指向几何相同的 `lun2.STL`。两个车轮仍各自拥有独立的关节和安装位置。雷达默认参数 `params/G4.yaml` 指向同目录下的 `ydlidar.yaml`。复制到其他工作区时请保留符号链接。
