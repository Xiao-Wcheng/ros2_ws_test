# G-Robot 整机目录索引

本页以工作空间根目录为起点。已有功能及通信协议见[系统框架](../系统框架.md)，现场待确认事项见[现场核对](../现场核对.md)。

## 源码分组

`src/` 下的一级目录只用于分类。ROS 2 按各包的 `package.xml` 识别包，启动时仍使用原包名。下表中的路径均相对于工作空间根目录。

| 目录 | 主要职责 | 已有 ROS 包 | 计划模块 |
|---|---|---|---|
| [system](../../src/system/) | 整机启动、接口、机械模型、诊断与 [Studio](../../src/system/robot_hmi/README.md) | `robot_bringup`、`robot_interfaces`、`robot_description` | `robot_diagnostics` |
| [control](../../src/control/) | 设备控制与共用 PLC 通信 | `chassis_control`、`arm_control`、`binding_control` | — |
| [perception](../../src/perception/) | 传感器、[视觉推理](../../src/perception/robot_vision/README.md)与标定 | `ydlidar_ros2_driver`、`robot_sensors` | `camera_driver`、`robot_calibration` |
| [navigation](../../src/navigation/) | 里程计、建图、定位与避障 | `rf2o_laser_odometry`、`robot_navigation` | — |
| [tasks](../../src/tasks/) | 覆盖任务、分段执行和工位协调 | `rebar_coverage`、`robot_executor` | `robot_task_manager` |
| [simulation](../../src/simulation/) | 钢筋网场景、模拟运动与测试模型 | `rebar_gazebo` | — |

真机与仿真共用的机械模型在 `src/system/robot_description/`。组合启动入口集中在 `src/system/robot_bringup/launch/`。在工作空间根目录用 `colcon list --base-paths src` 可检查包名与源码路径。

## G-Robot Studio

[`src/system/robot_hmi/`](../../src/system/robot_hmi/README.md) 是独立应用，无需用 colcon 注册。在项目根目录执行 `bash start_studio.sh` 启动离线仿真。接入 ROS 时先构建工作空间，再执行 `bash start_studio.sh --ros`。已启用用户服务 `g-robot-studio.service` 时直接打开[本机页面](http://127.0.0.1:8765/)，避免重复占用端口。

下表中的路径相对于 `src/system/robot_hmi/`。

| 路径 | 职责 |
|---|---|
| `ui/` | 离线仿真、真机控制、视觉中心、设备反馈与雷达显示 |
| `src/`、`sim_ik.py` | 整机与钢筋网片渲染、虚拟腕部图像、离线动作与睿尔曼 SDK 逆解 |
| `tools/rebuild_model.py`、`resources/model.js` | 从整机 URDF 和 Gazebo 场景生成浏览器模型，构建方法见[底盘说明](BZ00-chassis.md) |
| `studio_bridge.py`、`telemetry.py` | 本机 HTTP 服务、ROS 订阅、限时缓存与逐帧取图 |
| `vision.py`、`component_store.py` | 管理推理进程和模型，校验替换的 ONNX 组件，响应识别请求 |
| `devices.py`、`plc_monitor.py` | 管理用户发起的驱动连接，读取 PLC 反馈 |
| `d435i_factory.py`、`tools/d435i_factory.cpp`、`camera_binding.py` | 自动核对模式下，用 g++ 和随项目配置的 RealSense SDK 读取出厂参数，核对当前设备与参考记录 |
| `pose_capture.py`、`taught_pose.py`、[`config/`](../../src/system/robot_hmi/config/README.md) | 同步彩色、左右红外和机械臂反馈，按手眼标定换算坐标，按需记录 Base 下的 Abc 工具方向 |
| `manual_bench.py`、`manual_protocol.py` | 在独立的内存会话中演练操作、应答与超时，不接入设备 |
| `real_control.py`、`real_arm.py`、`real_plc.py` | 核对真机操作确认、驱动与联锁条件，通过外部 ROS 驱动请求单步、点动或发枪 |
| `test/` | JavaScript 交互、仿真、Python 设备反馈、视觉与控制接口回归测试 |

## 视觉推理与本机数据

[`src/perception/robot_vision/`](../../src/perception/robot_vision/README.md) 是独立 Python 模块，无需注册 ROS 包。`worker.py` 与 `detector.py` 处理通用检测模型。`rebarpose_worker.py` 调用 RebarPose 专用算法，双目模式还使用 FoundationStereo 估计视差并计算深度。`validate_component.py` 检查替换模型的接口。

| 默认位置 | Git 源码版（另行部署） | 单目录交付版（相对项目根目录） |
|---|---|---|
| 专用算法与四个 ONNX 模型 | `~/.local/share/G-Robot/rebarpose/package/` | `runtime/rebarpose/package/` |
| 自定义模型与组件选择 | `~/.local/share/G-Robot/models/` | `runtime/models/` |

交付版使用 `runtime/vision-runtime-gpu/bin/python` 运行推理。两种版本的现场视觉标定均由本机提供，路径为 `src/system/robot_hmi/config/pose_calibration.json`。仓库和交付包提供空模板及说明。仿真页面导入的手眼矩阵只影响当前网页的离线解算。

## 机械结构和作业顺序

机械臂安装在移动底盘上。绑扎枪与机械臂末端固定连接，相机也装在末端，采用手眼标定。底盘与绑扎枪共用一台 PLC。两者通过 `chassis_control/s7_plc_bridge` 共用一个 Snap7 客户端。

当前支持从仿真双目识别结果中选择有效未绑扎点并执行离线绑扎。真机视觉结果仅供复核。以下为整机自动作业的计划流程，现场单点执行器、完成反馈和自动调度仍需接入。

1. 底盘到达工位，确认已停止并满足作业条件。
2. 末端相机采集图像，视觉模块定位钢筋交叉点，区分已绑、未绑和待确认的目标。
3. 使用相机内参、手眼标定和枪尖工具中心点确定目标位置。机械臂在当前工位依次处理可达点。
4. 分别记录绑扎动作反馈和每个点的作业结果。完成工位任务并确认机械臂处于允许移动的姿态后，再切换工位。

## 后续架构计划

下列名称用于规划独立模块。当前 13 个 ROS 包以实际的 `package.xml` 为准，规划中的模块无需创建占位目录。

| 模块 | 计划职责 |
|---|---|
| `camera_driver` | 统一相机 SDK、图像时间戳与设备信息接口。 |
| `robot_calibration` | 集中管理相机内参、手眼标定和枪尖标定。 |
| `robot_task_manager` | 协调底盘换工位和工位内多点绑扎，跟踪工位、目标点与作业结果。 |
| `robot_diagnostics` | 汇总底盘、机械臂、绑扎枪和相机的设备状态。 |

## 与现有工程的边界

- 全量构建包含[机械臂驱动](../../src/control/arm_control/README.md)和[绑扎模块](../../src/control/binding_control/README.md)。真机入口为 `src/system/robot_bringup/launch/real_robot.launch.py`，底盘执行和 S7 通信由 `robot_executor`、`chassis_control` 负责。
- `src/system/robot_interfaces/` 定义共享消息与服务，绑扎状态和指令分别见 `msg/BindingState.msg` 和 `srv/Bind.srv`。
- [RML63-B、D435i 与绑扎枪装配](RML63-D435i.md) 记录轴心修正、枪尖和钳口参考点、HOME 外伸量与待标定事项。
- [机械臂 SDK](../../third_party/arm_sdk/README.md) 使用项目内 Linux x86_64 版 1.1.3。[相机 SDK](../../third_party/camera_sdk/README.md) 的本机目录为 `third_party/camera_sdk/humble/`。通过项目根目录的 `setup.bash` 加载。厂商目录中的 `COLCON_IGNORE` 防止自动发现重复包。
- [机械臂模型检查](../../tools/diagnostics/rml63_model_check.py)位于 `tools/diagnostics/`，构建与检查入口见[根目录说明](../../README.md)。交付复测见[验收记录](../交付验收.md)。
- 两个文件名需要同时保留时，使用仓库内的相对符号链接。`rebar_field.sdf` 指向 Gazebo 使用的 `rebar_field.world`，`lun4.STL` 指向几何相同的 `lun2.STL`。两个车轮仍各自拥有独立的关节和安装位置。雷达默认参数 `params/G4.yaml` 指向同目录下的 `ydlidar.yaml`。复制到其他工作区时请保留符号链接。
