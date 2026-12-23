# 钢筋绑扎机器人 ROS 2 工作空间

面向 Ubuntu 22.04 和 ROS 2 Humble。整机启动由 `robot_bringup` 统一管理。底盘桥、真机执行器和仿真共享消息类型，真机与仿真使用各自的控制话题。PLC 侧程序和独立硬件联锁不在本仓库内。

| 想了解的内容 | 从这里开始 |
|---|---|
| Studio 离线示教与 ROS 监看 | [打开界面、管理自启动、连接设备和导出图像](src/system/robot_hmi/README.md) |
| 机械臂和绑扎枪 | [睿尔曼 RML63-B](src/control/arm_control/README.md) · [MOD880 绑扎控制](src/control/binding_control/README.md) |
| 六个功能分组及预留模块 | [项目目录](docs/architecture/README.md) |
| 模块关系和 PLC 握手 | [系统框架](docs/系统框架.md) |
| 真机配置和启动编排 | [real_robot.yaml](src/system/robot_bringup/config/real_robot.yaml) · [real_robot.launch.py](src/system/robot_bringup/launch/real_robot.launch.py) |
| 底盘、PLC 地址及状态 | [通信协议](src/control/chassis_control/README.md) · [共享消息](src/system/robot_interfaces/msg/ChassisCommand.msg) |
| 真机分段执行 | [执行器](src/tasks/robot_executor/README.md) |
| 建图、定位与仿真组合入口 | [整机导航](src/navigation/robot_navigation/README.md) |
| 设备与依赖 | [现场核对](docs/现场核对.md) · [Snap7](third_party/snap7/README.md) · [历史真机记录](真机测试.md) |

## 加载项目环境

在 xiao 主机的 Bash 终端执行 `source ~/G-Robot/setup.bash`，即可使用项目内的 [D435i SDK、ROS 驱动和消息接口](third_party/camera_sdk/README.md)。它们是本机预编译文件，Git 不包含这些二进制文件。此入口也会加载已构建的工作空间，不启动设备。

## 当前可用范围

| 部分 | 已实现 | 仍需核对或开发 |
|---|---|---|
| Studio | 浏览器单步仿真、腕部图像、关节示教、独立设备监看 | 离线动作不会下发到实机，实机作业闭环尚未接入 |
| 底盘 | 一条 S7 连接、指令应答和分段完成握手 | 现场方向、完成字节及独立停车联锁 |
| RML63-B | SDK 适配、模拟反馈、受控的单次运动 | 控制器配置、轴向与工具标定 |
| MOD880 | 独立绑扎服务，共用底盘桥，启动默认禁用 | 现场仅有触发位，实际结果需人工确认 |
| D435i | 项目内驱动、腕部几何模型和安装位置 | 手眼标定、交叉点识别、相机与作业流程集成 |
| 整机 | 装配预览、底盘执行与仿真入口 | 停稳、识别、多点绑扎、收臂和换工位的自动协同 |

显示 HOME 下，导航和执行器已把连接件计入静态外廓，+X 边界为 755.7 mm，另留 100 mm 规划余量。实机移动前仍需复核允许姿态、线缆和雷达遮挡。详见[现场核对](docs/现场核对.md)。

在已配置自启动的 xiao 主机上，直接打开 [Studio](http://127.0.0.1:8765/)。使用 `systemctl --user status g-robot-studio.service` 检查服务。开机启动仅提供界面和监看服务，各设备驱动按需连接。

## 接口迁移

按功能分组只改变源码路径，ROS 包名、启动命令、话题和消息类型保持不变。以下说明供迁移更早版本时使用。底盘消息统一使用 `robot_interfaces/msg/ChassisCommand`，字段仍为 `cmd`、`value` 和 `request_id`。PLC 的地址、方向配置和命令编号未改变。

| 用途 | 当前名称 |
|---|---|
| 真机自动命令 | `/plc/chassis_command` |
| 仿真命令 | `/chassis_command` |
| 外部手动控制 | `/plc/manual_setpoint` 和 `/plc/manual_command` |
| 桥接就绪、写入应答、结果 | `/chassis_ready`、`/chassis_command_ack`、`/chassis_result` |
| PLC 连接状态、运动完成及故障 | `/plc_status`、`/plc_motion_complete`、`/plc_motion_fault` |
| 机器人外廓与导航状态 | `/robot_navigation/...` |

绑扎迁移到独立服务 `/binding/command`，原始底盘指令 6 已关闭。上层控制决定触发时间，现场 M62.0 由 PLC 定时清零。机械臂默认使用模拟，绑扎写入默认关闭。整机真机入口不会自动启动机械臂或发枪。全量构建后可在加载工作区的终端用 `python3 -B tools/check_control_mocks.py` 检查模拟通信。

旧工作区的安装文件不能与新接口混用。请在新的终端和干净的构建目录中重新构建，同时更新外部发布者、订阅者、服务客户端及 RViz 配置。仅修改话题重映射无法替换消息类型。独立通信入口和整机真机入口均会访问 PLC，请勿同时开启两个桥。仿真与真机应分开 ROS 域。

## 离线检查

在仓库根目录执行。前两项仅检查依赖，不编译。第三项使用模拟命令验证构建脚本。

```bash
bash build_real.sh --check --chassis-only
bash build_real.sh --check
bash tools/test_build_real.sh
```

`bash tools/test_offline.sh` 会在临时目录构建消息和 C++ 协议测试，再做消息序列化与 Python 测试。此流程需要 ROS 2 Humble、系统 Python 3.10、colcon、CMake、C++17、pytest、ament 测试工具、PyYAML、NumPy（`python3-numpy`）和 Xacro。测试脚本退出时清理临时构建、ROS 日志和 pytest 数据。检测到 Node.js 18 或更高版本时还会运行 Studio 的 JavaScript 测试，缺少时打印跳过提示，可在另一台开发机的 `src/system/robot_hmi/` 内运行 `node --test test/*.test.cjs`。离线流程不需要厂家动态库、雷达或 PLC。项目内的头文件可用于模拟 RealMan 和 Snap7 的调用，缺少头文件时会提示跳过对应检查。

## 构建

构建优先使用 `third_party/snap7` 的原生头文件和目标平台动态库，无需全局安装。Git 忽略本机二进制文件。新克隆的仓库如缺少动态库，先在目标机上执行 `make -C third_party/snap7/build/linux all`。

全量构建还需要与[机械臂 SDK 说明](third_party/arm_sdk/README.md)匹配的 Linux x86_64 版 RealMan 1.1.3，将厂家文件放在 `third_party/arm_sdk/lib/linux_x86_64/libapi_cpp.so`。CMake 校验文件哈希。相机驱动按[相机环境说明](third_party/camera_sdk/README.md)另行恢复。仓库保留源码和构建规则，单独克隆不会带上这些本机库。

- `bash build_real.sh --chassis-only` 仅构建共享接口和底盘通信包，含 S7 桥与只读诊断工具。兼容 `--s7-only`。
- `bash build_real.sh` 使用仓库内的雷达 SDK，构建全部 13 个包并检查真机所需入口。不会启动节点或仿真器。
- 默认不安装依赖。只有显式指定 `--install-deps` 才会调用 sudo 和 apt。完整仿真另需 Gazebo Classic、gazebo_ros、控制器和插件。
- 直接使用 colcon 时可传入 `-DCHASSIS_BUILD_S7=OFF` 跳过底盘包的硬件目标。消息仍由独立的 `robot_interfaces` 包提供。切换外部 SDK 时应同时向 CMake 指定 `SNAP7_INCLUDE_DIR` 和 `SNAP7_LIBRARY`。

软件暂停、退出和历史 CMD7 都无法保证中止 PLC 已接受的动作。现场联调前请完成设备侧核对。
