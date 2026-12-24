# RealSense D435i 项目环境

在 xiao 主机的新 Bash 终端加载项目环境。加载脚本不会启动相机、PLC 或机器人。

```bash
source ~/G-Robot/setup.bash
ros2 pkg prefix realsense2_camera
ros2 pkg prefix realsense2_camera_msgs
pkg-config --modversion realsense2
```

两个 ROS 包应指向同一个 `G-Robot/third_party/camera_sdk/humble` 目录。SDK 版本为 `2.59.2`。脚本先加载系统 ROS 2 Humble，再加载已构建的工作空间和这套本地相机库，仅影响当前终端。

## 三个包的分工

| 原始 Debian 包 | 版本 | 本地内容 |
|---|---|---|
| `ros-humble-librealsense2` | 2.59.2 | SDK 头文件、库和工具，主要在 `humble/include/librealsense2/`、`humble/lib/x86_64-linux-gnu/` 和 `humble/bin/` |
| `ros-humble-realsense2-camera` | 4.59.2 | ROS 2 相机节点、组件、参数和启动文件，入口在 `humble/share/realsense2_camera/launch/rs_launch.py` |
| `ros-humble-realsense2-camera-msgs` | 4.59.2 | ROS 消息、服务及类型支持库，接口在 `humble/share/realsense2_camera_msgs/` |

`humble/PACKAGES.txt` 记录完整包版本。许可证及原包版权信息位于 `humble/share/doc/`。本机文件来自 Ubuntu 22.04 amd64 软件包，使用系统 ROS 2 Humble、Python 3.10 和基础库。相机接入与双目参数核对见 [Studio 标定说明](../../src/system/robot_hmi/config/README.md)。

## 维护

- 驱动使用已编译文件，`humble/` 由 Git 忽略。备份项目时如需保留本地版本，请包含这个目录及其中的相对符号链接。换架构或系统版本时需要匹配的新环境。
- 在另一台已装有表中三个包、环境相同的主机上，可从项目根目录运行 `/usr/bin/python3 third_party/camera_sdk/import_installed.py` 重建本地副本。脚本只读取本机安装文件，不下载、不卸载，也不会覆盖已有目录。
- 系统包移除后，APT 不再跟踪本地驱动的依赖。系统清理时请保留仍需使用的 `libglfw3`、`libglfw3-dev` 和 `ros-humble-diagnostic-updater`。
- 系统 ROS 环境和其他工作空间不会自动加载这套相机库。真机启动文件尚未接入相机。软件路径验证不代表已验证 USB 设备、固件或取流。
