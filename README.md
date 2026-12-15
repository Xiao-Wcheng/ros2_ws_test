# ros2_ws_test

面向 Ubuntu 22.04 和 ROS 2 Humble 的小车底盘控制与导航工作空间，包含激光雷达驱动、里程计、建图定位、覆盖路径规划、绕障和 Gazebo 仿真。

## 目录

| 路径 | 内容 |
| --- | --- |
| `src/cart_control/` | 底盘指令、键盘控制和 PLC 通信 |
| `src/rebar_navigation/`、`src/rebar_coverage/` | 建图、定位、绕障与覆盖路径执行 |
| `src/ydlidar_ros2_driver/`、`src/rf2o_laser_odometry/` | 激光雷达驱动与激光里程计 |
| `src/description/`、`src/gazebo/`、`src/bringup/` | 机器人模型、仿真场景和启动脚本 |
| `third_party/YDLidar-SDK/` | 构建脚本使用的雷达 SDK 源码 |

## 构建

先安装 ROS 2 Humble 和 Snap7 开发文件（`snap7.h`、`libsnap7.so`）。在未加载其他工作空间的新终端中执行以下命令。

```bash
cd ~/repos/ros2_ws_test
bash build_real.sh
source install/setup.bash
```

缺少常用系统或 ROS 依赖时，可改用 `bash build_real.sh --install-deps`。该选项会调用 sudo 和 apt，不包含 Snap7。脚本会先编译雷达 SDK，再用 colcon 构建 8 个包并检查安装入口。构建产物和缓存不纳入 Git。

## 使用说明

参见[导航说明](src/rebar_navigation/README.md)和[真机测试记录](真机测试.md)。原记录中的 `~/ros2_ws_test` 对应本仓库的 `~/repos/ros2_ws_test`。记录中的增量更新步骤针对旧环境，首次构建直接使用上面的脚本。连接真机前请核对[现场配置](src/rebar_navigation/config/real_robot.yaml)、串口和 PLC 地址。
