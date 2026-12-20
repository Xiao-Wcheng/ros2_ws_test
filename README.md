# ROS 2 小车工作空间

面向 Ubuntu 22.04 和 ROS 2 Humble。真机通信由 `cart_control` 的 C++ 节点通过 Snap7 访问西门子 PLC。默认地址沿用原工程，PLC 工程和硬件联锁不随仓库提供。

- [系统框架与目录说明](docs/系统框架.md)
- [项目内 Snap7 的来源、目录和重建方式](third_party/snap7/README.md)
- [通信协议、兼容性和故障处理](src/cart_control/README.md)
- [设备侧待核对清单](docs/现场核对.md)
- [仿真模块说明](src/rebar_navigation/README.md)
- [旧版现场记录](真机测试.md)

## 先离线验证

在仓库根目录、没有加载其他工作空间的系统 Python 终端中运行。以下命令均不启动机器人节点、不连接 PLC、不安装软件。

```bash
bash build_real.sh --check --cart-only
bash build_real.sh --check
bash tools/test_offline.sh
```

前两条依次检查 S7 通信包和完整真机工作区的依赖，缺项时返回 1。`--check` 仅读取配置和文件，不做编译或链接验证。

最后一条可独立执行。它在临时目录构建消息和 C++ 通信协议测试，校验 ROS 消息序列化，然后执行所有源码包的 Python 测试。需要现有 ROS 2 Humble、系统 Python 3.10、colcon、CMake、C++17、pytest、ament 测试工具和 PyYAML。用例不依赖 Snap7、真实雷达或 PLC。

## 真机目标构建

使用系统 ROS 2 Humble 和项目内的 `third_party/snap7`。无需激活 Conda、设置全局库路径或系统安装 Snap7。Git 忽略本机的动态库，新克隆的仓库应先在目标机上执行 `make -C third_party/snap7/build/linux all`。已有匹配架构的库时可以跳过这一步。

- `bash build_real.sh --cart-only` 仅编译 S7 通信桥和只读诊断工具，等同于 `--s7-only`。
- `bash build_real.sh` 用仓库内的 `third_party/YDLidar-SDK` 编译雷达 SDK 并构建 8 个包。该路径只验证程序入口和导入。
- 默认构建不安装依赖。保留原有的显式 `--install-deps` 选项，只有该选项会调用 sudo 和 apt，且不包含 Snap7。完整 Gazebo 仿真另需 Gazebo Classic、gazebo_ros、控制器和插件。
- 离线模式可通过 `-DCART_BUILD_S7=OFF` 仅构建消息与测试。真机自动入口 `real_robot.launch.py` 直接使用 S7 桥。
- 独立入口 `bridge_only.launch.py` 仍使用手动模式，供外部 ROS 2 客户端发送参数和命令。两个旧入口仅转发至此桥，不启动额外的控制节点。
- 需要换用外部 Snap7 时，直接通过 colcon 给 CMake 同时传入 `SNAP7_INCLUDE_DIR` 和 `SNAP7_LIBRARY`。切换 SDK 或编译目标时使用干净的构建和安装目录。

## 接口升级

本次修改了 `CartCommand` 的消息结构。所有使用该消息的包及外部程序须重新生成接口并一起部署，避免混用旧版。仿真保留 `/cart_command`，真机自动通道改为 `/plc/cart_command`，手动模式使用两个独立通道。请先阅读通信说明。

真机入口启动时会访问设备。仿真与实机使用独立 ROS 域，避免共用服务及状态话题。软件暂停、退出和历史 CMD7 都无法保证中途制动。
