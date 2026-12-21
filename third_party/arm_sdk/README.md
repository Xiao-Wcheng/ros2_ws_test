# 睿尔曼 RML63-B SDK

本目录来自用户提供的 `（Realman）ros2_rm_robot-humble`。保留了上游的 `LICENSE`。SDK 的版本号由 `include/rm_version.h` 给出，当前为 1.1.3。适用平台为 Ubuntu Linux x86_64。

| 项目内路径 | 原始文件 |
|---|---|
| `include/rm_interface.h` | `rm_driver/include/rm_driver/rm_interface.h` |
| `include/rm_define.h` | `rm_driver/include/rm_driver/rm_define.h` |
| `include/rm_interface_global.h` | `rm_driver/include/rm_driver/rm_interface_global.h` |
| `include/rm_version.h` | `rm_driver/include/rm_driver/rm_version.h` |
| `lib/linux_x86_64/libapi_cpp.so` | `rm_driver/lib/linux_x86_c++_v1.1.3/libapi_cpp.so` |
| `LICENSE` | 该 ROS 2 资料包根目录的同名文件 |

`COLCON_IGNORE` 使 colcon 跳过第三方目录，`arm_control` 直接引用这些文件。厂商提供的动态库保留在项目所在主机，无需写入系统库目录。若仓库按约定排除二进制，重新部署时需从上述用户资料恢复此文件。请保留同一发布版的头文件和库，按上游许可处理第三方文件。

## 完整性

在仓库根目录执行以下命令可核对原始文件。构建 `arm_control` 的 SDK 模式也会核对同一摘要。

```bash
sha256sum third_party/arm_sdk/lib/linux_x86_64/libapi_cpp.so
```

预期 SHA-256 为 `a55eb1f6195cc658743a2fb2fb1a6f76b017aa7e44b16927192bc70d6e0ffedb`。

## 接入范围

[arm_control](../../src/control/arm_control/README.md) 使用 `rm_interface.h` 的 C 接口，不需要安装完整 `rm_driver`、MoveIt 或另一个 ROS 工作区。真机模式会建立 TCP 连接，读取型号、标准 B 版及关节限制，按需查询运动状态。设备参数由现场提供，不使用上游示例的 IP 作为默认值。

上游[机械臂状态查询](https://develop.realman-robotics.com/en/robot/apic/classes/armState/)与[轨迹指令](https://develop.realman-robotics.com/robot/apic/classes/movePlan/)可供进一步核对。接口签名、返回码和枚举以本目录对应版本的头文件为准。
