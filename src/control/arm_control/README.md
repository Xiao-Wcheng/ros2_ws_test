# arm_control · RML63-B

该 ROS 2 Humble 包把睿尔曼六轴反馈和单目标关节控制接入 G-Robot。默认节点名为 `arm`。默认 [配置](config/arm.yaml) 启用本地模拟，关闭运动接口。单独启动该包不会回 HOME、切换工作或工具坐标系、启动底盘或向 PLC 发命令。

## 构建和离线验证

在工作空间根目录中加载 ROS 环境。下列检查不启动节点、不连接控制器。

```bash
source ./setup.bash
colcon build --packages-select arm_control --cmake-args -DBUILD_TESTING=ON -DARM_BUILD_SDK=ON
ctest --test-dir build/arm_control --output-on-failure
```

启用 SDK 的构建要求 [厂商库](../../../third_party/arm_sdk/README.md) 与配套头文件。只需要模拟时可改用 `-DARM_BUILD_SDK=OFF`，这个版本拒绝 `hardware`。测试 `arm_policy` 覆盖单次授权、心跳中断、时间戳、控制器忙、限位、超时、通信异常和模拟停止。SDK 模式还会运行 `arm_sdk_boundary`，它使用原版头文件和本地接口替身验证参数及单位，不访问网口。

## 预览

完成构建后，在独立 ROS 域中使用随包默认配置运行模拟。

```bash
source ./setup.bash
ros2 launch arm_control arm.launch.py
```

可在同一 ROS 域的另一终端查看 `/arm/status` 与 `/arm/joint_states`。模拟只检验关节命令及反馈流程，不合成法兰测量值，也不模拟负载或碰撞。

## 参数与接口

启动文件接受 `config` 参数，可指定独立 YAML 配置的绝对路径。参数在启动时读取，运行中不支持通过参数修改运动权限。

| 参数 | 默认值 | 用途 |
|---|---|---|
| `mode` | `mock` | `hardware` 才建立 SDK 连接，缺少 SDK 时直接拒绝 |
| `arm_ip` 和 `tcp_port` | 空地址和 8080 | 真机需要单独确认机械臂控制器 IPv4 和端口。不要填运行 ROS 的工控机或 PLC 地址 |
| `allow_motion` | `false` | 关闭时不创建运动、许可和使能接口，保留状态与撤销服务 |
| `publish_vision_pose` | `false` | 只适用于 hardware 且 allow_motion 为 false，核对 Base 和 Abc 后提供双目识别用位姿 |
| `speed_percent` | 5 | MoveJ 的速度百分数，取整 1 至 100 |
| `max_step_rad` | 0.1 | 每轴目标和当前角度差的绝对上限，单位 rad |
| `interlock_ms` | 500 | 持续外部许可的接收有效期，允许 100 至 2000 ms |
| `motion_timeout_ms` | 15000 | 单目标等待上限，允许 500 至 120000 ms |

| 默认名称 | 类型 | 行为 |
|---|---|---|
| `/arm/joint_states` | `sensor_msgs/msg/JointState` | 发布 joint1 至 joint6，位置单位 rad，计划每 50 ms 读取一次 |
| `/arm/base_abc_pose` | `geometry_msgs/msg/PoseStamped` | 视觉只读模式下，实际 Abc 相对 Base 的位姿（米和四元数），已经包含工具偏移 |
| `/arm/abc_offset` | `geometry_msgs/msg/PoseStamped` | 同次读取的 Abc 相对 Arm_Tip 的定义，时间戳与上项一致，用于校验现场标定 |
| `/arm/flange_pose` | `geometry_msgs/msg/PoseStamped` | 真机发布 SDK 世界系 `realman_world` 中的默认末端估计，米和四元数 |
| `/arm/status` | `std_msgs/msg/String` | 诊断信息包括模式、命令执行中、授权、故障、控制器规划状态和错误码 |
| `/arm/interlock` | `std_msgs/msg/Bool` | 运动接口开启时订阅外部持续许可。没有默认许可发布器 |
| `/arm/enable` | `std_srvs/srv/SetBool` | true 仅授权一条新命令，有效期 2 秒。false 撤销并停止本节点仍在执行的命令 |
| `/arm/movej` | `sensor_msgs/msg/JointState` | 单条位置目标，严格按 joint1 至 joint6 顺序，六个有限角度，单位 rad |
| `/arm/stop` | `std_srvs/srv/Trigger` | 撤销许可。仅在本节点正在执行运动时才向 SDK 请求停止 |

## 接入边界

- 真机首先按只读配置核对设备。连接建立时检查控制器报告的 RML63 II 或 III、六轴、B 标准版和实际关节范围。上电使能和控制器运行模式不由本包切换。控制器限位变更后应重新加载。实际模型型号、网络、反馈和停止效果均需现场验证。
- 控制器和整机模型均按官方 `joint1` 至 `joint6` 定义关节。只读显示保留原始角度和圈数。节点独立发布 `/arm/joint_states`，不向 `/joint_states` 或 TF 树填入未经标定的机械臂关节。法兰估计由 `rm_algo_tool2end` 按当前工作和工具坐标系推算，取决于 SDK 和示教器设置。请核实实际工具及工作系，避免再次叠加 `Abc` 偏移。该估计不能直接代替 URDF 的 `tool0` 或绑扎点。
- 持续许可必须由现场独立互锁逻辑提供，覆盖底盘停稳、绑扎枪空闲、作业范围与人员防护。普通 ROS 布尔话题没有发送时间戳和来源鉴别，驱动按接收时间判断新鲜度。请隔离测试与生产 ROS 域。外部硬件急停和安全回路必须独立工作。
- 每条目标需要新授权。消息的 frame_id、velocity 和 effort 为空，时间戳须晚于本次授权及上次目标，不能超前，指令年龄连同反馈预检不能超过 250 ms。跨主机发送需要时钟同步。驱动核对当前是否在规划、各关节位置及最大步长，未通过时不会排队等待。
- MoveJ 使用非阻塞、不连接后续轨迹、不交融的模式。SDK 返回成功只代表请求已发出。控制器连续三次无规划且六轴误差均不超过 0.001 rad 时，状态更新为 `at target`。这不表示枪尖已达到工作点，也不提供避障或绑扎控制。
- 运动中许可撤销、超时、失联或控制器报错会锁定故障并尽力请求一次停止。发生错误或应答丢失不会重发、续跑或自动回位。停止服务和 `moving=0` 不能证明实机静止。SDK 读取延迟可能影响停止时效。断网、掉电或进程被强制结束时不能保证软件停止。先通过独立硬件确认停机，再核对错误、清除现场故障并按只读方式重启。
