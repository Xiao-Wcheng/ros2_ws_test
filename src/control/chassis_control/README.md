# chassis_control 通信协议

本包提供 S7 通信桥 `s7_plc_bridge` 和只读诊断工具 `plc_scanner`。协议沿用原 Qt 上位机中确认过的地址。旧 Modbus 桥已移除。`chassis_control.launch.py` 和 `qt_modbus_control.launch.py` 均转发到手动入口 `bridge_only.launch.py`。原始调试资料可在 Git 基线 `fa8c6ba` 中查阅。

## 消息与通道

共享接口 [`robot_interfaces/msg/ChassisCommand`](../../system/robot_interfaces/msg/ChassisCommand.msg) 包含 `uint8 cmd`、`float32 value`、`uint64 request_id`。所有发布端和订阅端须使用同一套新接口与话题名。三个字段均由 ROS 传输，PLC 保持既有地址与数据布局。请求编号只在上位机内流转，不能据此判断 PLC 上电后是否仍在执行旧任务。

| 场景 | 输入话题 | 约定 |
|---|---|---|
| 真机自动，`src/system/robot_bringup/launch/real_robot.launch.py` | `/plc/chassis_command` | `robot_executor` 发送非零请求号，命令 8–15。每段参数与触发按连续编号配对 |
| 真机手动，`bridge_only.launch.py` 及其兼容入口 | `/plc/manual_setpoint` | 请求号 0，只接收参数 12–15，由外部客户端提供 |
| 同一手动桥 | `/plc/manual_command` | 请求号 0，只接收动作 7–11 |
| 仿真 | `/chassis_command` | `rebar_gazebo` 仿真桥消费，真机桥不订阅 |

每个命令通道应只有一个发布者，只允许一个桥接节点连接一台设备。桥按 ROS 图当前可见的命令源数及 ACK 发布者数拒绝冲突。这是运行时检查，无法替代跨主机或跨域的设备侧互斥。诊断和其他控制程序不能并行写同一 PLC。

| 输出或服务 | 类型 | 用途 |
|---|---|---|
| `/chassis_ready` | std_srvs/Trigger | 检查桥状态、可见端点和两个完成字节的可读性。不能证明物理静止 |
| `/chassis_command_ack` | std_msgs/String | 自动格式 `cmd=N;ok=0或1;id=R`。表示本次写操作结果 |
| `/plc_motion_complete` | std_msgs/String | 自动格式 `horizontal;id=R` 或 `longitudinal;id=R`，R 对应动作触发请求 |
| `/plc_motion_fault` | std_msgs/String | 首次故障原因，桥锁定后不自动解除 |
| `/plc_status` | std_msgs/String | 约每 2 秒发布 CONNECTED、DISCONNECTED 或 FAULT。只反映通信桥状态 |
| `/chassis_result` | std_msgs/String | 供人阅读的结果，不作完成判据 |

手动模式的 ACK 与完成事件不带 ID 后缀。自动执行器使用进程级随机前缀和逐条递增编号。无编号、旧编号、不合法或迟到的事件不推进执行。桥在内存中保留最近 128 个非零请求号，拒绝重复写入。该记录不跨重启。

## 地址和单位

默认映射只维护在 `include/chassis_control/s7_address.h` 的 `buildAddressMap()`。桥在初始化时从该表声明 `cmd_<编号>_area/db/byte/bit` 参数。独立启动入口只转发显式填写的覆盖项。修改前须核实 PLC 工程。启动检查包括位号范围、重叠地址、完成与复位字节一致性。

| 用途 | 默认地址 | 约定 |
|---|---|---|
| 纵向距离和速度 | MD80、MD100 | REAL 毫米、DWORD 毫米每秒 |
| 横向根数和速度 | MD150、MD120 | DWORD 正整数根数、DWORD 毫米每秒 |
| 纵向 / 横向动作 | M50.4、M50.5 / M60.3、M60.5 | 原设备位定义，正负方向需现场标定 |
| 横向完成 | MB600 | 整字节读取，只有复位位对应的掩码允许置位，其他位非零锁故障。复位只清 M600.0 |
| 纵向完成 | MB610 | 继承整字节非零完成、整字节清零约定，必须核实该字节专用 |
| 绑扎与历史输出 | M62.0、Q3.1 | M62.0 由[专用接口](../binding_control/README.md)按位写 1、PLC 定时清零。CMD7 不具备中途停车能力 |

位命令和 M600.0 复位使用 Snap7 的 `S7WLBit`，地址按字节号 × 8 加位号换算。这样不会把同时变化的邻位写回旧值。MB610 仍按整字节清零。写入失败后不会自动重发或退回整字节写入。启用绑扎时，若失去桥接独占权，丢弃尚未执行的底盘设定，进行中的运动锁定故障。

命令 6 不再接受原始底盘消息。命令 23–26 仅由内部完成握手使用。底盘位写沿用读、改、写方式，不能保证与其他写入者原子互斥。DWORD 速度按旧规则取整数部分。横向根数出现小数时拒绝，纵向距离使用大端浮点。

## 设备状态与异常

1. 启动及空闲探活只读。每段运动需要本次确认过的距离或根数和对应速度，启动、断线或上一段消耗后不能直接沿用寄存器残值。
2. 触发前清旧完成信号并回读零值。参数 ACK 和动作 ACK 分开，运动过程中拒绝新设定。每次只等待当前轴。
3. 默认轮询周期 100 ms。完成标志符合约定且复位回读成功才发完成事件。基础超时加预计行程时间，独立入口的基础值是 100 秒，真机 YAML 是 180 秒。自动执行器另有独立 ACK 及完成超时。
4. 拒绝命令、传输异常或运动超时可能锁定桥。保持连接或重新连接都不会解除故障或重发不确定的动作。先确认设备侧状态、故障原因和独立保护，再按现场规程处理。软件锁定不代表机械制动。
5. 电机反馈、实际方向、绑扎完工信号、硬件急停等需要 PLC 和电气设计资料，见 [现场核对](../../../docs/现场核对.md)。

## 维护与验证

- 桥接节点、ROS 服务和定时器在 `src/s7_plc_bridge.cpp`。
- Snap7 适配器在 `include/chassis_control/snap7_transport.hpp`。依赖来自[项目内 Snap7](../../../third_party/snap7/README.md)，两个真机工具使用同一份库。
- 参数编码、协议校验、完成状态和故障在 `include/chassis_control/plc_session.hpp`。
- `src/plc_scanner.cpp` 是独立只读诊断工具，不随测试启动，也不参与控制。其内部固定地址对应原始现场布局，不能推断配置覆盖后的地址。
- 仅使用共享消息时只需构建 `robot_interfaces`。`chassis_control` 默认启用 Snap7。传入 `-DCHASSIS_BUILD_S7=OFF -DBUILD_TESTING=ON` 可在没有 Snap7 的环境下保留离线测试，跳过两个真机工具及启动文件的安装。
- 从仓库根目录执行 `bash tools/test_offline.sh`。测试使用内存传输与模拟时钟。离线通过不证明设备已验证。
