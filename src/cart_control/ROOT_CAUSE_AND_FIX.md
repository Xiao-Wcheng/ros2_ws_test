# 小车不动原因与修复记录

## 1. 从 Qt 日志拿到的真实写入链路

左侧 Qt 可运行程序的 `release/App_20260702.log` 显示，小车运动按钮最终走的是：

```text
S7PLCConnector::writeDevice
```

不是 ROS2 包中之前猜测的 `M20.x`，也不是 Modbus FC0F。

关键日志证据：

```text
命令: 10 ( "纵移前进" )
区域(Area): 131
起始字节: 50
起始位: 4
数据类型: 0
```

`Area=131` 等于 `0x83`，也就是 Snap7 的 `MK(M)` 区。所以纵移前进实际是 `M50.4`。

```text
命令: 8 ( "横移前进（左）" )
区域(Area): 131
起始字节: 60
起始位: 3
数据类型: 0
```

横移前进实际是 `M60.3`。

## 2. ROS2 原功能包的问题

原 ROS2 包存在三类关键偏差：

1. 命令号错位
   - ROS2 原来把 `cmd=3` 当纵移前进。
   - Qt 实际纵移前进是 `cmd=10`。

2. 地址错位
   - ROS2 原来默认写 `M20.x`，部分 launch 甚至覆盖成 `M3/M4`。
   - Qt 实际移动位在 `M50/M60`。

3. 参数写入错位
   - ROS2 原来把距离/速度写到 `DB1.DBW2/DB1.DBD6`。
   - Qt 实际写 `MD80/MD100/MD120/MD150`。
   - Qt 的速度、横移钢筋根数是 `DWORD`，原 ROS2 没有实现 DWORD 写入。

所以右侧 ROS2 现象会是：PLC 能连上、写入函数能返回成功，但 PLC 程序没有监听那些地址，或者运动参数仍为 0，因此底盘不动。

## 3. 修复后的地址表

| 功能 | cmd | 地址 | 类型 |
|---|---:|---|---|
| 绑扎钢筋 | 6 | M62.0 | BIT |
| 历史 Q3.1 命令（不能中断当前段） | 7 | Q3.1 | BIT |
| 横移前进/左 | 8 | M60.3 | BIT |
| 横移后退/右 | 9 | M60.5 | BIT |
| 纵移前进 | 10 | M50.4 | BIT |
| 纵移后退 | 11 | M50.5 | BIT |
| 前进距离 | 12 | MD80 | REAL |
| 横移钢筋根数 | 13 | MD150 | DWORD |
| 前进速度 | 14 | MD100 | DWORD |
| 横移速度 | 15 | MD120 | DWORD |

## 4. 验证命令

```bash
colcon build --packages-select cart_control
source install/setup.bash
ros2 launch cart_control cart_control.launch.py plc_ip:=<PLC_IP>
```

启动后看日志，应打印类似：

```text
cmd=10 纵移前进 -> M50.4
cmd=8  横移前进(左) -> M60.3
cmd=12 设置前进距离 -> MD80
cmd=14 设置前进速度 -> MD100
```

单独发命令（所有数值必须按本次测试明确填写）：

```bash
ros2 topic pub --once /cart_command cart_control/msg/CartCommand "{cmd: 12, value: <纵移距离_mm>}"
ros2 topic pub --once /cart_command cart_control/msg/CartCommand "{cmd: 14, value: <纵移速度_mm_s>}"
ros2 topic pub --once /cart_command cart_control/msg/CartCommand "{cmd: 15, value: <横移速度_mm_s>}"
ros2 topic pub --once /cart_command cart_control/msg/CartCommand "{cmd: 13, value: <横移钢筋根数>}"
ros2 topic pub --once /cart_command cart_control/msg/CartCommand "{cmd: 10, value: 0.0}"
```

监听结果：

```bash
ros2 topic echo /cart_result
ros2 topic echo /plc_status
```
